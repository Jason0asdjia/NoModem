/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See wcdma_rx.h. Clause numbers are 3GPP TS 25.213's unless another document is named. */
#include "wcdma_rx.h"

#include <math.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>

#include <esp_sdr/esp_sdr_rx.h>         /* esp_sdr_rx_i(), esp_sdr_rx_q(): the capture's word layout */
#include "wcdma.h"

#define TAU 6.2831853f
enum {
	SEARCH_MIN = 3, SEARCH_SLOTS = 60,  /* slots summed before the first look, and before giving up */
	FREQ_SLOTS = 12, FREQ_BINS = 11, FRAME_SLOTS = 60, REACQ_SLOTS = 4, REACQ_NEAR = 8 /* half-chips */, REACQ_LONGEST = 120, LOST_FRAMES = 16,
};
static const float SEARCH_RATIO = 7.0f;     /* slot peak over the mean of all 5120 */
static const float GROUP_RATIO = 1.6f;      /* best of 64 groups x 15 shifts over the second */
static const float CODE_RATIO = 2.5f;       /* best of the group's 8 codes over the second */
static const float SEG_HZ = 240000.0f;      /* 16 chips */
static const float SYM_HZ = 15000.0f;       /* 256 chips */
static const float TIME_KP = 2.0f, TIME_KI = 0.02f;   /* timing loop: units, and units a slot, per unit of (late - early) / sum */
static const float AFC_GAIN = 0.1f;
static const float FAINT = 0.1f;            /* of the usual power */
static const float FREQ_STEP = 3000.0f;       /* the scan after the slot search: FREQ_BINS of these around its figure */

/* ---- time -------------------------------------------------------------------------------------------------------- */

/* k slots on (or back): the slot's start with the drift, its number and the frame's. */
static void slot_advance(struct wcdma_rx *rx, int k)
{
	const float d = rx->frac + (float)k * rx->rate;
	const float whole = floorf(d);

	rx->frac = d - whole;
	rx->t_slot += (int64_t)k * WCDMA_SLOT_UNITS + (int64_t)whole;
	k += rx->slot;
	rx->frame += k >= 0 ? k / 15 : -((14 - k) / 15);
	rx->slot = (k % 15 + 15) % 15;
}

/* Where the next half-chip lies among the samples. restart: the sums begin anew at the next sample (after a jump). */
static void grid_set(struct wcdma_rx *rx, int restart)
{
	rx->m = 0;
	if (restart) {
		const int64_t u = 12 * rx->n - rx->t_slot;      /* units from the slot's start to the next sample */

		rx->m = u > 0 ? (int)((u + 24) / 25) : 0;
		if (rx->m >= WCDMA_HC) {
			slot_advance(rx, 1);
			rx->m = 0;
		}
		rx->part = rx->m != 0;
		rx->cum[0] = rx->cum[1] = 0;
		memset(rx->ps, 0, sizeof(rx->ps));
	}
	const int64_t u = rx->t_slot + 25 * rx->m;
	rx->e0 = (u + 11) / 12;
	rx->a = (int)(12 * rx->e0 - u);
	rx->e1 = rx->e0 + (rx->a < 2 ? 5 : 4);              /* a chip is 50 units = 4 or 5 samples */
}

/* The carrier offset is known better by df: with one crystal behind carrier and sample clock, so is the drift. */
static void freq_adjust(struct wcdma_rx *rx, float df)
{
	if (rx->faint) return;              /* nothing there: the carrier stays as it is */
	rx->freq_hz += df;
	if (rx->carrier_hz > 0) rx->rate -= (float)WCDMA_SLOT_UNITS * df / rx->carrier_hz;
}

/* ---- slot search (25.211 5.3.3.5: the P-SCH is the first 256 chips of every slot) ------------------------------------ */

static void search_begin(struct wcdma_rx *rx)
{
	rx->stage = WCDMA_SEARCH;
	rx->faint = 0, rx->sch = rx->level = 0;
	rx->k = rx->slots = 0;
	rx->freq_hz = rx->frac = 0;
	rx->rate = rx->rate0;
	rx->reacq = 0;
	memset(rx->sh, 0, sizeof(rx->sh));
	memset(rx->sc, 0, sizeof(rx->sc));
	memset(rx->sp, 0, sizeof(rx->sp));
	memset(rx->d, 0, sizeof(rx->d));
	rx->t_slot = 12 * rx->n;            /* any grid will do: half-chip 0 is the next one */
	rx->regrid = 1;
}

/* One half-chip. A 16-chip piece of the P-SCH times the conjugate of the piece before has the same phase for all 15
 * pairs and in every slot (the carrier offset's turn in 16 chips), whatever the offset up to +-120 kHz: so the 15
 * products are added with the P-SCH's signs, and the sums of all slots on top of each other. */
static void search_halfchip(struct wcdma_rx *rx, int hi, int hq)
{
	const uint32_t k = rx->k++;
	int32_t ci = 0, cq = 0, di = 0, dq = 0;

	rx->sh[k & 31][0] = (int16_t)hi;
	rx->sh[k & 31][1] = (int16_t)hq;
	for (int i = 0; i < 16; i++) {      /* the 16 chips that began 30 half-chips ago, against a */
		const int16_t *h = rx->sh[(k - 30 + 2 * i) & 31];

		ci += wcdma_sch_a[i] * h[0];
		cq += wcdma_sch_a[i] * h[1];
	}
	int32_t *c = rx->sc[(k - 30) & 63], *p = rx->sp[(k - 62) & 511];
	const int32_t *c0 = rx->sc[(k - 62) & 63];      /* the piece 16 chips earlier */

	c[0] = ci >> 3;
	c[1] = cq >> 3;
	p[0] = (c[0] * c0[0] + c[1] * c0[1]) >> 8;
	p[1] = (c[1] * c0[0] - c[0] * c0[1]) >> 8;
	if (k < 510) return;
	for (int j = 0; j < 15; j++) {      /* a P-SCH that began 510 half-chips ago: its 15 pairs */
		const int32_t *q = rx->sp[(k - 510 + 32 * j) & 511];
		const int sign = wcdma_sch_sign[j] * wcdma_sch_sign[j + 1];

		di += sign * q[0];
		dq += sign * q[1];
	}
	int32_t *d = rx->d[(k - 510) % WCDMA_HC];

	d[0] += di;
	d[1] += dq;
}

static uint32_t magnitude(const int32_t v[2])      /* within 7 % */
{
	const uint32_t a = (uint32_t)(v[0] < 0 ? -v[0] : v[0]), b = (uint32_t)(v[1] < 0 ? -v[1] : v[1]);

	return a > b ? a + (b >> 2) + (b >> 3) : b + (a >> 2) + (a >> 3);
}

/* End of a searched slot: is one half-chip far above the others? Then the slot starts there, and the sum's phase is
 * the carrier offset. */
static void search_slot(struct wcdma_rx *rx)
{
	uint64_t sum = 0;
	uint32_t peak = 0;
	int best = 0;

	if (++rx->slots < SEARCH_MIN) return;
	for (int s = 0; s < WCDMA_HC; s++) {
		const uint32_t v = magnitude(rx->d[s]);

		sum += v;
		if (v > peak) peak = v, best = s;
	}
	rx->search_ratio = sum ? (float)peak * WCDMA_HC / (float)sum : 0;
	if (rx->search_ratio <= SEARCH_RATIO) {
		if (rx->slots >= SEARCH_SLOTS) rx->searches++, search_begin(rx);
		return;
	}
	const float y0 = (float)magnitude(rx->d[(best + WCDMA_HC - 1) % WCDMA_HC]), y2 = (float)magnitude(rx->d[(best + 1) % WCDMA_HC]);
	const float bend = y0 - 2 * (float)peak + y2;       /* a parabola through the peak and its neighbours */

	rx->t_slot += 25 * best + (bend < 0 ? lrintf(12.5f * (y0 - y2) / bend) : 0);
	freq_adjust(rx, atan2f((float)rx->d[best][1], (float)rx->d[best][0]) * (SEG_HZ / TAU));
	rx->stage = WCDMA_FRAMES;
	rx->nsl = -FREQ_SLOTS;
	memset(rx->ssc, 0, sizeof(rx->ssc));
	memset(rx->racc, 0, sizeof(rx->racc));
	rx->regrid = 1;
}

/* ---- frame and code group (the S-SCH), timing ---------------------------------------------------------------------- */

/* The slot's first 256 chips, taken `off` half-chips from where they are thought to be: every 16 chips against the
 * first and the second half of a. */
static void sch_sums(const struct wcdma_rx *rx, int off, int32_t half[16][2][2])
{
	memset(half, 0, 16 * sizeof(*half));
	for (int j = 0; j < 16; j++) {
		const int16_t (*h)[2] = rx->win + WCDMA_WIN + 1 + off + 32 * j;

		for (int i = 0; i < 16; i++) {
			half[j][i >> 3][0] += wcdma_sch_a[i] * h[2 * i][0];
			half[j][i >> 3][1] += wcdma_sch_a[i] * h[2 * i][1];
		}
	}
}

/* What turns 16 pieces of 16 chips back by a carrier offset. */
static void turn_table(float hz, float turn[16][2])
{
	const float c = cosf(-TAU * hz / SEG_HZ), s = sinf(-TAU * hz / SEG_HZ);

	turn[0][0] = 1, turn[0][1] = 0;
	for (int j = 1; j < 16; j++) {
		turn[j][0] = turn[j - 1][0] * c - turn[j - 1][1] * s;
		turn[j][1] = turn[j - 1][0] * s + turn[j - 1][1] * c;
	}
}

/* The 16 pieces turned back and added up as the P-SCH and, if asked, as the 16 S-SCH codes. */
static void sch_corr(int32_t half[16][2][2], float turn[16][2], float p[2], float ssc[16][2])
{
	p[0] = p[1] = 0;
	for (int j = 0; j < 16; j++) {
		const float c = turn[j][0], s = turn[j][1];
		const float ar = (float)(half[j][0][0] + half[j][1][0]), ai = (float)(half[j][0][1] + half[j][1][1]);

		p[0] += (float)wcdma_sch_sign[j] * (ar * c - ai * s);
		p[1] += (float)wcdma_sch_sign[j] * (ar * s + ai * c);
		if (ssc) {
			const float br = (float)(half[j][0][0] - half[j][1][0]), bi = (float)(half[j][0][1] - half[j][1][1]);

			ssc[j][0] = (float)wcdma_sch_z[j] * (br * c - bi * s);
			ssc[j][1] = (float)wcdma_sch_z[j] * (br * s + bi * c);
		}
	}
	if (!ssc) return;
	for (int span = 1; span < 16; span *= 2)        /* Hadamard transform: entry k becomes code k + 1 */
		for (int i = 0; i < 16; i++) {
			if (i & span) continue;
			for (int q = 0; q < 2; q++) {
				const float u = ssc[i][q], v = ssc[i + span][q];

				ssc[i][q] = u + v;
				ssc[i + span][q] = u - v;
			}
		}
}

/* Chips of code n into the frame's code; meanwhile the sample side must not use it (codes is odd). */
static void scramble_gen(struct wcdma_rx *rx, unsigned n, unsigned from, unsigned count) { rx->codes++, wcdma_scramble(rx->zi, rx->zq, n, from, count), rx->codes++; }

/* 5.2.3.2: the 15 S-SCH codes of a frame name the code group and where the frame begins. */
static void frame_decide(struct wcdma_rx *rx)
{
	float best = 0, second = 0;
	int group = 0, shift = 0;

	for (int g = 0; g < 64; g++)
		for (int sh = 0; sh < 15; sh++) {
			float v = 0;

			for (int r = 0; r < 15; r++) v += rx->ssc[r][wcdma_ssc[g][(r + sh) % 15] - 1];
			if (v > best) second = best, best = v, group = g, shift = sh;
			else if (v > second) second = v;
		}
	rx->group_ratio = second > 0 ? best / second : 0;
	if (rx->group_ratio <= GROUP_RATIO) {
		if (rx->nsl >= FRAME_SLOTS) rx->searches++, search_begin(rx);
		return;
	}
	rx->group = group;
	rx->slot = ((rx->nsl - 1) % 15 + shift) % 15;      /* the slot we are in */
	rx->stage = WCDMA_CODE;
	rx->part = 1;                       /* it is not whole any more for the pilot */
	rx->cand_seen = 0;
	memset(rx->sum16, 0, sizeof(rx->sum16));
	for (unsigned k = 0; k < 8; k++)    /* the group's 8 codes: code k is tried in slot k, so a frame's code holds a slot of each */
		scramble_gen(rx, 16 * (8 * (unsigned)group + k), WCDMA_SLOT * k, WCDMA_SLOT);
}

/* Once a slot, when its first 256 chips and WCDMA_WIN half-chips more are in. */
static void sch_slot(struct wcdma_rx *rx)
{
	float p[2], e[2], l[2], ssc[16][2], turn[16][2];
	int32_t half[16][2][2];
	int best = 0;

	turn_table(rx->freq_hz, turn);
	if (rx->reacq) {                    /* after a gap: where is the P-SCH strongest? Once its usual power is known, a short look near by does (all of it takes longer than a slot). */
		const int slots = rx->sch > 0 ? REACQ_SLOTS / 2 : REACQ_SLOTS, near = rx->sch > 0 ? REACQ_NEAR : WCDMA_WIN;
		float sum = 0;

		rx->part = 1, best = WCDMA_WIN;
		for (int o = WCDMA_WIN - near; o <= WCDMA_WIN + near; o++) {
			sch_sums(rx, o - WCDMA_WIN, half);
			sch_corr(half, turn, p, NULL);
			sum += rx->racc[o] += p[0] * p[0] + p[1] * p[1];
			if (rx->racc[o] > rx->racc[best]) best = o;
		}
		if (--rx->reacq) return;
		if (rx->sch > 0 ? rx->racc[best] > 0.5f * (float)slots * rx->sch : rx->racc[best] * (2 * WCDMA_WIN + 1) >= 5 * sum) rx->t_slot += 25 * (best - WCDMA_WIN), rx->regrid = 1;
		else if ((rx->looks += (uint8_t)slots) < REACQ_LONGEST) rx->reacq = slots;      /* no peak: a fade, perhaps */
		else rx->searches++, search_begin(rx);
		memset(rx->racc, 0, sizeof(rx->racc));
		return;
	}
	sch_sums(rx, -1, half);
	sch_corr(half, turn, e, NULL);
	sch_sums(rx, 1, half);
	sch_corr(half, turn, l, NULL);
	const float early = e[0] * e[0] + e[1] * e[1], late = l[0] * l[0] + l[1] * l[1], both = early + late;

	/* A slot with far less than the others: a fade, or a cell that is silent just now (one on a single board has to be, to listen). Nothing is followed in it. */
	rx->faint = both < FAINT * rx->sch;
	if (!rx->faint) rx->sch += (both - rx->sch) / 8;
	if (both > 0 && !rx->faint) {       /* timing loop on the P-SCH half a chip early and late */
		const float err = (late - early) / both;

		rx->frac += TIME_KP * err;
		rx->rate += TIME_KI * err;
	}
	if (rx->stage != WCDMA_FRAMES) return;
	sch_sums(rx, 0, half);
	if (rx->nsl < 0) {                  /* first the carrier offset to 1 kHz: the search's figure can be 10 kHz off, and 256 chips fade at 15 */
		for (int b = 0; b < FREQ_BINS; b++) {
			turn_table(rx->freq_hz + FREQ_STEP * (float)(b - FREQ_BINS / 2), turn);
			sch_corr(half, turn, p, NULL);
			rx->racc[b] += p[0] * p[0] + p[1] * p[1];
			if (rx->racc[b] > rx->racc[best]) best = b;
		}
		if (++rx->nsl) return;
		const float y0 = rx->racc[best ? best - 1 : 0], y2 = rx->racc[best < FREQ_BINS - 1 ? best + 1 : best], bend = y0 - 2 * rx->racc[best] + y2;

		freq_adjust(rx, FREQ_STEP * ((float)(best - FREQ_BINS / 2) + (bend < 0 ? 0.5f * (y0 - y2) / bend : 0)));
		return;
	}
	sch_corr(half, turn, p, ssc);
	for (int k = 0; k < 16; k++)        /* the S-SCH has the P-SCH's phase (25.211 5.3.3.5) */
		rx->ssc[rx->nsl % 15][k] += ssc[k][0] * p[0] + ssc[k][1] * p[1];
	if (++rx->nsl >= 15) frame_decide(rx);
}

/* ---- pilot, P-CCPCH, S-CCPCH ----------------------------------------------------------------------------------------- */

/* 25.212: the P-CCPCH bits of a 20 ms block's two frames -> 246 bits + 16 CRC + 8 tail, a bit a byte. Second interleaver: 9 rows of 30, sent column by
 * column; first interleaver of a 20 ms block: every other coded bit is in the first frame. No rate matching. */
static int bch_decode(const int8_t *f0, const int8_t *f1, uint8_t bits[270], uint8_t *trace)
{
	int8_t coded[540];
	int any = 0;

	for (int j = 0; j < 30; j++)
		for (int r = 0; r < 9; r++) {
			coded[2 * (30 * r + wcdma_col30[j])] = f0[9 * j + r];
			coded[2 * (30 * r + wcdma_col30[j]) + 1] = f1[9 * j + r];
		}
	wcdma_viterbi(coded, 270, 2, 16, bits, trace);
	for (int i = 0; i < WCDMA_BCH_BITS; i++) any |= bits[i];
	return any && wcdma_crc_good(bits, WCDMA_BCH_BITS, 16);     /* no block is all 0: sfn-Prime 0 carries the master block */
}

/* A frame's 270 P-CCPCH bits are in. The BCH block is two frames long and starts in an even frame (25.211 5.3.3.3,
 * 25.331 10.2.48): which frames are even, the CRC tells. */
void wcdma_rx_bch(struct wcdma_rx *rx, const int8_t *f0, const int8_t *f1, int odd)
{
	uint8_t bits[270];

	if (bch_decode(f0, f1, bits, rx->work)) {
		rx->locked = 1;
		rx->tti = (uint8_t)odd;
		rx->miss = rx->fails = 0;
		rx->blocks_ok++;
		if (rx->block) rx->block(rx, bits);
	} else if (rx->locked) {
		rx->blocks_bad++;
		if (++rx->fails >= 4) rx->locked = 0;
	}
}

static void frame_done(struct wcdma_rx *rx)
{
	if (rx->have_prev && (!rx->locked || ((rx->frame ^ rx->tti) & 1) == 0))
		(rx->later ? rx->later : wcdma_rx_bch)(rx, rx->soft[!(rx->frame & 1)], rx->soft[rx->frame & 1], rx->frame & 1);
	rx->have_prev = 1;
	/* A code that never gave a block was a wrong one; else the pilot says when the cell is gone, and a phone that sends much reads few blocks. */
	if ((rx->miss += rx->dark == 0) > (rx->blocks_ok ? 8 * LOST_FRAMES : LOST_FRAMES)) rx->searches++, search_begin(rx);
}

/* End of a slot with the code (or the 8 candidates) at work: 10 pilot symbols and 9 P-CCPCH symbols from the 160 sums. */
static void track_slot(struct wcdma_rx *rx)
{
	const float step = -TAU * rx->freq_hz / SEG_HZ, cs = cosf(step), sn = sinf(step);
	float wr = cosf(rx->phase), wi = sinf(rx->phase), cp[10][2], cc[10][2], sy[40][2] = {{0}}, x[2] = {0, 0}, h[2] = {0, 0}, energy = 0;
	const unsigned wide = rx->s_log2sf ? rx->s_log2sf - 4U : 4U, each = 16U >> wide;	/* the S-CCPCH: a symbol is 2^wide sums, a code of the tree's first sixteenth turns whole sums; symbols in 256 chips */

	for (int k = 0; k < 10; k++) {
		cp[k][0] = cp[k][1] = cc[k][0] = cc[k][1] = 0;
		for (int j = 0; j < 16; j++) {  /* each sum turned back by the carrier offset */
			const int32_t *s = rx->sum16[16 * k + j];
			const float r = (float)s[0] * wr - (float)s[1] * wi, i = (float)s[0] * wi + (float)s[1] * wr, w = wr;

			cp[k][0] += r, cp[k][1] += i;
			cc[k][0] += j < 8 ? r : -r, cc[k][1] += j < 8 ? i : -i;
			const unsigned to = each * (unsigned)k + ((unsigned)j >> wide), minus = rx->s_signs >> (j & 15) & 1U;
			sy[to][0] += minus ? -r : r, sy[to][1] += minus ? -i : i;
			wr = w * cs - wi * sn;
			wi = w * sn + wi * cs;
		}
		h[0] += cp[k][0], h[1] += cp[k][1];
		energy += cp[k][0] * cp[k][0] + cp[k][1] * cp[k][1];
		if (k > 1) {                    /* the pilot's turn from one symbol to the next: what is left of the offset (symbol 0 has the SCH in it) */
			x[0] += cp[k][0] * cp[k - 1][0] + cp[k][1] * cp[k - 1][1];
			x[1] += cp[k][1] * cp[k - 1][0] - cp[k][0] * cp[k - 1][1];
		}
	}
	rx->phase = fmodf(rx->phase + 160 * step, TAU);
	memset(rx->sum16, 0, sizeof(rx->sum16));

	if (rx->stage == WCDMA_CODE) {
		int best = 0, second = -1;

		if (rx->slot < 8) {
			rx->cand_e[rx->slot] = energy;
			rx->cand_x[rx->slot][0] = x[0], rx->cand_x[rx->slot][1] = x[1];
			rx->cand_seen |= (uint8_t)(1 << rx->slot);
		}
		if (rx->cand_seen != 0xff) return;
		for (int k = 1; k < 8; k++) {
			if (rx->cand_e[k] > rx->cand_e[best]) second = best, best = k;
			else if (second < 0 || rx->cand_e[k] > rx->cand_e[second]) second = k;
		}
		rx->code_ratio = rx->cand_e[second] > 0 ? rx->cand_e[best] / rx->cand_e[second] : 0;
		if (rx->code_ratio <= CODE_RATIO) {
			rx->searches++, search_begin(rx);
			return;
		}
		rx->code = 8 * rx->group + best;
		scramble_gen(rx, 16 * (unsigned)rx->code, 0, WCDMA_FRAME);
		freq_adjust(rx, atan2f(rx->cand_x[best][1], rx->cand_x[best][0]) * (SYM_HZ / TAU));
		rx->stage = WCDMA_TRACK;
		rx->fill = -1, rx->fill2 = 255;
		rx->have_prev = rx->locked = 0;
		rx->miss = rx->fails = 0;
		return;
	}
	freq_adjust(rx, AFC_GAIN * atan2f(x[1], x[0]) * (SYM_HZ / TAU));

	/* The pilot is (1 + j) times the channel (25.211 5.3.3.1); the slot's mean is the estimate. P-CCPCH symbol times
	 * its conjugate times (1 + j): bit 0 on I, bit 1 on Q, 0 = +1 (5.1.1.1). Scaled to +-32 at the pilot's level. */
	const float power = h[0] * h[0] + h[1] * h[1], scale = 320.0f / ((power > FAINT * rx->level ? power : rx->level) + 1e-9f);     /* (a faint slot's bits count next to nothing) */

	if (!rx->faint) rx->level += (power - rx->level) / 8;

	if (rx->slot == 0) rx->fill = rx->dark = 0;
	rx->dark += rx->faint;
	if (rx->faint ? ++rx->gone > 15 * LOST_FRAMES : (rx->gone = 0)) {
		rx->searches++, search_begin(rx);
		return;
	}
	if (rx->fill != rx->slot) rx->fill = -1;
	else {
		int8_t *soft = rx->soft[rx->frame & 1] + 18 * rx->slot;

		for (int k = 1; k < 10; k++) {  /* symbol 0 is the SCH's time: no P-CCPCH */
			const float tr = cc[k][0] * h[0] + cc[k][1] * h[1], ti = cc[k][1] * h[0] - cc[k][0] * h[1];
			const float bi = scale * (tr - ti), bq = scale * (tr + ti);

			*soft++ = (int8_t)(bi > 127 ? 127 : bi < -127 ? -127 : lrintf(bi));
			*soft++ = (int8_t)(bq > 127 ? 127 : bq < -127 ? -127 : lrintf(bq));
		}
		rx->fill++;
	}
	for (unsigned k = 0; k < 10 && rx->sccpch; k++) {	/* the same for the S-CCPCH, 256 chips after 256 chips, in its own frames */
		const unsigned part = (10U * (unsigned)rx->slot + k + 150U - rx->s_offset) % 150U;

		if (part == 0) rx->fill2 = 0;
		if (rx->fill2 != part) {
			rx->fill2 = 255;
			continue;
		}
		for (unsigned n = 0; n < each; n++) {
			const float *const c = sy[each * k + n], tr = c[0] * h[0] + c[1] * h[1], ti = c[1] * h[0] - c[0] * h[1];
			const float bi = 2 * (float)each * scale * (tr - ti), bq = 2 * (float)each * scale * (tr + ti);

			rx->soft2[2 * (each * part + n)] = (int8_t)(bi > 127 ? 127 : bi < -127 ? -127 : lrintf(bi));
			rx->soft2[2 * (each * part + n) + 1] = (int8_t)(bq > 127 ? 127 : bq < -127 ? -127 : lrintf(bq));
		}
		if (++rx->fill2 == 150) rx->sccpch(rx, rx->soft2, rx->frame - (rx->s_offset != 0));
	}
	if (rx->slot < 14) return;
	if (rx->fill == 15) frame_done(rx);
	else rx->have_prev = 0;
}

/* ---- front end ------------------------------------------------------------------------------------------------------- */

/* In the stored capture. The samples of one chip are summed (a rectangle instead of the root raised cosine: about 1 dB lost), once every half chip. */
static void halfchip(struct wcdma_rx *rx)
{
	int hi = (int32_t)(rx->ps[rx->e1 & 7][0] - rx->ps[rx->e0 & 7][0]) * (1 << rx->up);
	int hq = (int32_t)(rx->ps[rx->e1 & 7][1] - rx->ps[rx->e0 & 7][1]) * (1 << rx->up);

	hi = hi > 8191 ? 8191 : hi < -8191 ? -8191 : hi;    /* so that no later sum can overflow */
	hq = hq > 8191 ? 8191 : hq < -8191 ? -8191 : hq;
	search_halfchip(rx, hi, hq);
	if (++rx->m < WCDMA_HC) {            /* the next half-chip: 25 units = 2 1/12 samples on */
		rx->e0 += 2;
		if (--rx->a < 0) rx->a += 12, rx->e0++;
		rx->e1 = rx->e0 + (rx->a < 2 ? 5 : 4);
		return;
	}
	search_slot(rx);                    /* the slot is over */
	if (!rx->regrid) slot_advance(rx, 1);
	grid_set(rx, rx->regrid);
	rx->regrid = 0;
}

/* A piece's level: the left shift that brings its mean size to 64..128, if it was less. */
static int8_t level_up(const uint32_t *words, int count, int di, int dq)
{
	uint32_t level = 0;
	int8_t up = 0;

	for (int k = 0; k < count; k++) level += (uint32_t)(abs(esp_sdr_rx_i(words[k]) - di) + abs(esp_sdr_rx_q(words[k]) - dq));
	while (up < 6 && level < (128U * (uint32_t)count) >> up) up++;
	return up;
}

void wcdma_rx_feed(struct wcdma_rx *rx, const uint32_t *words, int count)
{
	int32_t si = 0, sq = 0;

	for (int k = 0; k < count; k++) si += esp_sdr_rx_i(words[k]), sq += esp_sdr_rx_q(words[k]);
	const int di = si / count, dq = sq / count;         /* the piece's mean: the receiver's DC offset */

	rx->dc[0] = (float)di, rx->dc[1] = (float)dq;
	if (rx->up < 0) rx->up = level_up(words, count, di, dq);
	for (int k = 0; k < count; k++) {
		rx->cum[0] += (uint32_t)(esp_sdr_rx_i(words[k]) - di);
		rx->cum[1] += (uint32_t)(esp_sdr_rx_q(words[k]) - dq);
		rx->n++;
		rx->ps[rx->n & 7][0] = rx->cum[0];
		rx->ps[rx->n & 7][1] = rx->cum[1];
		if (rx->stage == WCDMA_SEARCH && rx->n == rx->e1) halfchip(rx);
	}
}

/* The stream goes on `samples` later (or earlier), and that figure may be some samples off (two captures timed by the cycle counter): the slot start is
 * looked for again within +-16 chips. */
static void skip(struct wcdma_rx *rx, int64_t samples)
{
	rx->n += samples;
	if (rx->stage == WCDMA_SEARCH) search_begin(rx);
	else {
		const int64_t u = 12 * rx->n - rx->t_slot;

		slot_advance(rx, (int)(u >= 0 ? u / WCDMA_SLOT_UNITS : -((WCDMA_SLOT_UNITS - 1 - u) / WCDMA_SLOT_UNITS)));
		rx->reacq = rx->sch > 0 ? REACQ_SLOTS / 2 : REACQ_SLOTS, rx->looks = 0, rx->gone = 0;
		memset(rx->racc, 0, sizeof(rx->racc));
		memset(rx->ssc, 0, sizeof(rx->ssc));
		memset(rx->sum16, 0, sizeof(rx->sum16));
		rx->nsl = -FREQ_SLOTS;
		rx->fill = -1, rx->fill2 = 255;
		rx->have_prev = 0;
	}
	grid_set(rx, 1);
	rx->regrid = 0;
}

void wcdma_rx_sccpch(struct wcdma_rx *rx, unsigned log2sf, unsigned code, unsigned offset)
{
	rx->fill2 = 255, rx->s_log2sf = (uint8_t)log2sf, rx->s_offset = (uint8_t)offset, rx->s_signs = 0;
	for (unsigned j = 0; j < 16; j++) rx->s_signs |= (uint16_t)(wcdma_ovsf(log2sf, code, 16 * j % (1U << log2sf)) << j);
}

void wcdma_rx_reset(struct wcdma_rx *rx)
{
	memset(&rx->stage, 0, sizeof(*rx) - offsetof(struct wcdma_rx, stage));       /* no copy: it is 52 KB, more than a task's stack */
	rx->up = -1;
	search_begin(rx);
	grid_set(rx, 1);
	rx->regrid = 0;
}

void wcdma_rx_code(struct wcdma_rx *rx, unsigned n) { scramble_gen(rx, n, 0, 38400); }   /* for the PC's comparison */

/* ---- the lean way (wcdma_rx.h) ----------------------------------------------------------------------------------------- */

static inline int ones16(uint32_t v)    /* bits set among the lower 16 */
{
	v = (v & 0x5555) + (v >> 1 & 0x5555);
	v = (v & 0x3333) + (v >> 2 & 0x3333);
	v = (v + (v >> 4)) & 0x0f0f;
	return (int)((v + (v >> 8)) & 0x1f);
}

#ifndef ESP_PLATFORM	/* (on the chip: wcdma_lean16.S) */
/* 16 chips from w on, times the conjugate of their code. A chip
 * is 50 units: 4 samples, or 5 when the phase says so (the fifth has the DC taken off here, the others later). The code's
 * conjugate is (1 - j) times 1, j, -1 or -j (bit c of zi: chip c's I is -1; of zx: its I and Q differ): u is the sum of the
 * chips times that power of j, and (1 - j) is left to the caller. Returns the word after the last chip. */
const uint32_t *wcdma_lean16(const uint32_t *w, uint32_t zi, uint32_t zx, int *phase, const int32_t dc[2], int32_t u[2])
{
	int a = *phase, ur = 0, ui = 0;

	for (int c = 0; c < 16; c++, w += 4) {
		int hi = esp_sdr_rx_i(w[0]) + esp_sdr_rx_i(w[1]) + esp_sdr_rx_i(w[2]) + esp_sdr_rx_i(w[3]);
		int hq = esp_sdr_rx_q(w[0]) + esp_sdr_rx_q(w[1]) + esp_sdr_rx_q(w[2]) + esp_sdr_rx_q(w[3]);

		if ((a -= 2) < 0) a += 12, hi += esp_sdr_rx_i(w[4]) - dc[0], hq += esp_sdr_rx_q(w[4]) - dc[1], w++;
		if (zx >> c & 1) {
			if (zi >> c & 1) ur += hq, ui -= hi;
			else ur -= hq, ui += hi;
		} else if (zi >> c & 1) ur -= hi, ui -= hq;
		else ur += hi, ui += hq;
	}
	u[0] = ur, u[1] = ui;
	*phase = a;
	return w;
}
#endif

/* The slot's raw words, as far as they have come. p: sample n. */
static WCDMA_HOT void lean_words(struct wcdma_lean *l, const uint32_t *p, int have)
{
	int n = have - (l->w0 + l->got);

	if (!l->out || n <= 0) return;
	if (n > WCDMA_LEAN_WORDS - l->got) n = WCDMA_LEAN_WORDS - l->got;
	memcpy(l->out->words + l->got, p + l->w0 + l->got, (size_t)n * sizeof(*p));
	l->got = (int16_t)(l->got + n);
}

/* A slot is over: it is handed on, the grid moves by what the slot side has asked for, the next slot begins. */
static WCDMA_HOT void lean_slot(struct wcdma_lean *l, const uint32_t *p, int have)
{
	struct wcdma_lean_slot *const s = l->next(l, l->run ? l->out : NULL);

	if (l->run) {
		const float turn = l->turn, d = l->frac + l->rate + (turn - l->turned);
		int move = (int)d;

		if ((float)move > d) move--;
		l->turned = turn;
		l->frac = d - (float)move;
		l->seq++;
		if (move < -12 * WCDMA_LEAN_SLACK) move += WCDMA_SLOT_UNITS, l->seq++;    /* too far back: the slot after it */
		l->t_slot += WCDMA_SLOT_UNITS + move;
		const int a = l->a - move, q = a >= 0 ? a / 12 : -((11 - a) / 12);

		l->e -= q, l->a = (int16_t)(a - 12 * q);
	}
	l->run = 1, l->g = 0, l->out = s;
	if (!s) return;
	s->t_slot = l->t_slot, s->frac = l->frac, s->turned = l->turned, s->seq = l->seq, s->codes = l->rx->codes;
	s->dc[0] = l->dc[0], s->dc[1] = l->dc[1];
	s->slot = l->slot0 >= 0 && !(s->codes & 1) ? (int32_t)((l->seq + (uint32_t)l->slot0) % 15U) : -1;
	l->w0 = l->e - WCDMA_LEAN_BACK, l->got = 0;
	lean_words(l, p, have);
}

/* 16 chips, piece i of the code's frame, times its conjugate and without the DC; returns the word after them. */
static WCDMA_HOT inline const uint32_t *piece(const struct wcdma_rx *rx, unsigned i, const uint32_t *w, int *a, const int32_t dc[2], int32_t sum[2])
{
	const uint32_t zi = rx->zi[i >> 1] >> (i << 4 & 16), zq = rx->zq[i >> 1] >> (i << 4 & 16);
	const int si = 16 - 2 * ones16(zi), sq = 16 - 2 * ones16(zq);      /* the code's own sum: what it makes of the DC */
	int32_t u[2];

	w = wcdma_lean16(w, zi, zi ^ zq, a, dc, u);
	sum[0] = u[0] + u[1] - 4 * (dc[0] * si + dc[1] * sq);
	sum[1] = u[1] - u[0] - 4 * (dc[1] * si - dc[0] * sq);
	return w;
}

/* The work that begins before sample `stop` and lies whole in p[.. have). p: sample n. */
static WCDMA_HOT void lean_run(struct wcdma_lean *l, const uint32_t *p, int have, int stop)
{
	lean_words(l, p, have);
	while (l->e < stop && l->e + WCDMA_LEAN_PIECE <= have) {
		struct wcdma_lean_slot *const s = l->out;
		int a = l->a;

		if (l->g == 160) {
			lean_slot(l, p, have);
			continue;
		}
		if (s && s->slot >= 0) {
			l->e = (int32_t)(piece(l->rx, (unsigned)s->slot * 160U + (unsigned)l->g, p + l->e, &a, s->dc, s->sum16[l->g]) - p);
		} else {
			for (a -= 32, l->e += 64; a < 0; a += 12) l->e++;
		}
		l->a = (int16_t)a;
		l->g++;
	}
}

WCDMA_HOT void wcdma_lean_feed(struct wcdma_lean *l, const uint32_t *words, int count)
{
	enum { EARLY = WCDMA_LEAN_BACK + WCDMA_LEAN_SLACK };    /* what a slot's start may need of the words before it */
	const int more = count < WCDMA_LEAN_JOIN + 16 ? count : WCDMA_LEAN_JOIN;
	int from;

	if (l->kept) {                      /* the work around the join runs on a copy of both ends */
		memcpy(l->keep + l->kept, words, (size_t)more * sizeof(*words));
		lean_run(l, l->keep + l->kept, more, EARLY);
	}
	if (count > more || !l->kept) lean_run(l, words, count, count);
	from = l->e - EARLY;                /* kept for the next piece: from where the next work may begin */
	if (from > count) from = count;
	if (from >= 0) memcpy(l->keep, words + from, (size_t)(count - from) * sizeof(*words));
	else memmove(l->keep, l->keep + l->kept + from, (size_t)(count - from) * sizeof(*words));   /* a short piece: it is all in the copy */
	l->kept = (int16_t)(count - from);
	l->n += count, l->e -= count, l->w0 -= count;
}

void wcdma_lean_start(struct wcdma_lean *l, struct wcdma_rx *rx, int64_t n)
{
	skip(rx, n - rx->n);
	while (rx->t_slot < 12 * (n + WCDMA_LEAN_BACK + WCDMA_LEAN_SLACK)) slot_advance(rx, 1);    /* the first slot whose words are all in the stream */
	rx->seq = 0;
	l->rx = rx;
	l->slot0 = -1;
	l->turn = l->turned = 0, l->rate = rx->rate, l->frac = rx->frac;
	l->dc[0] = (int32_t)lrintf(rx->dc[0]), l->dc[1] = (int32_t)lrintf(rx->dc[1]);
	l->out = NULL;
	l->n = n, l->t_slot = rx->t_slot, l->seq = 0;
	l->e = (int32_t)((rx->t_slot + 11) / 12 - n);
	l->a = (int16_t)(12 * (n + l->e) - rx->t_slot);
	l->g = 160, l->run = l->kept = l->got = 0;
}

void wcdma_rx_slot(struct wcdma_rx *rx, struct wcdma_lean *l, const struct wcdma_lean_slot *s)
{
	const int gap = (int)(s->seq - rx->seq), k = rx->slot + gap;
	const int64_t u = s->t_slot - 25 * (WCDMA_WIN + 1);     /* the first half-chip of the window */
	const uint32_t *p = s->words + WCDMA_LEAN_BACK + ((u + 11) / 12 - (s->t_slot + 11) / 12);
	int32_t si = 0, sq = 0;
	int a = (int)(12 * ((u + 11) / 12) - u);

	/* The frame's count goes by the sample side's slots; a slot left out breaks the frame being collected. */
	rx->frame += k / 15, rx->slot = k % 15, rx->seq = s->seq;
	if (gap > 1) {
		rx->fill = -1, rx->fill2 = 255, rx->have_prev = 0;
		if (rx->stage == WCDMA_FRAMES && rx->nsl > 0) rx->nsl += gap - 1;
	}
	if (fabsf(l->turn - s->turned) > 12) {      /* taken before a jump it was told of: not this slot */
		rx->fill = -1, rx->fill2 = 255, rx->have_prev = 0;
		if (rx->stage == WCDMA_FRAMES && rx->nsl > 0) rx->nsl++;
		return;
	}
	rx->t_slot = s->t_slot, rx->frac = s->frac;

	/* The receiver's DC: the mean of every fourth raw word, smoothed over 16 slots. */
	for (int i = 0; i < WCDMA_LEAN_WORDS; i += 4) si += esp_sdr_rx_i(s->words[i]), sq += esp_sdr_rx_q(s->words[i]);
	rx->dc[0] += ((float)si / (WCDMA_LEAN_WORDS / 4) - rx->dc[0]) / 16;
	rx->dc[1] += ((float)sq / (WCDMA_LEAN_WORDS / 4) - rx->dc[1]) / 16;
	const int di = (int)lrintf(rx->dc[0]), dq = (int)lrintf(rx->dc[1]);

	l->dc[0] = di, l->dc[1] = dq;

	/* The half-chips around the slot's first 256 chips, as halfchip() makes them. */
	for (int w = 0; w < 512 + 2 * WCDMA_WIN + 2; w++) {
		const int n = a < 2 ? 5 : 4;
		int hi = -n * di, hq = -n * dq;

		for (int i = 0; i < n; i++) hi += esp_sdr_rx_i(p[i]), hq += esp_sdr_rx_q(p[i]);
		hi *= 1 << rx->up, hq *= 1 << rx->up;
		rx->win[w][0] = (int16_t)(hi > 8191 ? 8191 : hi < -8191 ? -8191 : hi);
		rx->win[w][1] = (int16_t)(hq > 8191 ? 8191 : hq < -8191 ? -8191 : hq);
		p += 2;                         /* the next half-chip: 25 units = 2 1/12 samples on */
		if (--a < 0) a += 12, p++;
	}

	rx->part = 0;
	sch_slot(rx);
	if (rx->stage >= WCDMA_CODE && !rx->part && s->slot == rx->slot && s->codes == rx->codes) {
		memcpy(rx->sum16, s->sum16, sizeof(rx->sum16));
		track_slot(rx);
	} else rx->fill = -1, rx->fill2 = 255, rx->have_prev = 0;
	rx->part = rx->regrid = 0;
	if (rx->stage == WCDMA_SEARCH) {    /* lost: a stored capture must find the slot again */
		l->slot0 = -1;
		return;
	}
	l->turn += (float)(rx->t_slot - s->t_slot) + (rx->frac - s->frac);
	l->rate = rx->rate;
	l->slot0 = rx->stage >= WCDMA_CODE ? (rx->slot + 15 - (int)(s->seq % 15U)) % 15 : -1;
}

/* ---- the answer to a knock (25.211 5.3.3.7) ---------------------------------------------------------------------------- */

/* Symbol k of the answer's slot (256 chips), from `words` + shift: against the pilot's code and the answer's. */
static WCDMA_HOT void symbol(const struct wcdma_ai *ai, const uint32_t *words, int k, float pilot[2], float answer[2])
{
	const struct wcdma_rx *const rx = ai->rx;
	const double u = ai->at + 256.0 * k * (50.0 + (double)rx->rate / WCDMA_SLOT);
	const int e = (int)ceil(u / 12.0);
	const float step = -TAU * rx->freq_hz / SEG_HZ, cs = cosf(step), sn = sinf(step), from = fmodf(16.0f * step * (float)k, TAU);
	float wr = cosf(from), wi = sinf(from);
	int a = 12 * e - (int)floor(u);

	if (a > 11) a = 11;
	words += e + ai->shift;
	pilot[0] = pilot[1] = answer[0] = answer[1] = 0;
	for (int j = 0; j < 16; j++) {
		int32_t s[2];

		words = piece(rx, (ai->chip / 16U + 2400U + (unsigned)(16 * k + j)) % 2400U, words, &a, ai->dc, s);
		const float r = (float)s[0] * wr - (float)s[1] * wi, i = (float)s[0] * wi + (float)s[1] * wr, w = wr;

		pilot[0] += r, pilot[1] += i;
		if (ai->signs >> j & 1U) answer[0] -= r, answer[1] -= i;
		else answer[0] += r, answer[1] += i;
		wr = w * cs - wi * sn, wi = w * sn + wi * cs;
	}
}

void wcdma_ai_start(struct wcdma_ai *ai, const struct wcdma_rx *rx, double at, unsigned chip, unsigned code, unsigned signature)
{
	*ai = (struct wcdma_ai){.rx = rx, .at = at, .chip = chip, .signature = (uint8_t)signature};
	for (unsigned j = 0; j < 16; j++) ai->signs |= (uint16_t)(wcdma_ovsf(8, code, 16 * j) << j);
}

WCDMA_HOT void wcdma_ai_time(struct wcdma_ai *ai, const uint32_t *words)
{
	const int from = (int)(ai->at / 12.0) - 2100;
	float top = 0, p[2], q[2];
	int best = 0, si = 0, sq = 0;

	for (int i = 0; i < 512; i++) si += esp_sdr_rx_i(words[from + 4 * i]), sq += esp_sdr_rx_q(words[from + 4 * i]);
	ai->dc[0] = si / 512, ai->dc[1] = sq / 512;
	for (ai->shift = -8; ai->shift <= 8; ai->shift += 2) {
		symbol(ai, words, -1, p, q);
		if (p[0] * p[0] + p[1] * p[1] > top) top = p[0] * p[0] + p[1] * p[1], best = ai->shift;
	}
	ai->shift = best;
}

WCDMA_HOT int wcdma_ai_read(struct wcdma_ai *ai, const uint32_t *words, float amplitude)
{
	float sum[2] = {0, 0}, power = 1e-9f, level = 0;

	for (int k = 1; k < WCDMA_AI_SYMBOLS; k++) {        /* (symbol 0 has the SCH in it) */
		float p[2], q[2];

		symbol(ai, words, k, p, q);
		sum[0] += p[0], sum[1] += p[1], power += p[0] * p[0] + p[1] * p[1];
		level += (wcdma_parity(ai->signature & (unsigned)k) ? -1.0f : 1.0f) * (p[0] * q[0] + p[1] * q[1]);
	}
	ai->pilot = (sum[0] * sum[0] + sum[1] * sum[1]) / ((WCDMA_AI_SYMBOLS - 1) * power);
	ai->level = level / (power * amplitude);
	if (ai->pilot < 0.5f || power < FAINT * ai->rx->level / 100 * (WCDMA_AI_SYMBOLS - 1)) return 0;     /* the cell is not there */
	return ai->level > 0.5f ? 1 : ai->level < -0.5f ? -1 : 0;
}
