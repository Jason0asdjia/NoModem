/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See wcdma_dl.h. Written from 3GPP TS 25.211, 25.212, 25.213. What runs once per bank is in RAM, and reads nothing from the flash. */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "wcdma_dl.h"

enum { CPB = 24, WPB = 250, FRAME_BLOCKS = 38400 / CPB, BANK_BLOCKS = 16000 / WPB, BANK0_BLOCK = 384 / CPB, SCH_BLOCKS = 13, SCH_BEFORE = 8,
       A = 14, A_PS = 22 };    /* levels, in steps of the 8-bit value: the unit (the pilot is two), and the P-SCH */
#define DUMMY 0xaaaaaaaaU      /* C(256,128): every other chip -1 */

static int psc_chip(int n) { return wcdma_sch_sign[n >> 4] * wcdma_sch_a[n & 15]; }
static int ssc_chip(int k, int n)      /* code k = 1..16, chip n: row 16 (k - 1) of the Hadamard matrix times z */
{
	const int z = wcdma_sch_z[n >> 4] * ((n & 15) < 8 ? wcdma_sch_a[n & 15] : -wcdma_sch_a[n & 15]);
	return wcdma_parity((unsigned)(16 * (k - 1)) & (unsigned)n) ? -z : z;
}

/* The pulse: root raised cosine, roll-off 0.22, t in chips. */
static double rrc(double t)
{
	const double a = 0.22, pi = 3.14159265358979323846;
	if (fabs(t) < 1e-9) return 1 - a + 4 * a / pi;
	if (fabs(fabs(4 * a * t) - 1) < 1e-9) return a / sqrt(2.0) * ((1 + 2 / pi) * sin(pi / (4 * a)) + (1 - 2 / pi) * cos(pi / (4 * a)));
	return (sin(pi * t * (1 - a)) + 4 * a * t * cos(pi * t * (1 + a))) / (pi * t * (1 - (4 * a * t) * (4 * a * t)));
}
/* Value n of a block (0..127; a value sent twice stands for the middle of its two DAC samples) is at chip time
 * (n + 0.25) 24 / 125. The pulse there of the chip `chip` (relative to the block), each computed once. */
enum { NEAR = 10 };
static double pulse(double *cache, int n, int chip)
{
	const double t = (n + 0.25) * CPB / 125.0;
	const int k = chip - (int)floor(t) + NEAR;
	if (k < 0 || k > 2 * NEAR) return rrc(t - chip);
	double *const v = &cache[n * (2 * NEAR + 1) + k];
	if (*v == 0) *v = rrc(t - chip);
	return *v;
}
static int first_chip(int v) { return 3 * v - 4; }   /* a vector's 12 chips begin here */

/* [vector 8][window 2][pattern 64][16 values]: bit j of the pattern is the window's chip j; 1 = the chip is -1. */
static void table(int8_t *t, int amp, double *cache)
{
	for (int v = 0; v < 8; v++)
		for (int win = 0; win < 2; win++)
			for (int pat = 0; pat < 64; pat++)
				for (int i = 0; i < 16; i++) {
					double sum = 0;
					for (int j = 0; j < 6; j++) sum += (pat >> j & 1 ? -1 : 1) * pulse(cache, 16 * v + i, first_chip(v) + 6 * win + j);
					*t++ = (int8_t)rint(amp * sum);
				}
}

/* The piece added around the SCH's 256 chips: [phase 3][block 13][vector 8][I 16, Q 16]. I: the P-SCH. Q: minus
 * what the +1 chips make that stand in the P-CCPCH's place there. */
static void sch_piece(int8_t *t, double *cache)
{
	for (int ph = 0; ph < 3; ph++) {
		const int c0 = 2560 * ph % CPB + CPB * 100, b0 = (c0 - SCH_BEFORE) / CPB;
		for (int blk = 0; blk < SCH_BLOCKS; blk++)
			for (int v = 0; v < 8; v++)
				for (int q = 0; q < 2; q++)
					for (int i = 0; i < 16; i++) {
						const int n = 16 * v + i, base = (b0 + blk) * CPB, first = base + first_chip(v);
						const double time = base + (n + 0.25) * CPB / 125.0;
						double sum = 0;
						for (int chip = (int)floor(time) - 9; chip <= (int)floor(time) + 9; chip++) {
							if (chip < c0 || chip >= c0 + 256 || fabs(time - chip) >= 9.0 || (q && (chip < first || chip >= first + 12))) continue;
							sum += (q ? 1 : psc_chip(chip - c0)) * pulse(cache, n, chip - base);
						}
						*t++ = (int8_t)rint(-(q ? A : A_PS) * sum);
					}
	}
}

/* Is frame block b inside a stored SCH piece? The piece of slot s starts in the block that holds chip 2560 s - 8. */
static int sch_at(int b, int *phase)
{
	for (int s = 0; s < 15; s++) {
		const int s0 = (2560 * s - SCH_BEFORE + 38400) / CPB % FRAME_BLOCKS, d = (b - s0 + FRAME_BLOCKS) % FRAME_BLOCKS;
		if (d < SCH_BLOCKS) { *phase = s % 3; return d; }
	}
	return -1;
}

int wcdma_dl_init(struct wcdma_dl *c, unsigned psc, void *(*alloc)(size_t bytes), double *cache)
{
	static const DRAM_ATTR uint16_t mult[8] __attribute__((aligned(16))) = {16384, 256, 16384, 256, 16384, 256, 16384, 256};
	_Static_assert(WCDMA_WORK == 128 * (2 * NEAR + 1) * sizeof(double), "work space");
	memset(c, 0, sizeof(*c)), memset(cache, 0, WCDMA_WORK);
	for (int i = 0; i < 3; i++) c->t[i] = alloc(16384);
	c->sch = alloc(3 * SCH_BLOCKS * 256), c->s_i = alloc(WCDMA_FRAME_WORDS * 4), c->s_q = alloc(WCDMA_FRAME_WORDS * 4);
	if (!c->t[0] || !c->t[1] || !c->t[2] || !c->sch || !c->s_i || !c->s_q) return -1;
	for (int i = 0; i < 3; i++) table(c->t[i], A << (2 - i), cache), c->job.t[i] = c->t[i];
	sch_piece(c->sch, cache);
	wcdma_scramble(c->s_i, c->s_q, 16 * psc, 0, WCDMA_FRAME);
	for (int slot = 0; slot < 15; slot++)        /* a = -1 (no transmit diversity): the chips are minus the code's */
		for (int n = 0; n < 256; n++)
			if (ssc_chip(wcdma_ssc[psc / 8 % 64][slot], n) > 0) c->ssch[slot][n >> 5] |= 1U << (n & 31);
	/* The calls of each of the 25 banks of a frame: a new one where being beside an SCH changes. */
	for (int p = 0; p < WCDMA_FRAME_BANKS; p++) {
		struct wcdma_run *r = NULL;
		for (int j = 0, prev = -2; j < BANK_BLOCKS; j++) {
			int phase = 0;
			const int at = sch_at((BANK0_BLOCK + BANK_BLOCKS * p + j) % FRAME_BLOCKS, &phase);
			if (!r || (at < 0) != (prev < 0) || (at >= 0 && at != prev + 1)) {
				if (c->runs[p] == WCDMA_MAX_RUNS) return -1;
				r = &c->run[p][c->runs[p]++];
				*r = (struct wcdma_run){.j = (uint8_t)j, .phase = (int8_t)(at < 0 ? -1 : phase), .at = (uint8_t)(at < 0 ? 0 : at)};
			}
			r->n++, prev = at;
		}
	}
	c->job.y = c->y[0], c->job.k = mult, c->ai_slot = TURNS_AICH;
	return 0;
}

/* ---- transport coding, on the other core (25.212 4.2, 4.3) ---------------------------------------------------- */

uint32_t wcdma_page_frame(uint64_t imsi, uint32_t from, uint32_t *pi)
{
	const unsigned own = (unsigned)(imsi % 128);           /* the PICH frame: its number = IMSI mod 128, or 8 later */
	const uint32_t at = from + ((UMTS_TURNS ? turns_page(own) : own) - from) % 128, sfn = at % 4096;
	*pi = 1U << (imsi / 8192 % 18 + 18 * (sfn + sfn / 8 + sfn / 64 + sfn / 512) % 144 / 8) % 18;
	return at + 1;
}

/* A block coded, and its rate matching by repetition (4.2.7.5 with e_ini 1, e_plus 2 n, e_minus 2 more): n + more bits. */
static int repeated(const uint8_t *block, int bits, int more, uint8_t *out)
{
	const uint8_t *const x = out + more;    /* in one place: what is written never passes what is read */
	uint8_t *o = out;
	const int n = (int)wcdma_encode(block, (unsigned)bits, 16, 2, out + more);
	for (int m = 0, e = 1; m < n; m++)
		for (*o++ = x[m], e -= 2 * more; e <= 0; e += 2 * n) *o++ = x[m];
	return (int)(o - out);
}

static void put(uint8_t *out, int at, unsigned bit) { if (bit) out[at >> 3] |= (uint8_t)(1U << (at & 7)); }

void wcdma_frame_code(struct wcdma_frame *fr, uint32_t frame, const uint8_t bch[31], const uint8_t *pch, const uint8_t *fach, int fach_bits, uint32_t pi, const struct dch_cfg *dpch)
{
	uint8_t m[1080];
	const int format = !fach ? 0 : fach_bits == WCDMA_FACH_BITS ? 1 : fach_bits == WCDMA_FACH_MID ? 2 : 3;
	fr->frame = ~0U;
	memset(fr->bch, 0, sizeof(fr->bch)), memset(fr->sccpch, 0, sizeof(fr->sccpch));
	(void)wcdma_encode(bch, 246, 16, 2, m);      /* 20 ms: every other bit to each frame; then the second interleaver */
	for (int col = 0, i = 0; col < 30; col++)
		for (int row = 0; row < 9; row++, i++) put(fr->bch, i, m[2 * (row * 30 + wcdma_col30[col]) + (frame & 1U)]);
	/* S-CCPCH, slot format 8: the paging block first, then the FACH's, then nothing (sent as 0). TFCI = blocks of the first + 2 x format of the second; 5: 488 bits.
	 * What is repeated: 4.2.7.2.2.2, by the attributes of block type 5. */
	const uint32_t word = wcdma_tfci_word(format < 3 ? (pch != NULL) + 2U * (unsigned)format : 5);
	int n = 0;
	memset(m, 0, sizeof(m));
	if (pch) n = repeated(pch, WCDMA_PCH_BITS, 148, m);
	if (fach) n += repeated(fach, fach_bits, (const int[4]){0, 20, 40, 54}[format], m + n);
	for (int col = 0, i = 0; n && col < 30; col++)
		for (int row = 0; row < 36; row++, i++) put(fr->sccpch, 80 * (i / 72) + 8 + i % 72, m[row * 30 + wcdma_col30[col]]);
	for (int k = 0; n && k < 120; k++) put(fr->sccpch, 80 * (k / 8) + k % 8, word >> (k & 31) & 1U);
	fr->dpch_there = dpch != NULL, fr->dpch_code = dpch && dpch->sf == 8 ? 0xf0f0f0f0U : 0;
	fr->on = n != 0, fr->pi = pi, fr->frame = frame;
}

/* ---- the bank builder ------------------------------------------------------------------------------------------ */

/* What gen_dl20.py takes for granted. */
_Static_assert(sizeof(void *) != 4 || (offsetof(struct wcdma_job, y) == 16 && offsetof(struct wcdma_job, sch) == 32 && offsetof(struct wcdma_job, a0) == 40 &&
               offsetof(struct wcdma_job, carry) == 48 && sizeof(((struct wcdma_dl *)0)->y[0]) == 200), "gen_dl20.py");

#define MAJ(a, b, c) (((a) & (b)) | ((c) & ((a) ^ (b))))

/* The three streams of the 48 words from word W of frame f, and of the word after. */
static WCDMA_HOT void compose(struct wcdma_dl *c, uint32_t f, unsigned W)
{
	enum { ROW = WCDMA_BANK_WORDS + 2 };
	uint32_t *restrict y = c->y[0];
	const uint32_t *const s_i = c->s_i, *const s_q = c->s_q, *ssch = NULL;
	/* a bit for each 8 chips: their signs */
	static const DRAM_ATTR uint32_t eight[16] = {0, 0xff, 0xff00, 0xffff, 0xff0000, 0xff00ff, 0xffff00, 0xffffff, 0xff000000, 0xff0000ff, 0xff00ff00, 0xff00ffff, 0xffff0000, 0xffff00ff, 0xffffff00, 0xffffffff};
	const uint8_t *data = NULL, *dp = NULL;
	uint32_t code = 0;
	uint32_t n0 = 0, n1 = 0, x2 = 0, on2 = 0, x3 = 0, on3 = 0;
	for (int i = 0; i < 6; i++) y[i * ROW] = y[i * ROW + WCDMA_BANK_WORDS];
	for (int n = 1; n <= WCDMA_BANK_WORDS + 1; n++, W++) {
		y++;
		if (!(W & 7U) || n == 1) {               /* a symbol of 256 chips begins, or the bank */
			if (W == WCDMA_FRAME_WORDS) W = 0, f++;
			const struct wcdma_frame *const fr = &c->ring[f % WCDMA_RING], *const pf = W < 960 ? fr : &c->ring[(f + 1U) % WCDMA_RING];
			const unsigned slot = W / 80, k = W % 80 >> 3, w2 = W + (f & 1U) * WCDMA_FRAME_WORDS, j2 = w2 % 160, np = (W < 960 ? W + 240 : W - 960) >> 3;
			if (fr->frame != f || pf->frame != f + (W >= 960)) c->missing = 1;
			/* 1: the P-CCPCH on C(256,1); in a slot's first 256 chips the S-SCH, and +1 on Q, which the stored piece takes away */
			ssch = k ? NULL : c->ssch[slot];
			const unsigned at = 18 * slot + 2 * k - 2, b = k ? (unsigned)fr->bch[at >> 3] >> (at & 7) : 0;
			n0 = -(b & 1U), n1 = -(b >> 1 & 1U);
			/* 2: the PICH on C(256,2): 8 symbols an indicator, the frame's last 6 symbols off */
			on2 = np < 144 ? ~0U : 0, x2 = on2 ? -(pf->pi >> (np >> 3) & 1U) : DUMMY;
			/* 3: the AICH on C(256,3): 16 symbols, the signature's row of the Hadamard matrix, then 1024 chips off */
			if (j2 == 0) {
				if (UMTS_TURNS) { if ((c->ai_on = c->aich && w2 / 160 == c->ai_slot)) c->ai_sig = c->aich & 15U, c->aich = 0; }
				else c->ai_on = (f / 2 * 15 + w2 / 160) % 12 == WCDMA_RACH_SUBCHANNEL, c->ai_sig = WCDMA_RACH_SIGNATURE;	/* every chance to knock is answered, heard or not */
			}
			on3 = c->ai_on && j2 < 128 ? ~0U : 0, x3 = on3 ? -wcdma_parity(c->ai_sig & j2 >> 3) : DUMMY;
			/* 4: the S-CCPCH on C(64,1) */
			data = fr->on && fr->frame == f ? fr->sccpch : NULL;	/* (not in time: nothing. An old block, an old status among them, would be an error for the phone's RLC) */
			/* 5: the dedicated channel, whatever its code */
			dp = fr->dpch_there && fr->frame == f ? c->dpch[f % 4U] : NULL, code = fr->dpch_code;
		}
		const uint32_t a = s_i[W], q = s_q[W], d = a ^ q, c2 = x2 ^ (on2 & -(W >> 1 & 1U)), c3 = x3 ^ (on3 & -((W >> 1 ^ W >> 2) & 1U));
		uint32_t i1 = 0, q1 = 0, i4 = a ^ ~DUMMY, q4 = q ^ ~DUMMY, i5 = i4, q5 = q4;   /* off: with the other sign than 2 and 3 when they are off */
		/* A symbol's two bits on a code word, times the scrambling code: 1, -j, j or -1 times (a, q). */
		if (ssch) i1 = ssch[W & 7U];
		else {
			const uint32_t t = (d & (n0 ^ n1)) ^ -(W >> 2 & 1U);
			i1 = a ^ t ^ n0, q1 = q ^ t ^ n1;
		}
		if (data) {
			const unsigned b = (unsigned)data[W >> 3] >> (W & 6U);
			const uint32_t m0 = -(b & 1U), m1 = -(b >> 1 & 1U), t = (d & (m0 ^ m1)) ^ -(W & 1U);
			i4 = a ^ t ^ m0, q4 = q ^ t ^ m1;
		}
		if (dp && dp[DCH_WORDS + (W >> 3)] >> (W & 7U) & 1U) {
			const uint32_t m0 = eight[dp[W] & 15U], m1 = eight[dp[W] >> 4], t = (d & (m0 ^ m1)) ^ code;
			i5 = a ^ t ^ m0, q5 = q ^ t ^ m1;
		}
		/* The sum of the five and the pilot, which counts twice. */
		const uint32_t s = i1 ^ c2 ^ c3, u = MAJ(i1, c2 ^ a, c3 ^ a), v = MAJ(s, i4, i5);
		y[4 * ROW] = s ^ i4 ^ i5, y[2 * ROW] = a ^ u ^ v, y[0] = MAJ(a, u, v);
		const uint32_t s_ = q1 ^ c2 ^ c3, u_ = MAJ(q1, c2 ^ q, c3 ^ q), v_ = MAJ(s_, q4, q5);
		y[5 * ROW] = s_ ^ q4 ^ q5, y[3 * ROW] = q ^ u_ ^ v_, y[ROW] = MAJ(q, u_, v_);
	}
}

void wcdma_dl_start(struct wcdma_dl *c, uint32_t frame0)
{
	c->frame0 = frame0, c->aich = 0, c->ai_on = 0, c->missing = 0;
	memset(c->y, 0, sizeof(c->y)), memset(c->job.carry, 0, sizeof(c->job.carry));
}

WCDMA_HOT void wcdma_dl_bank(struct wcdma_dl *c, uint32_t kb, uint32_t *bank)
{
	const uint32_t p = kb % WCDMA_FRAME_BANKS;
	struct wcdma_job *const job = &c->job;
	const struct wcdma_run *r = c->run[p];
	compose(c, c->frame0 + kb / WCDMA_FRAME_BANKS, BANK0_BLOCK * CPB / 32 + WCDMA_BANK_WORDS * p);
	for (int n = c->runs[p]; n > 0; n--, r++) {
		const uint32_t odd = r->j & 1U;
		job->dst = bank + WPB * r->j - 2U * odd;                 /* an odd block starts one value before a 16-byte boundary */
		job->blocks = r->n, job->r = odd, job->bit = (uint32_t)CPB * r->j + 32 - 8;
		if (r->phase < 0) wcdma20_run_plain(job);
		else {
			job->sch = c->sch + ((uint32_t)r->phase * SCH_BLOCKS + r->at) * 256U;
			wcdma20_run_sch(job);
		}
	}
}
