/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_tx.h. Plain C, nothing allocated, no radio call: the PC runs the same file. */
#include "umts_tx.h"

#include <math.h>
#include <string.h>

static uint32_t word(int i, int q) { return ((uint32_t)i & 0x3ffU) | ((uint32_t)q & 0x3ffU) << 10; }

void umts_burst_init(struct umts_burst *b, const struct wcdma_prach *code, const struct umts_rach *r, unsigned sig, unsigned j, const uint8_t *block, int ppb, int hz)
{
	const struct dch_trch *const t = &r->c.t[0];
	const unsigned size = (unsigned)t->bits[r->c.tfc[j][0]];
	const float c = r->gain[j][0], d = r->gain[j][1], unit = TX_LEVEL / sqrtf(2 * (c * c + d * d)), small = unit * (d - c), large = unit * (d + c), knock = TX_LEVEL / sqrtf(2);
	uint8_t x[3 * (8 * TX_BLOCK + 24)];
	unsigned n = 0;

	memset(b, 0, sizeof(*b));
	b->code = code, b->msg = WCDMA_MSG_AT - (r->late ? 0 : WCDMA_MSG_AT - 15360), b->last = b->msg + t->frames * WCDMA_FRAME, b->to = b->last;
	/* 12 / 125 x 2^32, rounded up: so the word at a whole chip count is the new chip's (it is 1.4e-9 too much: nothing in 41 ms) */
	b->step = (uint32_t)((412316860416LL - (412316860416LL * ppb + 500000000) / 1000000000 + 999) / 1000);
	b->turn = (uint32_t)(int32_t)lrint(hz * (4294967296.0 * 32 / 3840000));
	for (int a = 0; a < TX_TURNS; a++) {
		const float co = cosf(6.2831853f * (float)a / TX_TURNS), si = sinf(6.2831853f * (float)a / TX_TURNS);

		for (int v = 0; v < 12; v++) {          /* the message's 8 values; exp(j (pi/4 + turn pi/2)) */
			const int turn = v - 8;
			const float i = v < 8 ? (v & 2 ? -1 : 1) * (v & 1 ? large : small) : turn == 1 || turn == 2 ? -knock : knock, q = v < 8 ? (v & 4 ? -1 : 1) * (v & 1 ? small : large) : turn >= 2 ? -knock : knock;

			b->pal[a][v] = word((int)lrintf(i * co - q * si), (int)lrintf(i * si + q * co));
		}
	}
	for (unsigned i = 0; i < 32; i++) b->sig |= (uint32_t)wcdma_parity(sig & i) << i;   /* 25.213 Table 3: Hadamard, natural order */
	/* 25.212 4.2: the block in one or two frames of 150, 300, 600 or 1200 bits */
	(void)wcdma_encode(block, size, t->crc, t->rate, x);
	for (unsigned f = 0; f < t->frames; f++) n = dch_ul_code(&r->c, f, j, (const uint8_t *const[DCH_TRCHS]){x, x, x, x}, b->data[f]);
	while (150U << b->shift < n) b->shift++;        /* 256 chips a bit, 128, 64, 32; 25.213 4.3.1.3: the codes */
	for (unsigned i = 0; i < 256; i++) b->cd[i >> 5] |= wcdma_ovsf(8U - b->shift, sig << (4 - b->shift), i & (255U >> b->shift)) << (i & 31U), b->cc[i >> 5] |= wcdma_ovsf(8, 16 * sig + 15, i) << (i & 31U);
	b->shift = (uint8_t)(3 - b->shift);
	const uint32_t tfci = wcdma_tfci_word(j);
	for (unsigned i = 0; i < 150; i++)      /* a slot: 8 pilot bits and 2 TFCI bits */
		b->ctrl[i >> 5] |= (i % 10 < 8 ? wcdma_rach_pilot[i / 10] >> (i % 10) & 1U : tfci >> (2 * (i / 10) + i % 10 - 8) & 1U) << (i & 31U);
}

/* The 32 chips of word j of the burst as three bit planes that index pal. */
static inline const uint32_t *planes(const struct umts_burst *b, uint32_t j, uint32_t p[3])
{
	const uint32_t msg = b->msg / 32;

	if (j < WCDMA_PRE / 32) {                 /* code x signature x j^k: the turn is k + 2 x minus */
		p[0] = 0xaaaaaaaaU, p[1] = 0xccccccccU ^ b->code->c1[j] ^ b->sig, p[2] = 0;
		return b->pal[j * b->turn >> 28] + 8;
	}
	if (j < msg || j >= b->last / 32) {
		p[0] = p[1] = p[2] = 0;
		return b->pal[0] + 12;
	}
	/* (d D + c j C) c1 (1 + j w) = c1 (d D - c C w + j (d D w + c C)): D = C w gives (small c1 D, large c1 C), else (large c1 D, -small c1 C). */
	const uint32_t i = (j - msg) % (WCDMA_FRAME / 32), f = (j - msg) / (WCDMA_FRAME / 32), k = i >> b->shift;
	const uint32_t a = b->code->c1[WCDMA_PRE / 32 + i], w = b->code->w[WCDMA_PRE / 32 + i];
	const uint32_t d = b->cd[i & 7U] ^ -(b->data[f][k >> 5] >> (k & 31U) & 1U);
	const uint32_t c = b->cc[i & 7U] ^ -(b->ctrl[i >> 8] >> (i >> 3 & 31U) & 1U);

	p[0] = d ^ c ^ w, p[1] = a ^ d, p[2] = a ^ c ^ p[0];
	return b->pal[j * b->turn >> 28];
}

/* A chip is 10 or 11 sample times (125 / 12): 11 words are written for each and the place moves on by the true count. */
WCDMA_HOT bool umts_burst_bank(const struct umts_burst *b, unsigned bank, uint32_t *words)
{
	const uint32_t step = b->step, ten = 10U * step, from = bank * TX_BANK, last = b->from + (uint32_t)((uint64_t)(from + TX_PLAYED) * step >> 32);
	const uint64_t ph = (uint64_t)from * step + ((uint64_t)b->from << 32);
	uint32_t chip = (uint32_t)(ph >> 32), frac = (uint32_t)ph, *w = words, *const end = words + TX_PLAYED;
	uint32_t run = ~frac / step + 1U;       /* sample times until the next chip begins: the first chip may be cut */

	if (chip >= b->to || (chip >= WCDMA_PRE && last < b->msg)) return false;
	frac += run * step;
	while (w < end) {
		uint32_t p[3];
		const uint32_t *const pal = planes(b, chip >> 5, p);
		uint32_t k = chip & 31U, p0 = p[0] >> k, p1 = p[1] >> k, p2 = p[2] >> k;

		for (; k < 32U && w < end; k++, chip++, p0 >>= 1, p1 >>= 1, p2 >>= 1) {
			const uint32_t v = pal[(p0 & 1U) | (p1 & 1U) << 1 | (p2 & 1U) << 2];

			w[0] = v, w[1] = v, w[2] = v, w[3] = v, w[4] = v, w[5] = v, w[6] = v, w[7] = v, w[8] = v, w[9] = v, w[10] = v;
			w += run;
			const uint32_t f = frac + ten;  /* the next chip: 10 if that passes a whole chip, else 11 */

			run = f < frac ? 10U : 11U, frac = f < frac ? f : f + step;
		}
	}
	return true;
}
