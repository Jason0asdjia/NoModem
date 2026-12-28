/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_tx.h. Plain C, nothing allocated, no radio call: the PC runs the same file. */
#include "umts_tx.h"

#include <math.h>
#include <string.h>

/* The 300 bits of each of the two frames, as they go on the slots: first interleaver of 2 columns (frame f gets every second bit), each frame's 192 bits
 * repeated to 300 (e_ini 1, e_plus 384, e_minus 216: 25.212 4.2.7.5 for one channel alone), second interleaver. */
static void coded(const uint8_t block[21], uint32_t out[2][10])
{
	uint8_t c[384], x[300];

	(void)wcdma_encode(block, 168, 16, 2, c);
	for (unsigned f = 0; f < 2; f++) {
		unsigned n = 0;
		int e = 1;

		for (unsigned i = 0; i < 192; i++)
			for (x[n++] = c[f + 2 * i], e -= 216; e <= 0; e += 384) x[n++] = c[f + 2 * i];
		for (unsigned j = 0; j < 300; j++) out[f][j >> 5] |= (uint32_t)x[30 * (j % 10) + wcdma_col30[j / 10]] << (j & 31U);
	}
}

static uint32_t word(int i, int q) { return ((uint32_t)i & 0x3ffU) | ((uint32_t)q & 0x3ffU) << 10; }

void umts_burst_init(struct umts_burst *b, const struct wcdma_prach *code, unsigned sig, const uint8_t block[21], int ppb, int hz)
{
	memset(b, 0, sizeof(*b));
	b->code = code;
	/* 12 / 125 x 2^32, rounded up: so the word at a whole chip count is the new chip's (it is 1.4e-9 too much: nothing in 41 ms) */
	b->step = (uint32_t)((412316860416LL - (412316860416LL * ppb + 500000000) / 1000000000 + 999) / 1000);
	b->turn = (uint32_t)(int32_t)lrint(hz * (4294967296.0 * 32 / 3840000));
	for (int a = 0; a < TX_TURNS; a++) {
		const float c = cosf(6.2831853f * (float)a / TX_TURNS), s = sinf(6.2831853f * (float)a / TX_TURNS);

		for (int v = 0; v < 12; v++) {          /* the message's 8 values; exp(j (pi/4 + r pi/2)) */
			const int r = v - 8, i = v < 8 ? (v & 2 ? -1 : 1) * (v & 1 ? 7 : 1) : r == 1 || r == 2 ? -5 : 5, q = v < 8 ? (v & 4 ? -1 : 1) * (v & 1 ? 1 : 7) : r >= 2 ? -5 : 5;

			b->pal[a][v] = word((int)lrintf(TX_UNIT * ((float)i * c - (float)q * s)), (int)lrintf(TX_UNIT * ((float)i * s + (float)q * c)));
		}
	}
	for (unsigned i = 0; i < 32; i++) b->sig |= (uint32_t)wcdma_parity(sig & i) << i;   /* 25.213 Table 3: Hadamard, natural order */
	for (unsigned i = 0; i < 128; i++) b->cd[i >> 5] |= wcdma_ovsf(7, 8 * sig, i) << (i & 31U);
	for (unsigned i = 0; i < 256; i++) b->cc[i >> 5] |= wcdma_ovsf(8, 16 * sig + 15, i) << (i & 31U);
	coded(block, b->data);
	for (unsigned i = 0; i < 150; i++)      /* a slot: 8 pilot bits and 2 TFCI bits (TFCI 0: both 0) */
		b->ctrl[i >> 5] |= (i % 10 < 8 ? wcdma_rach_pilot[i / 10] >> (i % 10) & 1U : 0U) << (i & 31U);
}

/* The 32 chips of word j of the burst as three bit planes that index pal. */
static inline const uint32_t *planes(const struct umts_burst *b, uint32_t j, uint32_t p[3])
{
	const int32_t after = (int32_t)j - TURNS_ANSWER / 32;

	if (after >= 0) j = (uint32_t)after;                    /* the second knock and the message */
	else if (j >= WCDMA_PRE / 32) j = TX_CHIPS / 32;          /* between them: nothing */
	if (j < WCDMA_PRE / 32) {                 /* code x signature x j^k: the turn is k + 2 x minus */
		p[0] = 0xaaaaaaaaU, p[1] = 0xccccccccU ^ b->code->c1[j] ^ b->sig, p[2] = 0;
		return b->pal[j * b->turn >> 28] + 8;
	}
	if (j < WCDMA_MSG_AT / 32 || j >= TX_CHIPS / 32) {
		p[0] = p[1] = p[2] = 0;
		return b->pal[0] + 12;
	}
	/* (4 D + 3 j C) c1 (1 + j w) = c1 (4 D - 3 C w + j (4 D w + 3 C)): D = C w gives (c1 D, 7 c1 C), else (7 c1 D, -c1 C). */
	const uint32_t i = (j - WCDMA_MSG_AT / 32) % (WCDMA_FRAME / 32), f = (j - WCDMA_MSG_AT / 32) / (WCDMA_FRAME / 32);
	const uint32_t a = b->code->c1[WCDMA_PRE / 32 + i], w = b->code->w[WCDMA_PRE / 32 + i];
	const uint32_t d = b->cd[i & 3U] ^ -(b->data[f][i >> 7] >> (i >> 2 & 31U) & 1U);    /* a data symbol is 4 words, a control symbol 8 */
	const uint32_t c = b->cc[i & 7U] ^ -(b->ctrl[i >> 8] >> (i >> 3 & 31U) & 1U);

	p[0] = d ^ c ^ w, p[1] = a ^ d, p[2] = a ^ c ^ p[0];
	return b->pal[j * b->turn >> 28];
}

/* A chip is 10 or 11 sample times (125 / 12): 11 words are written for each and the place moves on by the true count. */
WCDMA_HOT bool umts_burst_bank(const struct umts_burst *b, unsigned bank, uint32_t *words)
{
	const uint32_t step = b->step, ten = 10U * step, from = bank * TX_BANK, last = (uint32_t)((uint64_t)(from + TX_PLAYED) * step >> 32);
	const uint64_t ph = (uint64_t)from * step;
	const uint32_t again = last >= TURNS_ANSWER ? TURNS_ANSWER : 0;     /* this bank reaches the second knock */
	uint32_t chip = (uint32_t)(ph >> 32), frac = (uint32_t)ph, *w = words, *const end = words + TX_PLAYED;
	uint32_t run = ~frac / step + 1U;       /* sample times until the next chip begins: the first chip may be cut */

	if (chip >= again + WCDMA_PRE && (!again || last - again < WCDMA_MSG_AT || chip - again >= TX_CHIPS)) return false;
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
