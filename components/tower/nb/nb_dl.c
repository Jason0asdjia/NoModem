/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See nb_dl.h. */
#include "nb_dl.h"

#include <math.h>
#include <string.h>

#include "enb_code.h"

enum { SI_RNTI = 0xffff, RES = NB_RES, EVERY = 64 /* frames from one SI message to the next */, AGAIN = 8 /* sent twice, so many frames apart */ };
#define R2 0.70710678f

/* The messages (36.331) */

void nb_put(struct nb_pen *p, uint32_t value, int bits)
{
	for (; bits--; p->at++) p->b[p->at / 8] |= (uint8_t)((value >> bits & 1U) << (7 - p->at % 8));
}

int nb_mib(const struct nb_cell *c, uint32_t frame, uint8_t *b)
{
	struct nb_pen p = {b, 0};
	nb_put(&p, frame >> 6 & 15U, 4);
	nb_put(&p, frame >> 10 & 3U, 2);
	nb_put(&p, 2, 4);			/* SIB1: 208 bits, 16 times in 2.56 s */
	nb_put(&p, c->starts % 32U, 5);
	nb_put(&p, 0, 1);			/* no access barring */
	nb_put(&p, 3, 2);			/* standalone */
	nb_put(&p, 0, 5 + 11);
	return p.at;
}

int nb_sib1(const struct nb_cell *c, uint32_t frame, uint8_t *b)
{
	struct nb_pen p = {b, 0};
	nb_put(&p, 1, 2);			/* SIB1 */
	nb_put(&p, 0x200, 10);			/* p-Max, nothing else that is optional */
	nb_put(&p, frame >> 12 & 255U, 8);	/* hyper frame */
	nb_put(&p, 0, 3 + 1);			/* one network; no attach without a session */
	nb_put(&p, 1, 1);
	for (int d = 100; d; d /= 10) nb_put(&p, c->mcc / (unsigned)d % 10U, 4);
	nb_put(&p, 0, 1);
	nb_put(&p, c->mnc / 10U, 4), nb_put(&p, c->mnc % 10U, 4);
	nb_put(&p, 1, 1);			/* not reserved for the operator */
	nb_put(&p, c->tac, 16), nb_put(&p, c->id, 28);
	nb_put(&p, !c->barred, 1);
	nb_put(&p, 0, 1);
	nb_put(&p, 70 - 58, 6);			/* from -116 dBm on, about 10 dB over a device's own noise: a device that measures less does not stay, however well it reads */
	nb_put(&p, 0, 5);
	nb_put(&p, 30 + 10, 6);			/* ... and is too weak to reach the cell: p-Max 10 dBm */
	nb_put(&p, 0, 8);			/* band 1 */
	nb_put(&p, 0, 3);			/* one SI message: every 64 frames, from every 8th frame on, SIB2 alone, 208 bits, in a window of 160 ms */
	nb_put(&p, 0, 3), nb_put(&p, 2, 2), nb_put(&p, 0, 5), nb_put(&p, 2, 3);
	nb_put(&p, 0, 3);
	return p.at;
}

int nb_sib2(const struct nb_cell *c, uint8_t *b)
{
	static const struct { uint8_t value, bits; } f[] = {
		{0, 2 + 1 + 2 + 5 + 4}, {0, 1 + 2},	/* a list of one: SIB2 */
		{0, 1 + 1},				/* no downlink gaps */
		/* rach-ConfigCommon: 10 preambles, 6 dB more each, aimed at -90 dBm; an answer within 10 search spaces, a winner within 64 */
		{0, 1 + 1}, {6, 4}, {3, 2}, {15, 4}, {0, 2}, {7, 3}, {7, 3},
		{1, 2},					/* changes at every 32 paging cycles: 40.96 s */
		{0, 2}, {3, 4}, {0, 4},			/* paging: every 1.28 s, in one of the even frames, one repetition: the silences for the knocks begin in odd ones, and a device
							 * at rest looks for its cell at this moment only */
		/* nprach-Config: format 0; every 320 ms, 16 ms after it: it hits one MIB, no NPSS and no NSSS; tones 0 to 11, all for a Msg3 of one tone; 10 preambles,
		 * each once; the answer's search space: one subframe in 16 */
		{0, 1 + 1 + 2}, {4, 3}, {1, 3}, {0, 3}, {0, 2}, {3, 2}, {6, 3}, {0, 3}, {0, 4}, {4, 3}, {0, 2},
	}, g[] = {
		{0, 2 + 2}, {0, 3}, {0, 1 + 5},		/* npusch-ConfigCommon: Msg4's acknowledgement once; no group hopping */
		{126 - 78, 8}, {7, 3}, {6 + 1, 3},	/* power: -78 dBm at the cell, the whole path loss; Msg3 12 dB over the preamble */
		{0, 1}, {3, 3}, {3, 3}, {6, 3}, {6, 3}, {3, 3}, {0, 3},	/* t300, t301 10 s; t310 8 s, n310 10, t311 10 s, n311 1 */
		{0, 1 + 5}, {7, 3},			/* the uplink 190 MHz below; time alignment without end */
	};
	struct nb_pen p = {b, 0};
	for (unsigned i = 0; i < sizeof(f) / sizeof(f[0]); i++) nb_put(&p, f[i].value, f[i].bits);
	nb_put(&p, (uint32_t)(c->nrs_dbm + 60), 7);
	for (unsigned i = 0; i < sizeof(g) / sizeof(g[0]); i++) nb_put(&p, g[i].value, g[i].bits);
	return p.at;
}

/* CRC and convolutional code of n bits */
static void code(const uint8_t *msg, int n, int length, uint32_t poly, uint32_t mask, uint8_t *w)
{
	uint8_t bits[NB_BLOCK_BITS + 24] = {0};
	for (int i = 0; i < n; i++) bits[i] = msg[i / 8] >> (7 - i % 8) & 1;
	const uint32_t crc = enb_crc(bits, n, length, poly) ^ mask;
	for (int i = 0; i < length; i++) bits[n + i] = crc >> (length - 1 - i) & 1;
	enb_conv(bits, n + length, w);
}

void nb_dl_block(const uint8_t *msg, int n, uint8_t *w) { code(msg, n, ENB_CRC24A, 0, w); }
void nb_dl_dci(const uint8_t *msg, int n, uint16_t rnti, uint8_t w[NB_DCI_CODED]) { code(msg, n, ENB_CRC16, rnti, w); }

/* The signals */

static bool pilot(const struct nb_cell *c, int l, int k, bool two)
{
	return l % 7 >= 5 && (k + 6 - c->pci % 6 + (l % 7 == 6 ? 3 : 0)) % (two ? 3 : 6) == 0;
}

/* QPSK: bits from w (around after n of them), from bit `from` on, scrambled from there on, on count tones or all that are free from symbol
 * `first` on. broadcast: a MIB's place, which leaves out what a 4G cell of 4 ports and two NB-IoT ports would need; then turned by its own sequence, too. */
static void qpsk(const struct nb_cell *c, struct nb_tone s[NB_SYMBOLS][NB_TONES], const uint8_t *w, int n, int from, uint32_t init, uint32_t turned)
{
	srsran_sequence_state_t scr, rot;
	float a[2], b[2];
	srsran_sequence_state_init(&scr, init);
	srsran_sequence_state_advance(&scr, (uint32_t)from);
	if (turned) srsran_sequence_state_init(&rot, turned);
	for (int l = turned ? 3 : 0, i = from; l < NB_SYMBOLS; l++)
		for (int k = 0; k < NB_TONES; k++) {
			const bool crs = l % 7 < 2 || l % 7 == 4;
			if (pilot(c, l, k, turned) || (turned && crs && k % 3 == c->pci % 3)) continue;
			srsran_sequence_state_gen_f(&scr, R2, a, 2);
			struct nb_tone x = {w[i % n] ? -a[0] : a[0], w[(i + 1) % n] ? -a[1] : a[1]};
			i += 2;
			if (turned) {		/* by 1, -1, j, -j */
				srsran_sequence_state_gen_f(&rot, 1, b, 2);
				if (b[1] < 0) x = (struct nb_tone){-x.re, -x.im};
				if (b[0] < 0) x = (struct nb_tone){-x.im, x.re};
			}
			s[l][k] = x;
		}
}

void nb_dl_send(const struct nb_cell *c, struct nb_tone s[NB_SYMBOLS][NB_TONES], const uint8_t *w, int n, int i, uint32_t from, uint16_t rnti)
{
	qpsk(c, s, w, n, 2 * RES * i, ((uint32_t)rnti << 14) + (rnti ? from / 10U % 2U << 13 : 0) + (from % 10U << 9) + c->pci, 0);
}

/* exp(-j pi u n (n + 1) / length) */
static struct nb_tone chu(int u, int n, int length)
{
	const float a = (float)(u * n * (n + 1) % (2 * length)) * (float)M_PI / (float)length;
	return (struct nb_tone){cosf(a), -sinf(a)};
}

static void primary(struct nb_tone s[NB_SYMBOLS][NB_TONES])
{
	for (int l = 3; l < NB_SYMBOLS; l++)
		for (int k = 0; k < 11; k++) {
			const float sign = l == 7 || l == 8 || l == 12 ? -1.0f : 1.0f;
			const struct nb_tone x = chu(5, k, 11);
			s[l][k] = (struct nb_tone){sign * x.re, sign * x.im};
		}
}

static void secondary(const struct nb_cell *c, uint32_t frame, struct nb_tone s[NB_SYMBOLS][NB_TONES])
{
	static const uint8_t mask[4] = {0, 31, 63, 127};	/* the binary sequences of 36.211: Hadamard rows */
	for (int n = 0; n < 132; n++) {
		struct nb_tone x = chu(c->pci % 126 + 3, n % 131, 131);
		if (__builtin_parity(n % 128 & mask[c->pci / 126])) x = (struct nb_tone){-x.re, -x.im};
		for (int q = (int)(frame / 2 % 4) * n % 4; q; q--) x = (struct nb_tone){x.im, -x.re};	/* 33 / 132 of a turn each */
		s[3 + n / 12][n % 12] = x;
	}
}

/* SIB1's 16 repetitions stand in subframe 4 of the even frames, or of the odd ones in a cell with an odd number (36.213 table 16.4.1.3-4). */
static uint32_t odd;
void nb_dl_init(struct nb_cell *c)
{
	uint8_t b[NB_SI_BITS / 8] = {0};
	float r[2 * 111];
	(void)nb_sib2(c, b);
	nb_dl_block(b, NB_SI_BITS, c->si);
	c->si_at = 8, odd = c->pci % 2U;
	for (int ns = 0; ns < 20; ns++)
		for (int i = 0; i < 2; i++) {
			srsran_sequence_state_t q;
			srsran_sequence_state_init(&q, 1024U * (7U * (unsigned)(ns + 1) + 5U + (unsigned)i + 1U) * (2U * c->pci + 1U) + 2U * c->pci + 1U);
			srsran_sequence_state_gen_f(&q, 1, r, 222);
			for (int k = 0; k < 4; k++) c->pilot[ns][i][k] = (int8_t)r[218 + k];	/* the middle of 110 blocks */
		}
}

bool nb_dl_free(uint32_t n)
{
	const uint32_t sf = n % 10U, frame = n / 10U, si = frame % EVERY % AGAIN + (frame % EVERY >= 2 * AGAIN ? 2 : 0);
	const bool even = frame % 2U == 0;
	if (sf == 0 || sf == 5 || (sf == 4 && frame % 2U == odd) || (even && sf == 9)) return false;
	return !(si == 0 || (si == 1 && sf < 3 - odd));	/* its 8 subframes: 6 or 7 of an even frame, the rest of the next */
}

bool nb_dl_subframe(struct nb_cell *c, uint32_t n, struct nb_tone s[NB_SYMBOLS][NB_TONES])
{
	const uint32_t frame = n / 10U, sfn = frame % 1024U, id = c->pci;
	const int sf = (int)(n % 10U);
	const bool even = frame % 2U == 0;
	/* carrying system information: a sequence for each transmission, by the frame it began in */
#define BCCH(f) (((uint32_t)SI_RNTI << 15) + (id + 1U) * ((f) % 1024U % 61U + 1U))
	memset(s, 0, sizeof(struct nb_tone) * NB_SYMBOLS * NB_TONES);
	if (sf == 0) {
		if (frame % 64U == 0) {
			uint8_t b[5] = {0};
			code(b, nb_mib(c, frame, b), ENB_CRC16, 0, c->mib);
		}
		if (frame % EVERY == 0 || frame % EVERY == AGAIN) c->si_at = 0, c->si_from = (int)sfn;
	}
	if (sf == 5) return primary(s), false;
	if (sf == 9 && even) return secondary(c, frame, s), false;
	for (int l = 5; l < NB_SYMBOLS; l += l == 6 ? 6 : 1)
		for (int k = 0, m = 0; k < NB_TONES; k++) {
			if (!pilot(c, l, k, false)) continue;
			const int8_t *r = c->pilot[2 * sf + l / 7][l % 7 - 5] + 2 * m++;
			s[l][k] = (struct nb_tone){R2 * r[0], R2 * r[1]};
		}
	if (sf == 0) return qpsk(c, s, c->mib, 150, 200 * (int)(frame % 64U / 8U), id, (id + 1U) * (sfn % 8U + 1U) * (sfn % 8U + 1U) * (sfn % 8U + 1U) * 512U + id), false;
	if (sf == 4 && frame % 2U == odd) {
		if (frame % 4096U == odd) {
			uint8_t b[NB_SIB1_BITS / 8] = {0};
			(void)nb_sib1(c, frame, b);
			nb_dl_block(b, NB_SIB1_BITS, c->sib1);
		}
		return qpsk(c, s, c->sib1, sizeof(c->sib1), 2 * RES * (int)(frame % 16U / 2U), BCCH((frame & ~15U) + odd), 0), false;
	}
	if (c->si_at < 8) return qpsk(c, s, c->si, sizeof(c->si), 2 * RES * c->si_at++, BCCH((uint32_t)c->si_from), 0), false;
	return true;
}
