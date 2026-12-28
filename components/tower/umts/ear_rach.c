/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See ear.h: a phone's RACH message out of the recorder's ring.
 * The two formats the cell's system information 5 gives the RACH, one block in 20 ms, CRC 16, rate 1/2, told apart by the TFCI:
 * 0: 168 bits, 192 coded bits a frame repeated to 300 (data spreading factor 128); 1: 360 bits, 384 a frame repeated to 600 (64).
 * 25.211 5.2.2.1.3, 25.212 4.2, 25.213 4.2.2.2, 4.3.1.3, 4.3.2.5. */
#include "ear.h"

#include <math.h>
#include <string.h>

enum { PER = 40, SLOTS = EAR_SLOTS };          /* data symbols of 64 chips a slot (spreading factor 128: two are one bit) */
struct it { const struct ear_rec *r; uint32_t p; };     /* the ring's bytes in time order, from byte number k */
static void it_at(struct it *i, const struct ear_rec *r, uint32_t k) { i->r = r, i->p = k % r->total; }
static inline unsigned it_next(struct it *i)
{
	const struct ear_rec *r = i->r;
	const unsigned b = i->p < r->len[0] ? r->seg[0][i->p] : r->seg[1][i->p - r->len[0]];

	if (++i->p == r->total) i->p = 0;
	return b;
}

static int32_t pk(unsigned b) { return (int32_t)ear_value[b >> 4] * 65536 + ear_value[b & 15]; }      /* packed as ear_front()'s: I x 65536 + Q */

void ear_rec_front(const struct ear_rec *r, double at, double step, int n, int32_t *e)
{
	const uint32_t half = (uint32_t)(step * 32768.0);       /* half a chip in bytes x 65536: under one byte */
	uint32_t pos = (uint32_t)((at - floor(at)) * 65536.0);
	struct it i;
	int32_t g = 0;

	it_at(&i, r, (uint32_t)floor(at));
	int32_t cur = pk(it_next(&i)), next = pk(it_next(&i));

	for (int k = 0; k <= n; k++) {          /* half-chip k: the bytes' area from pos to pos + half, in eighths of a byte */
		const uint32_t end = pos + half;
		const int32_t f = (int32_t)(pos >> 13 & 7U), fe = (int32_t)(end >> 13 & 7U);
		int32_t h;

		if (end >> 16 == pos >> 16) h = cur * (fe - f);
		else {
			h = cur * (8 - f) + next * fe;
			cur = next, next = pk(it_next(&i));
		}
		if (k) e[k - 1] = g + h;        /* a chip: two halves */
		g = h, pos = end & 0xffffU;
	}
}

/* Slot s of the message whose first chip begins at byte `at`: the scrambling code off, and the two parts' symbols: zc 10 a slot
 * (code 16 s + 15 of 256, sent on Q), zd 40 a slot (64 chips each; the data's code is 16 chips of the signature's again and again). Reads the ring up to byte at + 2560 (s + 1) step + 2.
 * Both codes are the signature's 16 chips again and again, the control code with a sign for each 16. The chip's bytes are added
 * packed (I x 65536 + Q) with the sign of c1 and the 16 chips; a0 are those with w = 0, a1 with w = 1: the code's conjugate is c1 (1 - j) or
 * c1 (1 + j), taken once for each 16 chips. */
static inline __attribute__((always_inline)) void slot(const struct ear_code *c, const struct ear_rec *r, double at, double step, int sig, int s, struct ear_sym *m, struct ear_desk *desk, const unsigned thin)
{
	const int32_t stepq = (int32_t)(step * 65536.0), over = stepq - 65536;
	const int32_t *const pk256 = desk->pk;

	if (!s) {
		m->inner = 0;
		for (unsigned i = 0; i < 16; i++) m->inner |= wcdma_ovsf(4, (unsigned)sig, i) << i, m->outer[i] = (int8_t)(1 - 2 * (int)wcdma_ovsf(8, 16U * (unsigned)sig + 15, 16 * i));
	}
	const double p = at + (double)s * 2560.0 * step;        /* the slot's first chip begins here */
	const uint32_t k = (uint32_t)ceil(p - 0.5);             /* the first byte whose middle is in it */
	uint32_t n = WCDMA_PRE + (uint32_t)(s % 15) * 2560U, q = k % r->total;
	int32_t d = -(int32_t)(((double)k + 0.5 - p) * 65536.0);        /* from the next byte's middle to this chip's begin, in bytes x 65536 */
	const uint8_t *b = q < r->len[0] ? r->seg[0] + q : r->seg[1] + (q - r->len[0]);

	if (q < r->len[0] ? q + sizeof(desk->tmp) > r->len[0] : q + sizeof(desk->tmp) > r->total) {  /* the slot's bytes lie over an end of the ring's memory: in one piece */
		struct it i;

		it_at(&i, r, k);
		for (unsigned j = 0; j < sizeof(desk->tmp); j++) desk->tmp[j] = (uint8_t)it_next(&i);
		b = desk->tmp;
	}
	if (thin) for (unsigned v = 0; v < 256; v++) desk->pk[v] = pk(v);
	else {          /* A steady part in the slot (the ear's own offset, a carrier's leak near ours) is noise to every symbol: the mean of
	                 * every 8th byte comes out of the bytes' values. (Not for a strong message: that has the level to spare.) */
		int32_t mi = 0, mq = 0, *to = desk->pk;

		for (unsigned j = 0; j < 3552; j += 8) mi += ear_value[b[j] >> 4], mq += ear_value[b[j] & 15];
		mi = (mi + (mi < 0 ? -222 : 222)) / 444, mq = (mq + (mq < 0 ? -222 : 222)) / 444;
		for (unsigned i = 0; i < 16; i++) for (unsigned o = 0; o < 16; o++) *to++ = (ear_value[i] - mi) * 65536 + ear_value[o] - mq;
	}
	for (int sym = 0; sym < 10; sym++) {
		int32_t ci = 0, cq = 0, di = 0, dq = 0;

		for (unsigned blk = 0; blk < 16; blk++, n += 16) {
			if (blk & thin) {       /* 16 chips left out: the bytes whose middle lies before their end */
				d += 16 * stepq;
				const int32_t bytes = (d + 65535) >> 16;

				b += bytes, d -= bytes * 65536;
			} else {
				/* The chips' sums with the sign of c1 and the 16 chips, and with that of w too: a0 + a1 and a0 - a1. (v ^ -1 is -v - 1: half a
				 * step beside -v; 16 chips make 8, the rest is a steady part of half a step, nothing beside the noise's 18.) */
				uint32_t neg = (c->p.c1[n >> 5] >> (n & 16U) ^ m->inner) & 0xffffU, both = neg ^ c->p.w[n >> 5] >> (n & 16U);
				int32_t a = 8, w = 8;

				for (unsigned ch = 0; ch < 16; ch++, neg >>= 1, both >>= 1) {
					int32_t v = pk256[*b++];

					d += over;
					if (__builtin_expect(d > 0, 0)) v += pk256[*b++], d -= 65536;        /* the bytes whose middle lies in this chip: one or two */
					a += v ^ -(int32_t)(neg & 1U), w += v ^ -(int32_t)(both & 1U);
				}
				const int32_t aq = (int16_t)a, ai = (a - aq) >> 16, wq = (int16_t)w, wi = (w - wq) >> 16;
				const int32_t ri = ai + wq, rq = aq - wi;       /* (1 - j) a0 + (1 + j) a1 */

				di += ri, dq += rq, ci += m->outer[blk] * ri, cq += m->outer[blk] * rq;
			}
			if ((blk & 3U) == 3U) {
				int16_t *const z = m->zd[PER * s + 4 * sym + (int)(blk >> 2)];

				z[0] = (int16_t)((di + 2) >> 2), z[1] = (int16_t)((dq + 2) >> 2), di = dq = 0;
			}
		}
		m->zc[10 * s + sym][0] = (float)cq, m->zc[10 * s + sym][1] = (float)-ci;       /* / j */
	}
}
WCDMA_HOT void ear_rach_slot(const struct ear_code *c, const struct ear_rec *r, double at, double step, int sig, int s, struct ear_sym *m, struct ear_desk *d) { slot(c, r, at, step, sig, s, m, d, 0); }
/* A quarter of the chips (32 of each 128: two of the control code's signs, which keep the data out of it): for a message 20 dB over the
 * noise, at a third of the time; 6 dB are given away. Blocks of 168 bits only (a data bit of the 360-bit block is 64 chips). Not in the
 * chip's fast code memory: the one-board cell has no kilobyte of it left. */
void ear_rach_thin(const struct ear_code *c, const struct ear_rec *r, double at, double step, int sig, int s, struct ear_sym *m, struct ear_desk *d) { slot(c, r, at, step, sig, s, m, d, 6); }

static void turn(float z[2], float co, float si)        /* by -angle */
{
	const float a = z[0] * co + z[1] * si;

	z[1] = z[1] * co - z[0] * si, z[0] = a;
}

void ear_rach_soft(struct ear_sym *m, struct ear_msg *out)
{
	float a1[2] = {0, 0}, a10[2] = {0, 0}, h[SLOTS][2], sum[2], pw = 0, noise = 0;
	uint8_t inv30[30];

	for (int i = 0; i < 30; i++) inv30[wcdma_col30[i]] = (uint8_t)i;

	/* The pilot bits off. What the carrier turns from pilot symbol to pilot symbol (256 chips), then from slot to slot. */
	for (int s = 0; s < SLOTS; s++)
		for (int k = 0; k < 8; k++)
			if (wcdma_rach_pilot[s % 15] >> k & 1) m->zc[10 * s + k][0] = -m->zc[10 * s + k][0], m->zc[10 * s + k][1] = -m->zc[10 * s + k][1];
	for (int s = 0; s < SLOTS; s++)
		for (int k = 0; k < 7; k++) {
			const float *x = m->zc[10 * s + k], *y = m->zc[10 * s + k + 1];

			a1[0] += y[0] * x[0] + y[1] * x[1], a1[1] += y[1] * x[0] - y[0] * x[1];
		}
	const float d1 = atan2f(a1[1], a1[0]);

	const float c1 = cosf(d1), s1 = -sinf(d1);

	for (int s = 0; s < SLOTS; s++) {       /* a slot's 8 pilots, each turned back by the first figure: else they add to nothing at 15 kHz / 8 */
		float ph[2] = {1, 0};

		h[s][0] = h[s][1] = 0;
		for (int k = 0; k < 8; k++) {
			h[s][0] += m->zc[10 * s + k][0] * ph[0] + m->zc[10 * s + k][1] * ph[1], h[s][1] += m->zc[10 * s + k][1] * ph[0] - m->zc[10 * s + k][0] * ph[1];
			turn(ph, c1, s1);
		}
		if (s) a10[0] += h[s][0] * h[s - 1][0] + h[s][1] * h[s - 1][1], a10[1] += h[s][1] * h[s - 1][0] - h[s][0] * h[s - 1][1];
	}
	turn(a10, cosf(10.0f * d1), sinf(10.0f * d1));
	const float per = (d1 + atan2f(a10[1], a10[0]) / 10.0f) / 256.0f;       /* radians a chip */

	out->hz = per * 3.84e6f / 6.2831853f;
	/* The carrier off, at each symbol's middle: data symbols at 32, 96, .. chips, control symbols at 128, 384, .. */
	float ph[2] = {1, 0};
	const float co = cosf(32.0f * per), si = -sinf(32.0f * per);

	for (int n = 1; n < 8 * 10 * SLOTS; n++) {
		turn(ph, co, si);                       /* ph = (cos, sin) of the carrier's angle after 32 n chips */
		if (n & 1) {
			int16_t *const z = m->zd[n >> 1];
			float a[2] = {z[0], z[1]};

			turn(a, ph[0], ph[1]);
			z[0] = (int16_t)lrintf(a[0]), z[1] = (int16_t)lrintf(a[1]);
		} else if ((n & 7) == 4) turn(m->zc[n >> 3], ph[0], ph[1]);
	}
	for (int s = 0; s < SLOTS; s++) {
		h[s][0] = h[s][1] = 0;
		for (int k = 0; k < 8; k++) h[s][0] += m->zc[10 * s + k][0] / 8.0f, h[s][1] += m->zc[10 * s + k][1] / 8.0f;
		for (int k = 0; k < 8; k++) {
			const float di = m->zc[10 * s + k][0] - h[s][0], dq = m->zc[10 * s + k][1] - h[s][1];

			noise += di * di + dq * dq;
		}
		pw += h[s][0] * h[s][0] + h[s][1] * h[s][1];
	}
	out->snr_db = 10.0f * log10f(pw * 7.0f / (noise + 1e-9f) + 1e-9f);
	/* The channel: a slot's with its neighbours'. The TFCI's 2 bits a slot along it: the word of format 1 (25.212 4.3.3: b0 first, 30 of
	 * its 32 bits in each frame) or all zeros. */
	float one = 0, mean = 0;
	for (int s = SLOTS - 1; s >= 0; s--) {  /* h[s + 1] is the sum already, h[s - 1] not yet */
		const float *prev = s ? h[s - 1] : (const float[2]){0, 0};

		sum[0] = h[s][0] + prev[0], sum[1] = h[s][1] + prev[1];
		if (s < SLOTS - 1) sum[0] += a1[0], sum[1] += a1[1];
		a1[0] = h[s][0], a1[1] = h[s][1], h[s][0] = sum[0], h[s][1] = sum[1];
		for (int k = 8; k < 10; k++) {
			const float v = m->zc[10 * s + k][0] * sum[0] + m->zc[10 * s + k][1] * sum[1];

			one += 0x2aaad555U >> (2 * (s % 15) + k - 8) & 1U ? -v : v;
			mean += v;
		}
	}
	const int big = one > mean, sf = big ? 1 : 2, coded = big ? 384 : 192, rows = PER / sf / 2;     /* data symbols a bit; coded bits and the 2nd interleaver's rows a frame */

	out->size = big ? 360 : 168;
	/* Soft bits; the repeats added (25.212 4.2.7.5: e_ini 1, e_plus 2 x coded, e_minus 2 x (sent - coded)); both interleavers back.
	 * Twice: for the mean size, then to the decoder's scale. */
	mean = 0;
	for (int pass = 0; pass < 2; pass++)
		for (int f = 0; f < 2; f++)
			for (int i = 0, u = 0, e = 1; i < coded; i++) {
				float v = 0;

				e -= 2 * (30 * rows - coded);
				for (int more = 1; more; more = e <= 0, e += more ? 2 * coded : 0, u++) {
					/* the u-th bit of the frame before the 2nd interleaver: sent j-th, in column j / rows (col30), row j % rows */
					const int j = rows * inv30[u % 30] + u / 30, s = 15 * f + j * sf / PER;
					const int16_t *z = m->zd[PER * 15 * f + j * sf];

					v += z[0] * h[s][0] + z[1] * h[s][1];
					if (!big) v += z[2] * h[s][0] + z[3] * h[s][1];
				}
				if (!pass) mean += fabsf(v) / (float)(2 * coded);
				else {
					v *= 24.0f / (mean + 1e-9f);
					out->coded[2 * i + f] = (int8_t)(v > 127.0f ? 127 : v < -127.0f ? -127 : (int)v);   /* 1st interleaver, 2 columns: frame f has the bits f, f + 2, .. */
				}
			}
}

int ear_rach_end(struct ear_msg *m, uint8_t trace[EAR_TRACE])
{
	uint8_t *const bits = trace + 32 * EAR_STEPS;
	int any = 0;

	wcdma_viterbi(m->coded, (unsigned)m->size + 24, 2, 16, bits, trace);
	memset(m->block, 0, sizeof(m->block));
	for (int i = 0; i < m->size; i++) m->block[i >> 3] |= (uint8_t)(bits[i] << (7 - (i & 7))), any |= bits[i];
	return any && wcdma_crc_good(bits, (unsigned)m->size, 16);     /* silence decodes to a block of zeros, whose CRC is zeros too */
}
