/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See ear_dch.h. The slot format is 0 (25.211 Table 2: 6 pilot bits, 2 TFCI bits, 2 power commands), the control part on Q with the code
 * of 256 ones, the data part on I with code SF/4 of length SF, which is ++-- again and again for every SF. */
#include "ear_dch.h"

#include <math.h>
#include <string.h>

/* 25.211 Table 3, 6 pilot bits: bit k of the byte = the k-th sent; a 1 is sent as -1. */
static const uint8_t pilot[15] = {0x1f, 0x19, 0x2d, 0x09, 0x2b, 0x1f, 0x0f, 0x0b, 0x1d, 0x3f, 0x2d, 0x3b, 0x0b, 0x39, 0x39};

void ear_dch_init(struct ear_dch *d, const struct dch_cfg *up)
{
	memset(d, 0, sizeof(*d)), d->rx.c = up;
}

void ear_dch_values(union ear_dch_work *w)
{
	for (unsigned b = 0; b < 256; b++) w->pk[b] = (int32_t)ear_value[b >> 4] * 65536 + ear_value[b & 15];
}

/* 16 bits to every other bit of a word */
static inline uint32_t apart(uint32_t v)
{
	v = (v | v << 8) & 0x00ff00ffU, v = (v | v << 4) & 0x0f0f0f0fU, v = (v | v << 2) & 0x33333333U;
	return (v | v << 1) & 0x55555555U;
}

/* `chunks` pieces of 64 chips from chip n (a multiple of 64) of a frame, whose first chip begins at byte p: the scrambling code off, and
 * for each piece the sum with the control code (z[0], z[1]: I, Q) and with the data code, for each EAR_DCH_PIECE chips (z[2], z[3]; z[4], z[5]; ..). A chip's bytes are
 * added packed to one of eight sums: by the sign of c1 (1), by w (2: the code's conjugate is c1 (1 - j) or c1 (1 + j)) and by the data code's sign (4). */
static DCH_HOT void despread(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d, double p, uint32_t n, int chunks, int32_t z[][2 + 128 / EAR_DCH_PIECE])
{
	const int32_t stepq = (int32_t)(d->step * 65536.0) - 65536, need = (int32_t)(64.0 * chunks * d->step) + 4;
	const int32_t *const pk256 = d->w->pk;
	const uint32_t k = (uint32_t)ceil(p - 0.5);             /* the first byte whose middle is in the first chip */
	int32_t left = stepq - (int32_t)(((double)k + 0.5 - p) * 65536.0);      /* from the next byte's middle to the chip's end */
	uint32_t q = k % r->total;
	uint8_t *const tmp = d->w->tmp;
	const uint8_t *b = q < r->len[0] ? r->seg[0] + q : r->seg[1] + (q - r->len[0]);

	if (q < r->len[0] ? q + (uint32_t)need > r->len[0] : q + (uint32_t)need > r->total) {       /* the bytes lie over an end of the ring's memory: in one piece */
		for (int32_t j = 0; j < need; j++, q = q + 1 == r->total ? 0 : q + 1) tmp[j] = q < r->len[0] ? r->seg[0][q] : r->seg[1][q - r->len[0]];
		b = tmp;
	}
#define CHIP(i, data) do { \
		int32_t v = pk256[*b++]; \
		if (__builtin_expect(left > 0, 0)) v += pk256[*b++], left -= 65536;  /* the bytes whose middle lies in this chip: one or two */ \
		sum[(signs >> 2 * (i) & 3U) + (data)] += v, left += stepq; \
	} while (0)
	for (int ch = 0; ch < chunks; ch++) {
		z[ch][0] = z[ch][1] = 0;
		for (unsigned half = 0; half < 64 / EAR_DCH_PIECE; half++) {
			int32_t sum[8] = {0};

			for (unsigned blk = 0; blk < EAR_DCH_PIECE; blk += 16, n += 16) {
				uint32_t signs = apart(c->p.c1[n >> 5] >> (n & 31U) & 0xffffU) | apart(c->p.w[n >> 5] >> (n & 31U) & 0xffffU) << 1;

				for (unsigned i = 0; i < 4; i++, signs >>= 8) { CHIP(0, 0); CHIP(1, 0); CHIP(2, 4); CHIP(3, 4); }
			}
			const int32_t p0 = sum[0] - sum[1], p1 = sum[2] - sum[3], m0 = sum[4] - sum[5], m1 = sum[6] - sum[7];

			for (unsigned part = 0; part < 2; part++) {
				const int32_t a0 = part ? p0 - m0 : p0 + m0, a1 = part ? p1 - m1 : p1 + m1;
				const int32_t q0 = (int16_t)a0, i0 = (a0 - q0) >> 16, q1 = (int16_t)a1, i1 = (a1 - q1) >> 16;
				const int32_t ri = i0 + q0 + i1 - q1, rq = q0 - i0 + q1 + i1;   /* (1 - j) a0 + (1 + j) a1 */

				if (part) z[ch][2 + 2 * half] = ri, z[ch][3 + 2 * half] = rq;
				else z[ch][0] += ri, z[ch][1] += rq;
			}
		}
	}
#undef CHIP
}

static inline void turn(float z[2], float co, float si)  /* by -angle */
{
	const float a = z[0] * co + z[1] * si;

	z[1] = z[1] * co - z[0] * si, z[0] = a;
}

/* The control symbols k0 .. k1 - 1 of a slot out of its pieces: the four pieces of each, / j (the control part is sent on Q), the carrier
 * off (per: radians a chip; the slot's first chip is the angle 0). */
static void control(int32_t z[][2 + 128 / EAR_DCH_PIECE], int k0, int k1, float per, float c[][2])
{
	float ph[2] = {cosf((128.0f + 256.0f * (float)k0) * per), sinf((128.0f + 256.0f * (float)k0) * per)};
	const float co = cosf(256.0f * per), si = -sinf(256.0f * per);

	for (int k = k0; k < k1; k++) {
		const int32_t (*const x)[2 + 128 / EAR_DCH_PIECE] = z + 4 * (k - k0);

		c[k][0] = (float)(x[0][1] + x[1][1] + x[2][1] + x[3][1]), c[k][1] = (float)-(x[0][0] + x[1][0] + x[2][0] + x[3][0]);
		turn(c[k], ph[0], ph[1]), turn(ph, co, si);
	}
}

/* The six pilot symbols: their bits off; the channel h (their sum); returns the pilot's share of their power. */
static float pilots(float c[][2], int slot, float h[2], float *total)
{
	float tot = 0;

	h[0] = h[1] = 0;
	for (int k = 0; k < 6; k++) {
		if (pilot[slot] >> k & 1) c[k][0] = -c[k][0], c[k][1] = -c[k][1];
		h[0] += c[k][0], h[1] += c[k][1], tot += c[k][0] * c[k][0] + c[k][1] * c[k][1];
	}
	if (total) *total = tot;
	return (h[0] * h[0] + h[1] * h[1]) / (6.0f * tot + 1e-9f);
}

float ear_dch_find(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d, double at, int slot)
{
	int32_t z[24][2 + 128 / EAR_DCH_PIECE];
	float y[6][2], a[2] = {0, 0}, h[2];

	despread(c, r, d, at, (uint32_t)slot * 2560U, 24, z);
	control(z, 0, 6, 0, y);
	pilots(y, slot, h, NULL);
	for (int k = 0; k < 5; k++) a[0] += y[k + 1][0] * y[k][0] + y[k + 1][1] * y[k][1], a[1] += y[k + 1][1] * y[k][0] - y[k + 1][0] * y[k][1];
	d->per = atan2f(a[1], a[0]) / 256.0f;
	control(z, 0, 6, d->per, y);
	return pilots(y, slot, h, NULL);
}

static int clip(float v, int most) { return v > (float)most ? most : v < (float)-most ? -most : (int)v; }

void ear_dch_soft(struct ear_dch *d)
{
	const struct dch_cfg *const c = d->rx.c;
	const unsigned j = dch_tfci(c, d->tfci), data = dch_ul_bits(c, j);
	unsigned cfn = (d->slot + 3839U) / 15U % 256U;   /* (d->slot is the next one already) */

	/* A channel's format changes only where its interval begins: until a signalling block has been read with a good CRC, the frame count is set by that. */
	for (unsigned i = 0; i < DCH_TRCHS && !d->sure; i++) {
		const unsigned f = c->t[i].frames;

		if (c->tfc[j][i] != c->tfc[d->last][i] && cfn % f) d->slot = (d->slot + 3840U - 15U * (cfn % f)) % 3840U, cfn -= cfn % f;
	}
	d->last = j, d->frames++;
	if (data) {
		const unsigned g = DCH_FRAME / data;    /* pieces a bit */
		float scale = 0;

		for (int pass = 0; pass < 2; pass++) {
			int32_t sum = 0;

			for (unsigned k = 0; k < data; k++) {
				const unsigned at = k * g - EAR_DCH_FROM;       /* (before the first slot: far beyond the end) */
				int v = 0;

				for (unsigned x = 0; x < g && at < EAR_DCH_HEARD; x++) v += d->data[at + x];
				if (!pass) sum += v < 0 ? -v : v;
				/* in 16 steps, cut off at 1.3 times the mean: that reads more blocks at the border than the full range (the values have long tails) */
				else if (UMTS_TURNS && !v) d->w->soft[k] = 0;		/* not heard */
				else v = clip((float)v * scale, 127) >> 2, d->w->soft[k] = (int8_t)(4 * (v > 7 ? 7 : v < -8 ? -8 : v) + 2);
			}
			scale = 24.0f * (float)data * (EAR_DCH_LAST - EAR_DCH_FIRST + 1) / 15.0f / ((float)sum + 1e-9f);
		}
	}
	d->rx.work = d->w->tmp, d->cfn = cfn;
	dch_ul_frame(&d->rx, cfn, j, d->w->soft);
}

void ear_dch_end(struct ear_dch *d)
{
	const struct dch_cfg *const c = d->rx.c;
	const unsigned cfn = d->cfn;

	d->rx.work = d->w->decode;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		d->came[i] = (int8_t)((cfn + 1U) % c->t[i].frames ? -1 : dch_ul_block(&d->rx, i, d->block[i]));
		if (d->came[i] < 0 || !c->t[i].crc) continue;
		d->blocks += d->came[i], d->lost += !d->came[i];
		d->sure |= d->came[i] && i == DCH_SIGNALLING;     /* (class A's interval proves the count to 2 frames only) */
	}
}

static void fresh(struct ear_dch *d)
{
	d->sig = d->noise = 0, d->seen = d->slots = 0;
	if (UMTS_TURNS) memset(d->data, 0, sizeof(d->data)), memset(d->tfci, 0, sizeof(d->tfci));
}

void ear_dch_skip(struct ear_dch *d)
{
	if (d->slot % 15U == EAR_DCH_FIRST) fresh(d);
	d->at += 2560.0 * d->step, d->slot++, d->slots++, d->h[0] = d->h[1] = 0;
}

DCH_HOT bool ear_dch_slot(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d)
{
	const int s = (int)(d->slot % 15U);
	const float per = d->per;
	int32_t z[40][2 + 128 / EAR_DCH_PIECE];
	float y[10][2], h[2], tot;

	despread(c, r, d, d->at, (uint32_t)s * 2560U, 40, z);
	control(z, 0, 10, per, y);
	d->q = pilots(y, s, h, &tot);
	const float hh = h[0] * h[0] + h[1] * h[1] + 1e-9f;
	const int there = d->q > 0.5f;

	if (s == EAR_DCH_FIRST) fresh(d);
	d->seen += there, d->slots++;
	d->sig += hh / 36.0f, d->noise += (tot - hh / 6.0f) / 5.0f;
	if (there) {
		/* the carrier: what the channel has turned since the slot before, less what per says */
		float e[2] = {h[0] * d->h[0] + h[1] * d->h[1], h[1] * d->h[0] - h[0] * d->h[1]};

		turn(e, cosf(2560.0f * per), sinf(2560.0f * per));
		if (d->h[0] != 0 || d->h[1] != 0) d->per += 0.1f * atan2f(e[1], e[0]) / 2560.0f;
		d->h[0] = h[0], d->h[1] = h[1];
	} else d->h[0] = d->h[1] = 0;
	/* The TFCI along the channel; a symbol is +-hh / 6. (The phone's power commands behind it are not followed.) */
	for (int k = 6; k < 8; k++) d->tfci[2 * s + k - 6] = (int8_t)clip((y[k][0] * h[0] + y[k][1] * h[1]) * 192.0f / hh, 127);
	/* the data: each piece's carrier off at its middle, then along the channel; a piece of 32 chips is +-hh / 48 times the gain factors' ratio: in data +-40 */
	float ph[2] = {cosf(32.0f * per), sinf(32.0f * per)};
	const float co = cosf(64.0f * per), si = -sinf(64.0f * per), scale = 32768.0f / EAR_DCH_PIECE / hh;

	for (int k = 0; k < 40; k++) {
		const float g[2] = {(h[0] * ph[0] - h[1] * ph[1]) * scale, (h[1] * ph[0] + h[0] * ph[1]) * scale};   /* the channel, turned as the carrier is */

		turn(ph, co, si);
		for (int half = 0; half < 64 / EAR_DCH_PIECE; half++) d->data[2560 / EAR_DCH_PIECE * (s - EAR_DCH_FIRST) + 64 / EAR_DCH_PIECE * k + half] = (int8_t)clip((float)z[k][2 + 2 * half] * g[0] + (float)z[k][3 + 2 * half] * g[1], 127);
	}
	/* the time, once a frame: the first two pilot symbols half a chip early and half a chip late */
	if (s == EAR_DCH_FIRST + (UMTS_TURNS ? 2 : 7) && there) {
		float pw[2] = {0, 0};

		for (int side = 0; side < 2; side++) {
			despread(c, r, d, d->at + (side ? 0.5 : -0.5) * d->step, (uint32_t)s * 2560U, 8, z);
			for (int k = 0; k < 2; k++) {
				const int32_t (*const x)[2 + 128 / EAR_DCH_PIECE] = z + 4 * k;
				const float a = (float)(x[0][1] + x[1][1] + x[2][1] + x[3][1]), b = (float)(x[0][0] + x[1][0] + x[2][0] + x[3][0]);

				pw[side] += a * a + b * b;
			}
		}
		d->at += (double)(0.3f * (pw[1] - pw[0]) / (pw[0] + pw[1] + 1e-9f)) * d->step;
	}
	d->at += 2560.0 * d->step, d->slot = (d->slot + 1U) % 3840U;
	if (s != EAR_DCH_LAST) return false;
	d->bad = 2 * d->seen < d->slots ? d->bad + 1 : 0;
	d->snr_db = 10.0f * log10f(d->sig / (d->noise + 1e-9f) + 1e-9f);
	return true;
}

void ear_dch_say(const struct ear_dch *d, void (*say)(char kind, const uint8_t *data, unsigned size))
{
	if (d->came[DCH_SIGNALLING] > 0) say('u', d->block[DCH_SIGNALLING], (148 + 7) / 8);
	if (d->came[0] < 0) return;
	if (d->rx.c != &dch_up[DCH_CALL]) {
		if (d->came[DCH_DATA] > 0) say('d', d->block[DCH_DATA], DCH_UP);
		return;
	}
	const bool speech = d->rx.tf[0] == 2;   /* else a silence descriptor, class A alone */
	uint8_t frame[32] = {(uint8_t)((speech ? 7 : 8) << 3 | (d->came[0] ? 4 : 0))};
	unsigned at = 8;
	for (int i = 0; i < (speech ? 3 : 1); i++)
		for (int b = 0; b < d->rx.c->t[i].bits[d->rx.tf[i]]; b++, at++) frame[at >> 3] |= (uint8_t)((d->block[i][b >> 3] >> (7 - (b & 7)) & 1) << (7 - (at & 7)));
	say('h', frame, speech ? 32 : 6);
}
