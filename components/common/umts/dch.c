/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See dch.h. Written from 3GPP TS 25.212 (4.2.4 to 4.2.7, 4.2.9 to 4.2.11, 4.3.3), 25.211 (Tables 11, 12) and 25.331 13.7.3. */
#include "dch.h"
#include "wcdma.h"

#include <string.h>

/* 39 bits: a silence frame, class A alone. Down there is no TFCI, and "no speech" is a block of no bits with its CRC: by that the phone knows the format. */
#define SPEECH(none) { \
	.t = {{.frames = 2, .crc = 12, .rate = 3, .tfs = 3, .rm = 200, .bits = {none, 39, 81}}, {.frames = 2, .crc = 0, .rate = 3, .tfs = 2, .rm = 190, .bits = {-1, 103}}, \
	      {.frames = 2, .crc = 0, .rate = 2, .tfs = 2, .rm = 235, .bits = {-1, 60}}, {.frames = 4, .crc = 16, .rate = 3, .tfs = 2, .rm = 160, .bits = {-1, 148}}}, \
	.tfc = {{0, 0, 0, 0}, {1, 0, 0, 0}, {2, 1, 1, 0}, {0, 0, 0, 1}, {1, 0, 0, 1}, {2, 1, 1, 1}}, \
}
const struct dch_cfg dch_up = SPEECH(-1), dch_down = SPEECH(0);

static const uint8_t p1[4][4] = {{0}, {0, 1}, {0, 2, 1, 3}};       /* 4.2.5.2 Table 4, by log2 of the frames: its own inverse */
static const uint8_t *column(const struct dch_trch *t) { return p1[t->frames / 2]; }

static unsigned coded(const struct dch_trch *t, unsigned tf) { return t->bits[tf] < 0 ? 0 : t->rate * (unsigned)(t->bits[tf] + t->crc + 8); }

/* ---- downlink ---------------------------------------------------------------------------------------------------------- */

void dch_dl_plan(struct dch_dl *p)
{
	uint32_t sum = 0, part = 0, z0 = 0;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		p->top[i] = (uint16_t)coded(&dch_down.t[i], dch_down.t[i].tfs - 1U);     /* the last format is the largest */
		sum += (uint32_t)dch_down.t[i].rm * p->top[i] * 8U / dch_down.t[i].frames;       /* N i,* in eighths */
	}
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &dch_down.t[i];
		part += (uint32_t)t->rm * p->top[i] * 8U / t->frames;
		const uint32_t z = (uint32_t)((uint64_t)part * (15 * 34) / sum);
		p->h[i] = (uint16_t)(z - z0), p->dn[i] = (int16_t)((int)(t->frames * (z - z0)) - (int)p->top[i]), z0 = z;
	}
}

void dch_dl_tti(const struct dch_dl *p, unsigned i, unsigned tf, const uint8_t *block, uint8_t *out)
{
	uint8_t x[DCH_TTI];
	const struct dch_trch *const t = &dch_down.t[i];
	const unsigned n = t->bits[tf] < 0 ? 0 : wcdma_encode(block, (unsigned)t->bits[tf], t->crc, t->rate, x), f = t->frames, all = f * p->h[i];
	const int minus = 2 * (p->dn[i] < 0 ? -p->dn[i] : p->dn[i]), plus = 2 * p->top[i];
	unsigned k = 0;
	int e = 1;
/* 4.2.5: bit k of the interval is in column k mod f, and column p1(fr) is frame fr. Straight to its place: no copy on the stack. */
#define PUT(b) (k < all ? out[column(t)[k % f] * p->h[i] + k / f] = (b) : 0, k++)
	for (unsigned m = 0; m < n; m++) {             /* 4.2.7.5 with the parameters of 4.2.7.2.1.3 */
		e -= minus;
		if (p->dn[i] < 0) { if (e <= 0) e += plus; else PUT(x[m]); }
		else for (PUT(x[m]); e <= 0; e += plus) PUT(x[m]);
	}
	while (k < all) PUT(2);                        /* 4.2.9.1 */
#undef PUT
}

void dch_dl_frame(const struct dch_dl *p, const uint8_t *const part[DCH_TRCHS], unsigned tpc, uint8_t out[DCH_FRAME])
{
	enum { data = 15 * 34 };                       /* a multiple of 30: the second interleaver has no empty places */
	static const uint8_t pilot[15] = {3, 0, 1, 0, 2, 3, 3, 2, 1, 3, 1, 2, 2, 0, 0};   /* 25.211 Table 12: a slot's second pilot symbol; the first is 11 */
	uint8_t s[data + 4 * DCH_TRCHS], v[data], *o = out;
	unsigned n = 0, k = 0;
	for (unsigned i = 0; i < DCH_TRCHS; i++) memcpy(s + n, part[i], p->h[i]), n += p->h[i];
	memset(s + n, 2, sizeof(s) - n);               /* 4.2.9.2 */
	for (unsigned c = 0; c < 30; c++) for (unsigned r = 0; r < data / 30; r++) v[k++] = s[30U * r + wcdma_col30[c]];     /* 4.2.11 */
	for (unsigned sl = 0; sl < 15; sl++, o += 40) {
		memcpy(o, v + 34 * sl, 6), o[6] = o[7] = tpc >> sl & 1U, memcpy(o + 8, v + 34 * sl + 6, 28);
		o[36] = o[37] = 1, o[38] = pilot[sl] >> 1, o[39] = pilot[sl] & 1U;
	}
}

/* ---- uplink ------------------------------------------------------------------------------------------------------------ */

/* Of combination j: each channel's bits a frame before rate matching (filled to a multiple of its frames, 4.2.4), and how many are repeated there. */
struct plan { uint16_t data, n[DCH_TRCHS]; int16_t dn[DCH_TRCHS]; };
static void ul_plan(unsigned j, struct plan *p)
{
	uint32_t sum = 0, part = 0, z0 = 0, low = UINT32_MAX;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &dch_up.t[i];
		p->n[i] = (uint16_t)((coded(t, dch_up.tfc[j][i]) + t->frames - 1U) / t->frames);
		sum += (uint32_t)t->rm * p->n[i];
		if (t->rm < low) low = t->rm;
	}
	memset(p->dn, 0, sizeof(p->dn)), p->data = 0;
	if (!sum) return;                              /* nothing: no DPDCH */
	for (uint32_t n = 150; n <= DCH_FRAME && !p->data; n *= 2) if (low * n >= sum) p->data = (uint16_t)n;   /* SET1's smallest */
	if (!p->data) p->data = DCH_FRAME;             /* SET2, its largest on one code: punctured, by less than the limit of 0.88 */
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		part += (uint32_t)dch_up.t[i].rm * p->n[i];
		const uint32_t z = (uint32_t)((uint64_t)part * p->data / sum);
		p->dn[i] = (int16_t)((int)(z - z0) - (int)p->n[i]), z0 = z;
	}
}

unsigned dch_ul_bits(unsigned j)
{
	struct plan p;
	return ul_plan(j, &p), p.data;
}

/* 4.2.7.1.2.1: e_ini of frame n of an interval of f frames. q' = q8 / 8; S[|floor(x q')| mod f] = |floor(x q')| div f. */
static int e_ini(int n_ij, int dn, int f, unsigned column)
{
	const int r = ((dn % n_ij) + n_ij) % n_ij, q = r && 2 * r <= n_ij ? (n_ij + r - 1) / r : -(n_ij / (n_ij - r));   /* the ceiling, also of a negative quotient */
	int g = q < 0 ? -q : q, b = f, s[4] = {0};
	while (b) { const int rest = g % b; g = b, b = rest; }
	const int q8 = 8 * q + (q & 1 ? 0 : 8 * g / f);
	for (int x = 0; x < f; x++) {
		const int v = x * q8, a = v >= 0 ? v / 8 : (-v + 7) / 8;     /* |floor(v / 8)| */
		s[a % f] = a / f;
	}
	return (2 * s[column] * (dn < 0 ? -dn : dn) + 1) % (2 * n_ij);
}

WCDMA_HOT void dch_ul_frame(struct dch_rx *r, unsigned cfn, unsigned j, const int8_t *soft)
{
	struct plan p;
	int8_t u[DCH_FRAME];
	ul_plan(j, &p);
	const unsigned rows = p.data / 30U;
	for (unsigned k = 0; k < p.data; k++) u[k % rows * 30U + wcdma_col30[k / rows]] = soft[k];     /* 4.2.11 back */
	const int8_t *at = u;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &dch_up.t[i];
		const unsigned f = t->frames, n = cfn % f;
		if (!n) r->tf[i] = dch_up.tfc[j][i], r->got[i] = 0, memset(r->soft[i], 0, sizeof(r->soft[i]));
		if (dch_up.tfc[j][i] == r->tf[i] && p.n[i]) {          /* (a frame whose TFCI names another format than the interval's first: left out) */
			const int minus = 2 * (p.dn[i] < 0 ? -p.dn[i] : p.dn[i]), plus = 2 * p.n[i];
			int e = p.dn[i] ? e_ini(p.n[i], p.dn[i], (int)f, column(t)[n]) : 1;
			const int8_t *x = at;
			for (unsigned m = 0; m < p.n[i]; m++) {
				int v = 0;
				e -= minus;
				if (p.dn[i] < 0) { if (e <= 0) e += plus; else v = *x++; }
				else for (v = *x++; e <= 0; e += plus) v += *x++;
				r->soft[i][m * f + column(t)[n]] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
			}
			r->got[i]++;
		}
		at += p.n[i] + p.dn[i];
	}
}

int dch_ul_block(struct dch_rx *r, unsigned i, uint8_t *block)
{
	const struct dch_trch *const t = &dch_up.t[i];
	const int size = t->bits[r->tf[i]];
	unsigned any = !t->crc;
	if (size < 0 || r->got[i] != t->frames) return -1;
	wcdma_viterbi(r->soft[i], (unsigned)size + t->crc + 8U, t->rate, 8, r->bits, r->trace);
	memset(block, 0, ((unsigned)size + 7U) / 8U);
	for (unsigned k = 0; k < (unsigned)size + t->crc; k++) {
		if (k < (unsigned)size) block[k >> 3] |= (uint8_t)(r->bits[k] << (7U - (k & 7U)));
		any |= r->bits[k];
	}
	return any && (!t->crc || wcdma_crc_good(r->bits, (unsigned)size, t->crc));	/* silence decodes to zeros, whose CRC is zeros */
}

unsigned dch_tfci(const int8_t soft[30])
{
	int best = 0, top = -1000000;
	for (unsigned j = 0; j < DCH_TFCS; j++) {
		const uint32_t w = wcdma_tfci_word(j);
		int sum = 0;
		for (unsigned k = 0; k < 30; k++) sum += w >> k & 1U ? -soft[k] : soft[k];
		if (sum > top) top = sum, best = (int)j;
	}
	return (unsigned)best;
}
