/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See dch.h. Written from 3GPP TS 25.212 (4.2.4 to 4.2.7, 4.2.9 to 4.2.11, 4.3.3), 25.211 (Tables 11, 12) and 25.331 13.7.3. */
#include "dch.h"
#include "wcdma.h"

#include <string.h>

#define SIGNALLING {.frames = 4, .crc = 16, .rate = 3, .tfs = 2, .rm = 160, .bits = {-1, 148}}
/* 39 bits: a silence frame, class A alone. Down there is no TFCI, and "no speech" is a block of no bits with its CRC: by that the phone knows the format. */
#define SPEECH(none) \
	.t = {{.frames = 2, .crc = 12, .rate = 3, .tfs = 3, .rm = 200, .bits = {none, 39, 81}}, {.frames = 2, .crc = 0, .rate = 3, .tfs = 2, .rm = 190, .bits = {-1, 103}}, \
	      {.frames = 2, .crc = 0, .rate = 2, .tfs = 2, .rm = 235, .bits = {-1, 60}}, SIGNALLING}, \
	.tfcs = 6, .tfc = {{0, 0, 0, 0}, {1, 0, 0, 0}, {2, 1, 1, 0}, {0, 0, 0, 1}, {1, 0, 0, 1}, {2, 1, 1, 1}}
#define NONE {.frames = 1, .rm = 256, .bits = {-1}}
#define PACKETS(what, n) {{.frames = 1, .crc = 16, .tfs = n + 1, .rm = 160, .bits = {-1, 8 * what}, .rate = n > 1 ? 3 : 2, .turbo = n > 1}, NONE, NONE, SIGNALLING}
const struct dch_cfg dch_up[DCH_CONFIGS] = {
	{SPEECH(-1), .sf = 64, .control = 11},
	{.t = PACKETS(DCH_UP, 1), .tfcs = 4, .tfc = {{0}, {1}, {0, 0, 0, 1}, {1, 0, 0, 1}}, .sf = 32, .control = 8},
}, dch_down[DCH_CONFIGS] = {
	{SPEECH(0), .sf = 128, .code = 4, .first = 6, .data = 34, .tpc = 2, .pilot = 4},	/* slot format 8 */
	{.t = PACKETS(DCH_DOWN, DCH_BLOCKS), .tfcs = 10, .tfc = {{0}, {1}, {2}, {3}, {4}, {0, 0, 0, 1}, {1, 0, 0, 1}, {2, 0, 0, 1}, {3, 0, 0, 1}, {4, 0, 0, 1}},
	 .sf = 8, .code = 1, .first = 120, .data = 608, .tpc = 8, .tfci = 8, .pilot = 16},	/* 15 */
};

static const uint8_t p1[4][4] = {{0}, {0, 1}, {0, 2, 1, 3}};       /* 4.2.5.2 Table 4, by log2 of the frames: its own inverse */
static const uint8_t *column(const struct dch_trch *t) { return p1[t->frames / 2]; }

static unsigned coded(const struct dch_trch *t, unsigned tf)
{
	if (t->turbo) return tf ? 3 * tf * (unsigned)(t->bits[1] + t->crc) + 12 : 0;
	return t->bits[tf] < 0 ? 0 : t->rate * (unsigned)(t->bits[tf] + t->crc + 8);
}

/* ---- downlink ---------------------------------------------------------------------------------------------------------- */

enum { first_half = 0x8000 };      /* of a slot: the power command and the TFCI lie in it */

void dch_dl_plan(struct dch_dl *p, const struct dch_cfg *c)
{
	uint32_t sum = 0, part = 0, z0 = 0;
	p->c = c;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		p->top[i] = (uint16_t)(c->t[i].tfs ? coded(&c->t[i], c->t[i].tfs - 1U) : 0);     /* the last format is the largest */
		sum += (uint32_t)c->t[i].rm * p->top[i] * 8U / c->t[i].frames;       /* N i,* in eighths */
	}
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &c->t[i];
		part += (uint32_t)t->rm * p->top[i] * 8U / t->frames;
		const uint32_t z = (uint32_t)((uint64_t)part * (15U * c->data) / sum);
		p->h[i] = (uint16_t)(z - z0), p->dn[i] = (int16_t)((int)(t->frames * (z - z0)) - (int)p->top[i]), z0 = z;
	}
	/* 4.2.11: 30 columns, so each is half a slot's data (no empty places) */
	for (unsigned k = 0; k < 30; k++) p->at[wcdma_col30[k]] = (uint16_t)((k / 2) * (c->data + c->tpc + c->tfci + c->pilot) + (k & 1 ? c->data / 2U + c->tpc + c->tfci : first_half));
}

void dch_dl_tti(const struct dch_dl *p, unsigned i, unsigned tf, const uint8_t *block, uint8_t *out)
{
	uint8_t x[DCH_TTI];
	const struct dch_trch *const t = &p->c->t[i];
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

/* Bit k of a frame as sent, two a symbol, is a 1: on all its chips, n x 8, which hold a 0 on the channel's code. */
static inline void turn(uint8_t *out, unsigned n, unsigned k)
{
	for (unsigned g = (k >> 1) * n, end = g + n; g < end; g++) out[g >> 2] ^= (uint8_t)(1U << ((g & 3U) + 4U * (k & 1U)));
}

static void chips(const struct dch_cfg *c, uint8_t *out, unsigned k, unsigned bit)
{
	const unsigned n = c->sf / 8U;
	if (bit) turn(out, n, k);
	for (unsigned g = (k >> 1) * n, end = g + n; g < end; g++) out[DCH_WORDS + (g >> 5)] |= (uint8_t)(1U << (g >> 2 & 7U));
}

/* The data bits of a frame, one after the other, through the second interleaver to their places in the slots. */
struct pen {
	const uint16_t *at;
	uint8_t *out;
	unsigned n, first, gap, row, col;
	int e, minus, plus;                            /* of the rate matching */
};
static struct pen pen_from(const struct dch_dl *p, uint8_t *out, unsigned bit)
{
	return (struct pen){p->at, out, p->c->sf / 8U, p->c->first, p->c->tpc + p->c->tfci, bit / 30, bit % 30, 1, 2 * p->dn[DCH_DATA], 2 * p->top[DCH_DATA]};
}
static inline unsigned place(struct pen *w)
{
	const unsigned at = w->at[w->col], k = (at & (first_half - 1U)) + w->row + (at & first_half && w->row >= w->first ? w->gap : 0U);
	if (++w->col == 30) w->col = 0, w->row++;
	return k;
}

void dch_dl_frame(const struct dch_dl *p, const uint8_t *const part[DCH_TRCHS], unsigned tfci, unsigned tpc, uint8_t out[DCH_AIR])
{
	/* 25.211 Table 12: a slot's second, fourth, sixth and eighth pilot symbol; the others are 11 */
	static const uint8_t pilot[4][15] = {{3, 0, 1, 0, 2, 3, 3, 2, 1, 3, 1, 2, 2, 0, 0}, {2, 2, 1, 0, 1, 2, 0, 0, 2, 3, 1, 3, 0, 3, 3}, {3, 3, 2, 1, 3, 1, 2, 2, 0, 0, 3, 0, 1, 0, 2}, {2, 0, 0, 2, 3, 1, 3, 0, 3, 3, 2, 2, 1, 0, 1}};
	const struct dch_cfg *const c = p->c;
	const uint32_t word = wcdma_tfci_word(tfci);
	memset(out, c->sf == 128 ? 0xcc : 0, DCH_WORDS),		/* code 4 of 128: every other 16 chips are turned */
	memset(out + DCH_WORDS, 0, DCH_AIR - DCH_WORDS);
	for (unsigned i = 0, n = 0; i < DCH_TRCHS; n += p->h[i], i++) {
		struct pen w = pen_from(p, out, n);
		for (unsigned k = 0; part[i] && k < p->h[i]; k++) {
			const unsigned at = place(&w);
			if (part[i][k] < 2) chips(c, out, at, part[i][k]);
		}
	}
	for (unsigned sl = 0, k = 0; sl < 15; sl++) {
		k += c->first;
		for (unsigned b = 0; b < c->tpc; b++) chips(c, out, k++, tpc >> sl & 1U);
		for (unsigned b = 0; b < c->tfci; b++) chips(c, out, k++, word >> ((c->tfci * sl + b) & 31U) & 1U);     /* 4.3.5.1 */
		k += c->data - c->first;
		for (unsigned b = 0; b < c->pilot; b++) chips(c, out, k++, b & 2 ? pilot[b >> 2][sl] >> (~b & 1U) & 1U : 1U);
	}
}

static WCDMA_HOT __attribute__((noinline)) void put(struct pen *w, unsigned bit)
{
	for (w->e -= w->minus;; w->e += w->plus) {
		const unsigned k = place(w);
		if (bit) turn(w->out, w->n, k);
		if (w->e > 0) return;
	}
}

/* The constituent coder of the turbo code (4.2.3.2.1): the state's lowest bit is the newest. */
static inline unsigned turbo(unsigned *s, unsigned in)
{
	const unsigned back = in ^ *s >> 1 ^ *s >> 2, out = back ^ *s ^ *s >> 2;
	*s = (*s << 1 | (back & 1U)) & 7U;
	return out & 1U;
}

WCDMA_HOT void dch_dl_turbo(const struct dch_dl *p, uint8_t *blocks, unsigned n, uint8_t out[DCH_AIR])
{
	/* The internal interleaver (4.2.3.2.3) of K = n x 672 bits: 20 rows, the prime number and its primitive root of Table 2, the rows' order of Table 3 */
	static const uint8_t prime[DCH_BLOCKS][2] = {{37, 2}, {67, 2}, {101, 2}, {137, 3}}, order[20] = {19, 9, 14, 4, 0, 2, 5, 7, 12, 18, 10, 8, 13, 17, 3, 1, 16, 6, 15, 11};
	_Static_assert(DCH_DOWN == 82 && DCH_BLOCKS == 4, "the primes");
	const unsigned K = 8 * n * (DCH_DOWN + 2), P = prime[n - 1][0] - 1U, C = K <= 20 * P ? P : K <= 20 * P + 20 ? P + 1 : P + 2;
	uint8_t base[256], step[20], at[20] = {0};
	unsigned one = 0, two = 0, row = 0, col = 0;
	struct pen w = pen_from(p, out, 0);            /* repetition only: 4.2.7.2.1.3, as for the other code */
	memset(out + DCH_WORDS, 0xff, DCH_AIR - DCH_WORDS);     /* all words are sent: what is not there as a 0 */
	for (unsigned b = 0; b < n; b++) {
		uint8_t *const crc = blocks + b * (DCH_DOWN + 2) + DCH_DOWN;
		unsigned r = 0;
		for (const uint8_t *q = crc - DCH_DOWN; q < crc; q++) for (int k = 7; k >= 0; k--) r = (r << 1 ^ ((r >> 15 ^ *q >> k) & 1U ? 0x1021U : 0)) & 0xffffU;
		crc[0] = crc[1] = 0;
		for (unsigned k = 0; k < 16; k++) crc[k >> 3] |= (uint8_t)((r >> k & 1U) << (7U - (k & 7U)));     /* the last one first */
	}
	for (unsigned j = 0, v = 1; j < P; j++) base[j] = (uint8_t)(v - (C == P)), v = v * prime[n - 1][1] % (P + 1);
	for (unsigned i = 0, q = 1; i < 20; i++) {
		step[i] = (uint8_t)(q % P);
		do q = q < 7 ? 7 : q + 2; while (q % 3 == 0 || (q > 5 && q % 5 == 0) || (q > 7 && q % 7 == 0) || P % q == 0);     /* the next prime (under 121) that does not divide P */
	}
#define BIT(k) (blocks[(k) >> 3] >> (7U - ((k) & 7U)) & 1U)
	for (unsigned k = 0; k < K; k++) {
		unsigned from;
		do {
			from = order[row] * C + (col < P ? base[at[row]] : col == P ? 0 : col);
			at[row] = (uint8_t)(at[row] + step[row] >= P ? at[row] + step[row] - P : at[row] + step[row]);
			if (++row == 20) row = 0, col++;
		} while (from >= K);
		put(&w, BIT(k)), put(&w, turbo(&one, BIT(k))), put(&w, turbo(&two, BIT(from)));
	}
	for (unsigned k = 0; k < 6; k++) {                     /* 4.2.3.2.2 */
		unsigned *const s = k < 3 ? &one : &two;
		const unsigned x = (*s >> 1 ^ *s >> 2) & 1U;
		put(&w, x), put(&w, turbo(s, x));
	}
#undef BIT
}

/* ---- uplink ------------------------------------------------------------------------------------------------------------ */

/* Of combination j: each channel's bits a frame before rate matching (filled to a multiple of its frames, 4.2.4), and how many are repeated there. */
struct plan { uint16_t data, n[DCH_TRCHS]; int16_t dn[DCH_TRCHS]; };
static void ul_plan(const struct dch_cfg *c, unsigned j, struct plan *p)
{
	const unsigned most = 38400U / c->sf;
	uint32_t sum = 0, part = 0, z0 = 0, low = UINT32_MAX;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &c->t[i];
		p->n[i] = (uint16_t)((coded(t, c->tfc[j][i]) + t->frames - 1U) / t->frames);
		sum += (uint32_t)t->rm * p->n[i];
		if (t->rm < low) low = t->rm;
	}
	memset(p->dn, 0, sizeof(p->dn)), p->data = 0;
	if (!sum) return;                              /* nothing: no DPDCH */
	for (uint32_t n = 150; n <= most && !p->data; n *= 2) if (low * n >= sum) p->data = (uint16_t)n;   /* SET1's smallest */
	if (!p->data) p->data = (uint16_t)most;        /* SET2, its largest on one code: punctured, by less than the limit of 0.88 */
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		part += (uint32_t)c->t[i].rm * p->n[i];
		const uint32_t z = (uint32_t)((uint64_t)part * p->data / sum);
		p->dn[i] = (int16_t)((int)(z - z0) - (int)p->n[i]), z0 = z;
	}
}

unsigned dch_ul_bits(const struct dch_cfg *c, unsigned j)
{
	struct plan p;
	return ul_plan(c, j, &p), p.data;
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
	const struct dch_cfg *const c = r->c;
	struct plan p;
	int8_t u[DCH_FRAME];
	ul_plan(c, j, &p);
	const unsigned rows = p.data / 30U;
	for (unsigned c30 = 0; c30 < 30 && rows; c30++) for (unsigned k = 0; k < rows; k++) u[30U * k + wcdma_col30[c30]] = *soft++;     /* 4.2.11 back */
	const int8_t *at = u;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &c->t[i];
		const unsigned f = t->frames, n = cfn % f;
		if (!n) r->tf[i] = c->tfc[j][i], r->got[i] = 0, memset(r->soft + i * DCH_TTI, 0, p.n[i] * f);
		if (c->tfc[j][i] == r->tf[i] && p.n[i]) {          /* (a frame whose TFCI names another format than the interval's first: left out) */
			const int minus = 2 * (p.dn[i] < 0 ? -p.dn[i] : p.dn[i]), plus = 2 * p.n[i];
			int e = p.dn[i] ? e_ini(p.n[i], p.dn[i], (int)f, column(t)[n]) : 1;
			const int8_t *x = at;
			int8_t *to = r->soft + i * DCH_TTI + column(t)[n];
			for (unsigned m = 0; m < p.n[i]; m++, to += f) {
				int v = 0;
				e -= minus;
				if (p.dn[i] < 0) { if (e <= 0) e += plus; else v = *x++; }
				else for (v = *x++; e <= 0; e += plus) v += *x++;
				*to = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
			}
			r->got[i]++;
		}
		at += p.n[i] + p.dn[i];
	}
}

int dch_ul_block(struct dch_rx *r, unsigned i, uint8_t *block)
{
	const struct dch_trch *const t = &r->c->t[i];
	const int size = t->bits[r->tf[i]];
	unsigned any = !t->crc;
	if (size < 0 || r->got[i] != t->frames) return -1;
	wcdma_viterbi(r->soft + i * DCH_TTI, (unsigned)size + t->crc + 8U, t->rate, 8, r->bits, r->trace);
	memset(block, 0, ((unsigned)size + 7U) / 8U);
	for (unsigned k = 0; k < (unsigned)size + t->crc; k++) {
		if (k < (unsigned)size) block[k >> 3] |= (uint8_t)(r->bits[k] << (7U - (k & 7U)));
		any |= r->bits[k];
	}
	return any && (!t->crc || wcdma_crc_good(r->bits, (unsigned)size, t->crc));	/* silence decodes to zeros, whose CRC is zeros */
}

unsigned dch_tfci(const struct dch_cfg *c, const int8_t soft[30])
{
	int best = 0, top = -1000000;
	for (unsigned j = 0; j < c->tfcs; j++) {
		const uint32_t w = wcdma_tfci_word(j);
		int sum = 0;
		for (unsigned k = 0; k < 30; k++) sum += w >> k & 1U ? -soft[k] : soft[k];
		if (sum > top) top = sum, best = (int)j;
	}
	return (unsigned)best;
}
