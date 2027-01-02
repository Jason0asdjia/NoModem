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
/* On one board no block may lie over a silent frame: a phone reads noise there, and a format that is none. So down each has one frame, which is sent; up two, of which the
 * cell hears a third, and there the signalling counts twice as much, so that the spreading factor is 16 with both, and alone it has 600 bits a frame. */
#define SIGNALLING_IN(f, m) {.frames = f, .crc = 16, .rate = 3, .tfs = 2, .rm = m, .bits = {-1, 148}}
#define PACKETS(what, n) {{.frames = n > 1 || !UMTS_TURNS ? 1 : 2, .crc = 16, .tfs = n + 1, .rm = n > 1 ? 80 : UMTS_TURNS ? 64 : 160, .bits = {-1, 8 * what}, .rate = n > 1 || UMTS_TURNS ? 3 : 2, .turbo = n > 1}, NONE, NONE, SIGNALLING_IN(!UMTS_TURNS ? 4 : n > 1 ? 1 : 2, n > 1 || !UMTS_TURNS ? 160 : 128)}
const struct dch_cfg dch_up[DCH_CONFIGS] = {
	{SPEECH(-1), .sf = 64, .control = 11},
	{.t = PACKETS(DCH_UP, 1), .tfcs = 4, .tfc = {{0}, {1}, {0, 0, 0, 1}, {1, 0, 0, 1}}, .sf = UMTS_TURNS ? 16 : 32, .control = 8},
}, dch_down[DCH_CONFIGS] = {
	{SPEECH(0), .sf = 128, .code = 4, .first = 6, .data = 34, .tpc = 2, .pilot = 4},	/* slot format 8 */
	{.t = PACKETS(DCH_DOWN, DCH_BLOCKS), .tfcs = 2 * (DCH_BLOCKS + 1), .sf = 8, .code = 1, .first = 120, .data = 608, .tpc = 8, .tfci = 8, .pilot = 16},	/* 15 */
};

static const uint8_t p1[4][4] = {{0}, {0, 1}, {0, 2, 1, 3}};       /* 4.2.5.2 Table 4, by log2 of the frames: its own inverse */
static const uint8_t *column(const struct dch_trch *t) { return p1[t->frames / 2]; }

#define TURBOS(n) ((8U * (n) * (DCH_DOWN + 2) + 5113U) / 5114U)     /* 4.2.2.2: into so many code blocks go n blocks: at most 5114 bits each */
static unsigned coded(const struct dch_trch *t, unsigned tf)
{
	if (t->turbo) return 3 * tf * (unsigned)(t->bits[1] + t->crc) + 12 * TURBOS(tf);
	return t->bits[tf] < 0 ? 0 : t->rate * (unsigned)(t->bits[tf] + t->crc + 8);
}

/* ---- downlink ---------------------------------------------------------------------------------------------------------- */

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
	for (unsigned k = 0; k < 30; k++) p->at[wcdma_col30[k]] = (uint16_t)((k / 2) * (c->data + c->tpc + c->tfci + c->pilot) + (k & 1 ? c->data / 2U + c->tpc + c->tfci : 0));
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
	uint8_t *out;
	unsigned first, gap, row, col;
	uint16_t at[30];                               /* each column's next place */
};
static inline void next_row(struct pen *w)             /* the power command and the TFCI lie in the first half of a slot, which has every other column */
{
	if (w->col = 0, ++w->row == w->first) for (unsigned k = 0; k < 30; k += 2) w->at[wcdma_col30[k]] = (uint16_t)(w->at[wcdma_col30[k]] + w->gap);
}
static inline unsigned place(struct pen *w)
{
	const unsigned k = w->at[w->col]++;
	if (++w->col == 30) next_row(w);
	return k;
}
static struct pen pen_from(const struct dch_dl *p, uint8_t *out, unsigned bit)
{
	struct pen w = {.out = out, .first = p->c->first, .gap = p->c->tpc + p->c->tfci, .row = bit / 30U, .col = bit % 30U};
	for (unsigned k = 0; k < 30; k++) w.at[wcdma_col30[k]] = (uint16_t)(p->at[wcdma_col30[k]] + w.row + (wcdma_col30[k] < w.col) + (k % 2U == 0 && w.row >= w.first ? w.gap : 0));
	return w;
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

/* A stream of bits, the first one at the top of its byte; v's lowest n bits behind it. */
struct stream { uint8_t *at; uint32_t held; unsigned n; };
static inline void bits(struct stream *s, uint32_t v, unsigned n)
{
	s->held = s->held << n | v;
	for (s->n += n; s->n >= 8; s->n -= 8) *s->at++ = (uint8_t)(s->held >> (s->n - 8));
}

/* Rate matching (4.2.7.5). Bits are left out (4.2.7.2.1.4): of the systematic ones none, of each parity sequence some (one sieve each, 1 and 2).
 * v: n bits, x, z and z' in turn, beginning with an x. */
struct sieve { int e, minus, plus; };
static inline void matched(struct stream *s, struct sieve q[3], uint32_t v, unsigned n)
{
	uint32_t left = 0;
	unsigned many = 0;
	while (n) {
		left = left << 1 | (v >> --n & 1U), many++;
		for (unsigned which = 1; which < 3; which++) {
			n--;
			if ((q[which].e -= q[which].minus) <= 0) q[which].e += q[which].plus;
			else left = left << 1 | (v >> n & 1U), many++;
		}
	}
	bits(s, left, many);
}

/* The constituent coder of the turbo code (4.2.3.2.1): the state's lowest bit is the newest. */
static inline unsigned turbo(unsigned *s, unsigned in)
{
	const unsigned back = in ^ *s >> 1 ^ *s >> 2, out = back ^ *s ^ *s >> 2;
	*s = (*s << 1 | (back & 1U)) & 7U;
	return out & 1U;
}

DCH_HOT void dch_dl_turbo(const struct dch_dl *p, uint8_t *blocks, unsigned n, uint8_t out[DCH_AIR])
{
	/* The internal interleaver (4.2.3.2.3) of K bits, n x 672 or half of it, on one board n x 480: 20 rows, the prime number and its primitive root of Table 2,
	 * the rows' order of Table 3 (for a few K another one) */
#if UMTS_TURNS
	static const uint8_t prime[][2] = {{23, 5}, {47, 5}, {71, 7}, {97, 5}, {127, 3}, {149, 2}, {167, 5}, {191, 19}};
	_Static_assert(DCH_DOWN == 58, "the primes");
#else
	static const uint8_t prime[][2] = {{37, 2}, {67, 2}, {101, 2}, {137, 3}, {167, 5}, {211, 2}, {239, 7}, {137, 3}, {151, 6}};
	_Static_assert(DCH_DOWN == 82, "the primes");
#endif
	static const uint8_t orders[2][20] = {{19, 9, 14, 4, 0, 2, 5, 7, 12, 18, 10, 8, 13, 17, 3, 1, 16, 6, 15, 11}, {19, 9, 14, 4, 0, 2, 5, 7, 12, 18, 16, 13, 17, 15, 3, 1, 6, 11, 8, 10}};
	const unsigned K = 8 * n * (DCH_DOWN + 2) / TURBOS(n), P = prime[n - 1][0] - 1U, C = K <= 20 * P ? P : K <= 20 * P + 20 ? P + 1 : P + 2;
	const uint8_t *const order = orders[(K >= 2281 && K <= 2480) || (K >= 3161 && K <= 3210)];
	const bool full = K == 20 * (P + 2);           /* then the last row's first and last place change places */
	const int N = p->top[DCH_DATA] / 3, less = -p->dn[DCH_DATA];
	struct sieve s[3] = {{0}, {N, 2 * ((less + 1) / 2), 2 * N}, {N, less / 2, N}};
	uint8_t base[256], step[20], coder[8][16], line[15 * 608 / 8 + 40] = {0};
	struct stream to = {.at = line};
	_Static_assert(DCH_BLOCKS == (UMTS_TURNS ? 8 : 9), "punctured");
	memset(out + DCH_WORDS, 0xff, DCH_AIR - DCH_WORDS);     /* all words are sent: what is not there as a 0 */
	for (unsigned b = 0; b < n; b++) {
		uint8_t *const crc = blocks + b * (DCH_DOWN + 2) + DCH_DOWN;
		unsigned r = 0;
		for (const uint8_t *q = crc - DCH_DOWN; q < crc; q++) {             /* X^16 + X^12 + X^5 + 1, a byte at a time */
			unsigned x = r >> 8 ^ *q;
			x ^= x >> 4, r = (r << 8 ^ x << 12 ^ x << 5 ^ x) & 0xffffU;
		}
		crc[0] = crc[1] = 0;
		for (unsigned k = 0; k < 16; k++) crc[k >> 3] |= (uint8_t)((r >> k & 1U) << (7U - (k & 7U)));     /* the last one first */
	}
	for (unsigned j = 0, v = 1; j < P; j++) base[j] = (uint8_t)(v - (C == P)), v = v * prime[n - 1][1] % (P + 1);
	base[P] = (uint8_t)(P + 1);
	for (unsigned i = 0, q = 1; i < 20; i++) {
		step[i] = (uint8_t)(q % P);
		do q = q < 7 ? 7 : q + 2; while (q % 3 == 0 || (q > 5 && q % 5 == 0) || (q > 7 && q % 7 == 0) || P % q == 0);     /* the next prime (under 121) that does not divide P */
	}
	for (unsigned k = 0; k < 128; k++) {			/* four bits at a time: the parity bits, the state after them */
		unsigned state = k >> 4, z = 0;
		for (unsigned b = 4; b--;) z = z << 1 | turbo(&state, k >> b & 1U);
		coder[k >> 4][k & 15U] = (uint8_t)(z << 4 | state);
	}
	uint16_t line_at[20];
	for (unsigned k = 0; k < 20; k++) line_at[k] = (uint16_t)(order[k] * C);
	static const uint16_t apart[16] = {0, 4, 32, 36, 256, 260, 288, 292, 2048, 2052, 2080, 2084, 2304, 2308, 2336, 2340};	/* two places between its bits */
	for (const uint8_t *const end = blocks + n * (DCH_DOWN + 2); blocks < end; blocks += K / 8) {
		uint8_t at[20] = {full ? P : 0};
		unsigned a = 0, b = 0, row = 0, col = 0;
		for (unsigned k = 0; k < K / 8; k++) {
			unsigned other = 0;				/* eight bits out of the interleaver */
			for (unsigned from, e = 0; e < 8; e++, other = other << 1 | (blocks[from >> 3] >> (7U - (from & 7U)) & 1U)) do {
				from = line_at[row] + (col < P ? base[at[row]] : col == P ? 0 : full && !row ? 1 : col);
				at[row] = (uint8_t)(at[row] + step[row] >= P ? at[row] + step[row] - P : at[row] + step[row]);
				if (++row == 20) row = 0, col++;
			} while (from >= K);
			uint32_t v = 0;
			for (int shift = 4; shift >= 0; shift -= 4) {
				const unsigned x = blocks[k] >> shift & 15U, za = coder[a][x], zb = coder[b][other >> shift & 15U];
				v = v << 12 | apart[x] | apart[za >> 4] >> 1 | apart[zb >> 4] >> 2, a = za & 7U, b = zb & 7U;
			}
			matched(&to, s, v, 24);
		}
		uint32_t tail = 0;
		for (unsigned k = 0; k < 6; k++) {			/* 4.2.3.2.2 */
			unsigned *const of = k < 3 ? &a : &b;
			const unsigned x = (*of >> 1 ^ *of >> 2) & 1U;
			tail = tail << 2 | x << 1, tail |= turbo(of, x);
		}
		matched(&to, s, tail, 12);
	}
	if (to.n) bits(&to, 0, 8 - to.n);
	/* The second interleaver: 30 columns, 8 rows at a time; each of its columns lies in the slots bit after bit, as turn() puts them. */
	const unsigned groups = ((unsigned)(to.at - line) + 29U) / 30U;
	for (unsigned g = 0; g < groups; g++) {
		const uint8_t *const from = line + 30U * g;
		const unsigned gap = 8U * g >= p->c->first ? p->c->tpc + p->c->tfci : 0;
		uint32_t rows[8];
		uint8_t cols[32];
		for (unsigned r = 0, bit = 0; r < 8; r++, bit += 30) {
			const uint8_t *const b = from + (bit >> 3);
			rows[(r >> 1) + 4U * (r & 1U)] = ((uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3]) << (bit & 7U) | b[4] >> (8U - (bit & 7U));
		}
		for (unsigned c = 0; c < 32; c += 8) {			/* 8 x 8 bits, turned over */
			uint32_t a = 0, b = 0, t;
			for (unsigned r = 0; r < 4; r++) a = a << 8 | (rows[7 - r] >> (24U - c) & 255U), b = b << 8 | (rows[3 - r] >> (24U - c) & 255U);
			t = (a ^ a >> 7) & 0x00aa00aaU, a ^= t ^ t << 7, t = (b ^ b >> 7) & 0x00aa00aaU, b ^= t ^ t << 7;
			t = (a ^ a >> 14) & 0x0000ccccU, a ^= t ^ t << 14, t = (b ^ b >> 14) & 0x0000ccccU, b ^= t ^ t << 14;
			t = (a & 0xf0f0f0f0U) | (b >> 4 & 0x0f0f0f0fU), b = (a << 4 & 0xf0f0f0f0U) | (b & 0x0f0f0f0fU), a = t;
			for (unsigned r = 0; r < 4; r++) cols[c + r] = (uint8_t)(a >> (24U - 8U * r)), cols[c + 4 + r] = (uint8_t)(b >> (24U - 8U * r));
		}
		for (unsigned k = 0; k < 30; k++) out[(p->at[wcdma_col30[k]] + 8U * g + (k % 2U ? 0 : gap)) >> 3] ^= cols[wcdma_col30[k]];
	}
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

unsigned dch_ul_code(const struct dch_cfg *c, unsigned cfn, unsigned j, const uint8_t *const x[DCH_TRCHS], uint32_t out[DCH_BITS])
{
	struct plan p;
	uint8_t col30[30];
	unsigned n = 0;
	ul_plan(c, j, &p);
	const unsigned rows = p.data / 30U;
	for (unsigned k = 0; k < 30; k++) col30[wcdma_col30[k]] = (uint8_t)k;
	memset(out, 0, DCH_BITS * sizeof(*out));
#define PUT(b) do { const unsigned k = col30[n % 30U] * rows + n / 30U; out[k >> 5] |= (uint32_t)(b) << (k & 31U), n++; } while (0)	/* 4.2.11 */
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const unsigned f = c->t[i].frames, col = column(&c->t[i])[cfn % f];
		const int minus = 2 * (p.dn[i] < 0 ? -p.dn[i] : p.dn[i]), plus = 2 * p.n[i];
		int e = p.dn[i] ? e_ini(p.n[i], p.dn[i], (int)f, col) : 1;
		for (unsigned m = 0; m < p.n[i]; m++) {
			const uint8_t v = x[i][m * f + col];
			e -= minus;
			if (p.dn[i] < 0) { if (e <= 0) e += plus; else PUT(v); }
			else { PUT(v); for (; e <= 0; e += plus) PUT(v); }
		}
	}
#undef PUT
	return p.data;
}

enum { UNKNOWN = 255 };
static void begin(struct dch_rx *r, unsigned i) { r->tf[i] = UNKNOWN, r->got[i] = 0, memset(r->soft + i * DCH_TTI, 0, r->c->t[i].tfs ? (coded(&r->c->t[i], r->c->t[i].tfs - 1U) + 3U) & ~3U : 0); }

void dch_ul_miss(struct dch_rx *r, unsigned cfn)
{
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		if (cfn % r->c->t[i].frames == 0) begin(r, i);
		r->got[i]++;
	}
}

DCH_HOT void dch_ul_frame(struct dch_rx *r, unsigned cfn, unsigned j, const int8_t *soft)
{
	const struct dch_cfg *const c = r->c;
	struct plan p;
	int8_t *const u = (int8_t *)r->work;
	ul_plan(c, j, &p);
	const unsigned rows = p.data / 30U;
	for (unsigned c30 = 0; c30 < 30 && rows; c30++) for (unsigned k = 0; k < rows; k++) u[30U * k + wcdma_col30[c30]] = *soft++;     /* 4.2.11 back */
	const int8_t *at = u;
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &c->t[i];
		const unsigned f = t->frames, n = cfn % f;
		if (!n) begin(r, i);
		if (r->tf[i] == UNKNOWN) r->tf[i] = c->tfc[j][i];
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
	const int size = r->tf[i] == UNKNOWN ? -1 : t->bits[r->tf[i]];
	uint8_t *const bits = r->work, *const trace = r->work + ((DCH_K + 8 + 15) & ~15);
	unsigned any = !t->crc;
	if (size < 0 || r->got[i] != t->frames) return -1;
	wcdma_viterbi(r->soft + i * DCH_TTI, (unsigned)size + t->crc + 8U, t->rate, 8, bits, trace);
	memset(block, 0, ((unsigned)size + 7U) / 8U);
	for (unsigned k = 0; k < (unsigned)size + t->crc; k++) {
		if (k < (unsigned)size) block[k >> 3] |= (uint8_t)(bits[k] << (7U - (k & 7U)));
		any |= bits[k];
	}
	return any && (!t->crc || wcdma_crc_good(bits, (unsigned)size, t->crc));	/* silence decodes to zeros, whose CRC is zeros */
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
