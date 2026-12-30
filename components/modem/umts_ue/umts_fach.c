/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_fach.h. Clause numbers are 3GPP TS 25.212's. */
#include "umts_fach.h"

#include <string.h>

#include "wcdma.h"

/* 4.2.1 to 4.2.3: the coded bits of an interval with n blocks: cut into code blocks of at most 504 (5114) bits, all of one length. */
static unsigned coded(const struct umts_trch *t, unsigned l)
{
	const unsigned all = t->tf[l].blocks * (t->tf[l].bits + (unsigned)t->crc), most = t->rate ? 504 : 5114, cuts = (all + most - 1) / most;
	if (!all) return 0;
	const unsigned k = (all + cuts - 1) / cuts;
	return t->rate ? t->rate * cuts * (k + 8) : cuts * (3 * (k < 40 ? 40 : k) + 12);
}

/* 4.2.7: what channel i has in a frame of `data` bits when channel k brings n8[k] / 8 bits: 0: nothing. */
static unsigned share(const struct umts_sccpch *c, const uint32_t n8[UMTS_TRCHS], unsigned i, unsigned data)
{
	uint64_t sum = 0, z[2] = {0, 0};
	for (unsigned k = 0; k < c->trchs; k++) {
		sum += (uint64_t)c->t[k].rm * n8[k];
		if (k < i) z[0] = sum;
		if (k == i) z[1] = sum;
	}
	return sum ? (unsigned)(z[1] * data / sum - z[0] * data / sum) : 0;
}

void umts_fach_plan(struct umts_fach *f, const struct umts_sccpch *from)
{
	memset(f, 0, sizeof(*f)), f->c = *from;
	for (unsigned k = 0; k < 4; k++) f->was[k].number = UINT32_MAX;
	const struct umts_sccpch *const c = &f->c;
	uint32_t n8[UMTS_TRCHS] = {0};
	uint64_t top = 1;
	f->data = (uint16_t)(15U * ((5120U >> c->log2sf) - c->pilot - c->tfci)), f->kept = f->data > WCDMA_S_BITS / 2 ? 2 : 4;
	for (unsigned i = 0; i < c->trchs; i++) for (unsigned l = 0; l < c->t[i].tfs; l++) {
		f->size[i][l] = (uint16_t)coded(&c->t[i], l);
		if (f->size[i][l] > f->most[i]) f->most[i] = f->size[i][l];
	}
	if (!c->flexible) {						/* 4.2.7.2.1: every format as the largest */
		for (unsigned i = 0; i < c->trchs; i++) n8[i] = f->most[i] * 8U / c->t[i].frames;
		for (unsigned i = 0; i < c->trchs; i++) for (unsigned l = 0; l < c->t[i].tfs; l++) f->more[i][l] = (int16_t)((int)(c->t[i].frames * share(c, n8, i, f->data)) - (int)f->most[i]);
		return;
	}
	for (unsigned j = 0; j < c->tfcs; j++) {			/* 4.2.7.2.2: first by the fullest combination, */
		uint64_t sum = 0;
		for (unsigned i = 0; i < c->trchs; i++) sum += (uint64_t)c->t[i].rm * (f->size[i][c->tfc[j][i]] * 8U / c->t[i].frames);
		if (sum > top) top = sum;
	}
	for (unsigned i = 0; i < c->trchs; i++) for (unsigned l = 0; l < c->t[i].tfs; l++) {
		const uint64_t part = (uint64_t)f->data * c->t[i].rm * (f->size[i][l] * 8U / c->t[i].frames);
		f->more[i][l] = (int16_t)((int)(c->t[i].frames * (unsigned)((part + top - 1) / top)) - (int)f->size[i][l]);
	}
	for (unsigned j = 0; j < c->tfcs; j++) {			/* then less where that is too much */
		unsigned sum = 0;
		for (unsigned i = 0; i < c->trchs; i++) {
			const unsigned l = c->tfc[j][i];
			sum += (unsigned)(f->size[i][l] + f->more[i][l]) / c->t[i].frames, n8[i] = f->size[i][l] * 8U / c->t[i].frames;
		}
		for (unsigned i = 0; sum > f->data && i < c->trchs; i++) {
			const unsigned l = c->tfc[j][i];
			const int less = (int)(c->t[i].frames * share(c, n8, i, f->data)) - (int)f->size[i][l];
			if (f->more[i][l] > less) f->more[i][l] = (int16_t)less;
		}
	}
}

/* 4.3.3: the combination; -1: nothing was sent. */
static int combination(const struct umts_sccpch *c, const int8_t *soft)
{
	const unsigned slot = 5120U >> c->log2sf;
	int32_t sum[32] = {0}, all = 0, top = 0;
	int best = -1;
	if (!c->tfci) return 0;
	for (unsigned k = 0; k < 15U * c->tfci; k++) {
		const int v = soft[slot * (k / c->tfci) + k % c->tfci];
		all += v < 0 ? -v : v, sum[k & 31] += v;
	}
	for (unsigned j = 0; j < c->tfcs; j++) {
		const uint32_t word = wcdma_tfci_word(j);
		int32_t v = 0;
		for (unsigned k = 0; k < 32; k++) v += word >> k & 1U ? -sum[k] : sum[k];
		if (v > top) top = v, best = (int)j;
	}
	return 2 * top > all ? best : -1;				/* noise alone gives about a tenth */
}

/* ---- the turbo code (4.2.3.2), for the packets' FACH of most cells: one code block. A soft bit above 0 is a 0. ---- */

/* 4.2.3.2.3: which bit of k comes at each place behind the internal interleaver. */
static void mix(unsigned k, uint16_t *from)
{
	static const uint8_t twenty[20] = {19, 9, 14, 4, 0, 2, 5, 7, 12, 18, 10, 8, 13, 17, 3, 1, 16, 6, 15, 11};
	const unsigned rows = k < 160 ? 5 : k <= 200 || (k >= 481 && k <= 530) ? 10 : 20;
	unsigned p = k >= 481 && k <= 530 ? 53 : 7, v = 2, n = 0;
#define PRIME(n) ({ unsigned d = 2; while (d * d <= (n) && (n) % d) d++; d * d > (n); })
	while (k > rows * (p + 1)) do p++; while (!PRIME(p));
	for (unsigned x = 0, e = 0; e != p - 1; v += e != p - 1) for (x = v, e = 1; x != 1; e++) x = x * v % p;	/* its least primitive root (Table 2) */
	const unsigned columns = k <= rows * (p - 1) ? p - 1 : k <= rows * p ? p : p + 1;
	uint8_t base[64], step[20];
	for (unsigned j = 0, x = 1; j < p - 1; j++, x = x * v % p) base[j] = (uint8_t)x;
	for (unsigned i = 0, q = 1; i < rows; i++) {
		step[i] = (uint8_t)(q % (p - 1));
		do q = q < 7 ? 7 : q + 1; while (!PRIME(q) || (p - 1) % q == 0);
	}
	for (unsigned j = 0; j < columns; j++) for (unsigned i = 0; i < rows; i++) {
		unsigned c = j < p - 1 ? base[j * step[i] % (p - 1)] - (unsigned)(columns == p - 1) : j == p - 1 ? 0 : p;
		if (k == rows * (p + 1) && !i) c = j == 0 ? p : j == p ? 1 : c;
		const unsigned at = (rows == 20 ? twenty[i] : rows - 1 - i) * columns + c;
		if (at < k) from[n++] = (uint16_t)at;
	}
#undef PRIME
}

/* One of the two coders undone (max-log-MAP): x: the bits' soft values with what the other one thinks of them, z: this coder's parity, k + 3 each; out: the
 * same, better, k. The state's lowest bit is the newest. b: 8 (k + 4) values of work space. */
static void map(const int16_t *x, const int8_t *z, unsigned k, int16_t *out, int16_t *b)
{
	int a[8] = {0};
	for (unsigned s = 1; s < 8; s++) a[s] = -8000;
	for (unsigned s = 0; s < 8; s++) b[8 * (k + 3) + s] = s ? -8000 : 0;
#define STEP(s, in) const unsigned back = (in) ^ ((s) >> 1 & 1U) ^ (s) >> 2, to = ((s) << 1 | back) & 7U; const int g = ((in) ? -x[n] : x[n]) + (back ^ ((s) & 1U) ^ (s) >> 2 ? -z[n] : z[n])
	for (unsigned n = k + 3; n--;) {
		int best[8];
		for (unsigned s = 0; s < 8; s++) {
			best[s] = -30000;
			for (unsigned in = 0; in < 2; in++) { STEP(s, in); if (g + b[8 * (n + 1) + to] > best[s]) best[s] = g + b[8 * (n + 1) + to]; }
		}
		for (unsigned s = 0; s < 8; s++) b[8 * n + s] = (int16_t)(best[s] - best[0]);
	}
	for (unsigned n = 0; n < k; n++) {
		int next[8], one[2] = {-60000, -60000};
		for (unsigned s = 0; s < 8; s++) next[s] = -30000;
		for (unsigned s = 0; s < 8; s++) for (unsigned in = 0; in < 2; in++) {
			STEP(s, in);
			if (a[s] + g > next[to]) next[to] = a[s] + g;
			if (a[s] + g + b[8 * (n + 1) + to] > one[in]) one[in] = a[s] + g + b[8 * (n + 1) + to];
		}
		for (unsigned s = 0; s < 8; s++) a[s] = next[s] - next[0];
		const int l = (one[0] - one[1]) / 2;
		out[n] = (int16_t)(l > 1000 ? 1000 : l < -1000 ? -1000 : l);
	}
#undef STEP
}

enum { TURBO_BITS = 384, TURBO_WORK = 3 * TURBO_BITS + 12 + 2 * 8 * (TURBO_BITS + 4) + 2 * (4 * TURBO_BITS + 6) + TURBO_BITS };
_Static_assert((int)TURBO_WORK <= (int)WCDMA_WORK_BYTES, "work space");
/* c: the 3 k + 12 soft bits, at the begin of the work space; bits: k, a byte each. n blocks of `step` bits, their CRC of `crc` at the end: it stops when all are right. */
static uint8_t *turbo(int8_t *c, unsigned k, unsigned n, unsigned step, unsigned crc)
{
	int16_t *const b = (int16_t *)(c + 3 * TURBO_BITS + 12), *const x = b + 8 * (TURBO_BITS + 4), *const first = x + TURBO_BITS + 3, *const second = first + TURBO_BITS;
	uint16_t *const from = (uint16_t *)(second + TURBO_BITS);
	uint8_t *const bits = (uint8_t *)(from + TURBO_BITS + 3);
	int8_t *const z = (int8_t *)bits;                       /* (a parity stream in turn, before the bits are made) */
	mix(k, from);
	memset(second, 0, k * sizeof(*second));                 /* what coder 2 adds to the bits, in their order */
	for (unsigned half = 0; half < 12; half++) {
		const bool two = half & 1;
		const int8_t *const tail = c + 3 * k + 6 * two;
		for (unsigned i = 0; i < k; i++) {
			const unsigned at = two ? from[i] : i;
			const int v = c[3 * at] + 3 * (two ? first : second)[at] / 4;
			x[i] = (int16_t)v, z[i] = c[3 * i + 1 + two];
		}
		for (unsigned i = 0; i < 3; i++) x[k + i] = tail[2 * i], z[k + i] = tail[2 * i + 1];
		int16_t *const out = two ? second : first;
		/* (its result goes to b's first k values: they are not needed any more when they are written) */
		map(x, z, k, b, b);
		unsigned good = 0;
		for (unsigned i = 0; i < k; i++) {
			const unsigned at = two ? from[i] : i;
			const int l = b[i];
			out[at] = (int16_t)(l - x[i]), bits[at] = l < 0;
		}
		for (unsigned m = 0; m < n; m++) good += (unsigned)wcdma_crc_good(bits + m * step, step - crc, crc);
		if (good == n) break;
	}
	return bits;
}

/* Channel i's interval of frames from .. : 4.2.5 and 4.2.7.5 undone, decoded, its blocks handed on. */
static void interval(const struct umts_fach *f, unsigned i, uint32_t from, unsigned l, uint8_t *work, void (*out)(void *, unsigned, const uint8_t *, unsigned, bool), void *context)
{
	static const uint8_t p1[4] = {0, 2, 1, 3};			/* 4.2.5.2 Table 4 for four frames: column c is this frame */
	const struct umts_trch *const t = &f->c.t[i];
	const unsigned frames = t->frames, blocks = t->tf[l].blocks, step = t->tf[l].bits + (unsigned)t->crc, size = f->size[i][l], steps = blocks * step + (t->rate ? 8 : 0);
	const int more = f->more[i][l], less = -more, most = f->c.flexible ? (int)size : (int)f->most[i];
	/* The pattern's counters: one for all bits, or, when the turbo code is punctured, one for each of its three streams: the bits themselves are all there. */
	const bool apart = !t->rate && more < 0;
	int e[3] = {1, 1, 1}, minus[3] = {2 * (less < 0 ? -less : less)}, plus[3] = {2 * most};
	if (apart) e[0] = e[1] = e[2] = most / 3, minus[0] = 0, minus[1] = 2 * ((less + 1) / 2), plus[1] = 2 * (most / 3), minus[2] = less / 2, plus[2] = most / 3;
	const int8_t *soft[4];
	int8_t *const x = (int8_t *)work;
	uint8_t *bits = work + 3 * WCDMA_STEPS, block[(504 + 7) / 8];
	if (!blocks || steps > (t->rate ? WCDMA_STEPS : TURBO_BITS) || steps < 40 || (t->crc != 12 && t->crc != 16)) return;
	for (unsigned c = 0; c < frames; c++) {
		const unsigned k = (from + (frames == 4 ? p1[c] : c)) % f->kept;
		soft[c] = f->bits + k * f->data + f->was[k].at[i];
	}
	unsigned k = 0;
#define SOFT() (soft[k % frames][k / frames])
	for (unsigned m = 0; m < size; m++) {
		const unsigned s = apart ? m % 3 : 0;
		int v = 0;
		e[s] -= minus[s];
		if (more < 0) { if (e[s] <= 0) e[s] += plus[s]; else v = SOFT(), k++; }
		else for (v = SOFT(), k++; e[s] <= 0; e[s] += plus[s]) v += SOFT(), k++;
		x[m] = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
	}
#undef SOFT
	if (t->rate) wcdma_viterbi(x, steps, t->rate, 8, bits, work + 4 * WCDMA_STEPS);
	else bits = turbo(x, steps, blocks, step, t->crc);
	for (unsigned b = 0; b < blocks; b++) {
		const uint8_t *const at = bits + b * step;
		memset(block, 0, sizeof(block));
		for (unsigned n = 0; n < t->tf[l].bits; n++) block[n >> 3] |= (uint8_t)(at[n] << (7 - (n & 7)));
		out(context, i, block, t->tf[l].bits, wcdma_crc_good(at, t->tf[l].bits, t->crc));
	}
}

void umts_fach_frame(struct umts_fach *f, const int8_t *soft, uint32_t frame, uint8_t *work, void (*out)(void *context, unsigned channel, const uint8_t *block, unsigned bits, bool good), void *context)
{
	const struct umts_sccpch *const c = &f->c;
	const unsigned slot = 5120U >> c->log2sf, data = slot - c->pilot - c->tfci, rows = f->data / 30U, now = frame % f->kept;
	const int j = combination(c, soft);
	if (j < 0) return;
	f->was[now].number = frame;
	for (unsigned k = 0; k < f->data; k++) f->bits[now * f->data + 30 * (k % rows) + wcdma_col30[k / rows]] = soft[slot * (k / data) + c->tfci + k % data];	/* 4.2.11 undone */
	for (unsigned i = 0, at = 0; i < c->trchs; i++) {
		const unsigned l = c->tfc[j][i];
		f->was[now].tf[i] = (uint8_t)l, f->was[now].at[i] = (uint16_t)at;
		at += (unsigned)((c->flexible ? f->size[i][l] : f->most[i]) + f->more[i][l]) / c->t[i].frames;
	}
	for (unsigned i = 0; i < c->trchs; i++) {
		const unsigned frames = c->t[i].frames, in = frame % frames, l = f->was[now].tf[i];
		bool whole = frames <= f->kept && in + 1 == frames;
		for (unsigned q = 1; q < frames && whole; q++) whole = f->was[(frame - q) % f->kept].number == frame - q && f->was[(frame - q) % f->kept].tf[i] == l;
		if (whole) interval(f, i, frame - in, l, work, out, context);
	}
}
