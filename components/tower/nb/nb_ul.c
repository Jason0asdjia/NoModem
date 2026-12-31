/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See nb_ul.h. */
#include "nb_ul.h"

#include <math.h>
#include <string.h>

#include "enb_code.h"
#include "srsran.h"
#include "turbo.h"

#define TAU 6.28318530717958647692
struct c { float re, im; };
static struct c mul(struct c a, struct c b) { return (struct c){a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re}; }
static struct c mulc(struct c a, struct c b) { return (struct c){a.re * b.re + a.im * b.im, a.im * b.re - a.re * b.im}; }	/* a conj(b) */
static struct c turn(double a) { const float f = (float)(a - (double)(int32_t)a) * (float)TAU; return (struct c){cosf(f), sinf(f)}; }	/* by a whole turns and what is over */
static float power(struct c a) { return a.re * a.re + a.im * a.im; }

void nb_ear_put(struct nb_ear *e, const uint32_t *w, uint32_t n)
{
	while (n) {
		uint32_t i = e->i, q = e->q, x = 0;
		const uint32_t m = n < 64 - e->have ? n : 64 - e->have;
		for (uint32_t k = 0; k < m; k++) x = *w++ ^ 0x80200U, i += x >> 10 & 0x3ffU, q += x & 0x3ffU;	/* a field is then the sample + 512 */
		n -= m, e->i = i, e->q = q, e->have += m;
		if (e->have < 64) return;
		const int a = (int)(x & 0x3ffU) - 512, top = a < 0 ? -a : a;	/* one word in 64 is enough for a look at the level */
		if (top > e->top) e->top = (uint16_t)top;
		if (e->n < e->most) e->iq[2 * e->n] = (int16_t)((int)i - 32768), e->iq[2 * e->n + 1] = (int16_t)((int)q - 32768), e->n++;
		e->i = e->q = e->have = 0;
	}
}

float nb_ear_level(struct nb_ear *e)
{
	int64_t sum[2] = {0, 0};
	double p = 0;
	const int n = (int)e->n;
	for (int i = 0; i < 2 * n; i++) sum[i % 2] += e->iq[i];
	const int mean[2] = {n ? (int)(sum[0] / n) : 0, n ? (int)(sum[1] / n) : 0};
	for (int i = 0; i < 2 * n; i++) {
		const int v = e->iq[i] - mean[i % 2];
		e->iq[i] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
		p += (double)v * v;
	}
	return n ? (float)sqrt(p / n) : 0;
}

/* The mean of the capture times exp(-j 2 pi f (t - at)) from `from` to `to`; zero if less than half of it is there. */
static struct c tone(const struct nb_air *a, double f, double from, double to, double at)
{
	const int most = (int)((to - from) / a->step), i0 = (int)ceil((from + 2 - a->first) / a->step), i1 = (int)floor((to - 2 - a->first) / a->step);
	const int lo = i0 < 0 ? 0 : i0, hi = i1 >= a->n ? a->n - 1 : i1;
	struct c sum = {0, 0};
	if (hi - lo + 1 < most / 2 || hi < lo) return sum;
	struct c p = turn(-1e-6 * ((f + a->hz) * (a->first + lo * a->step) - f * at));	/* the receiver's own offset from time 0 on */
	const struct c d = turn(-(f + a->hz) * 1e-6 * a->step);
	for (int i = lo; i <= hi; i++, p = mul(p, d)) {
		const struct c x = mul((struct c){a->iq[2 * i], a->iq[2 * i + 1]}, p);
		sum.re += x.re, sum.im += x.im;
	}
	return (struct c){sum.re / (float)(hi - lo + 1), sum.im / (float)(hi - lo + 1)};
}

/* Preambles: four groups of 1.4 ms, each a tone of 3.75 kHz's grid that hops by 1, 6 and 1 tones (10.1.6) */

enum { GROUPS = 4, PARTS = 5 };
#define GROUP 1400.0
#define SHIFT 270.0		/* from one part of a group to the next, us */
static void hops(int first, int k[GROUPS])
{
	k[0] = first;
	k[1] = k[0] % 2 ? k[0] - 1 : k[0] + 1;
	k[2] = k[1] < 6 ? k[1] + 6 : k[1] - 6;
	k[3] = k[2] % 2 ? k[2] - 1 : k[2] + 1;
}
static double knock_hz(int k) { return (k - 24 + 0.5) * 3750; }

bool nb_knock(const struct nb_air *a, uint16_t pci, double at, struct nb_knock *best)
{
	static struct c y[GROUPS][12][PARTS];
	float sum[12], all = 0, top = 0, hz[12];
	int k[GROUPS], who = 0;
	(void)pci;		/* its hops come in with the second repetition */
	for (int g = 0; g < GROUPS; g++)
		for (int t = 0; t < 12; t++)
			for (int s = 0; s < PARTS; s++) {
				const double from = at + a->late + g * GROUP + 40 + s * SHIFT;
				y[g][t][s] = tone(a, knock_hz(t), from, from + 265, at + a->late + g * GROUP + 66.667);
				all += power(y[g][t][s]);
			}
	for (int t = 0; t < 12; t++) {
		struct c c = {0, 0};
		hops(t, k);
		for (int g = 0; g < GROUPS; g++)
			for (int s = 1; s < PARTS; s++) { const struct c x = mulc(y[g][k[g]][s], y[g][k[g]][s - 1]); c.re += x.re, c.im += x.im; }
		hz[t] = atan2f(c.im, c.re) / (float)(TAU * SHIFT * 1e-6);
		sum[t] = 0;
		for (int g = 0; g < GROUPS; g++) {
			struct c z = {0, 0};
			for (int s = 0; s < PARTS; s++) { const struct c x = mul(y[g][k[g]][s], turn(-(double)hz[t] * s * SHIFT * 1e-6)); z.re += x.re, z.im += x.im; }
			sum[t] += power(z) / PARTS;
		}
		if (sum[t] > top) top = sum[t], who = t;
	}
	/* What the other tones have, of 4 x 12 x 5 parts all but 4 x 5: the noise in a part. */
	float own = 0;
	hops(who, k);
	for (int g = 0; g < GROUPS; g++) for (int s = 0; s < PARTS; s++) own += power(y[g][k[g]][s]);
	const float noise = (all - own) / (GROUPS * 11 * PARTS) + 1e-9f;
	best->tone = who, best->hz = hz[who], best->snr = 10 * log10f(top / noise / GROUPS);
	if (top < 8 * GROUPS * noise) return false;
	/* How late: the phase's slope over the four tones, and what is left of the offset, over the time. */
	struct c z[GROUPS];
	for (int g = 0; g < GROUPS; g++) {
		z[g] = (struct c){0, 0};
		for (int s = 0; s < PARTS; s++) {
			const struct c x = mul(y[g][k[g]][s], turn(-(double)hz[who] * (g * GROUP + s * SHIFT) * 1e-6));
			z[g].re += x.re, z[g].im += x.im;
		}
	}
	top = 0;
	for (int off = -8; off <= 8; off++) {		/* of 6 Hz */
		struct c w[GROUPS], d[GROUPS];
		for (int g = 0; g < GROUPS; g++) w[g] = mul(z[g], turn(knock_hz(k[g]) * -20e-6 - off * 6 * g * GROUP * 1e-6)), d[g] = turn(knock_hz(k[g]) * 0.5e-6);
		for (int late = -40; late <= 80; late++) {	/* half microseconds */
			struct c c = {0, 0};
			for (int g = 0; g < GROUPS; g++) c.re += w[g].re, c.im += w[g].im, w[g] = mul(w[g], d[g]);
			if (power(c) > top) top = power(c), best->late = (float)late * 0.5f, best->hz = hz[who] + (float)off * 6;
		}
	}
	return true;
}

/* Data and answers: slots of 7 symbols, symbol 3 (an answer: 2, 3 and 4) is the pilot */

static double start(int l) { return (l / 7 * 960 + l % 7 * 137 + (l % 7 > 0)) / 1.92; }		/* symbol l's cyclic prefix, us */
static double body(int l) { return start(l) + (9 + (l % 7 == 0)) / 1.92; }
static double up_hz(int tone) { return (tone - 6 + 0.5) * 15000; }

/* Symbol l as the phone meant it (10.1.5): without the phase that makes one symbol go on from the other, and without the turn of every second one. */
static struct c symbol(const struct nb_air *a, int k, int order, int l)
{
	double way = 0;		/* the tone's own time up to symbol l, without the first one's */
	for (int m = 1; m <= l % 7; m++) way += (128 + 9) / 1.92;
	way += l / 7 * (128 * 7 + 9 * 7 + 1) / 1.92;
	const struct c x = tone(a, up_hz(k), start(l) + a->late, start(l + 1) + a->late, body(l) + a->late);
	return mul(x, turn(-up_hz(k) * way * 1e-6 - (l % 2 ? 0.25 / order : 0)));
}

static uint32_t scrambling(const struct nb_up *u)
{
	return ((uint32_t)u->rnti << 14) + (u->subframe / 10U % 2U << 13) + (u->subframe % 10U << 9) + u->pci;
}

/* The pilots' signs (36.211, demodulation reference signals), slot by slot. */
static void pilots(uint16_t pci, int slots, float *r)
{
	srsran_sequence_state_t q;
	srsran_sequence_state_init(&q, 35);
	srsran_sequence_state_gen_f(&q, 1, r, (uint32_t)slots);
	for (int n = 0; n < slots; n++) if (__builtin_parity((unsigned)(n % 16 & pci % 16))) r[n] = -r[n];
}

/* The channel of each slot from its pilots h (over (1 + j) / sqrt(2)): the offset, taken out of h, and a mean over the slots around. Returns the noise. */
static float channel(struct c *h, struct c *mean, int slots, float *hz)
{
	enum { AROUND = 3 };
	struct c c = {0, 0};
	float noise = 0;
	int count = 0;
	for (int n = 1; n < slots; n++) { const struct c x = mulc(h[n], h[n - 1]); c.re += x.re, c.im += x.im; }
	*hz = atan2f(c.im, c.re) / (float)TAU * 2000;
	for (int n = 0; n < slots; n++) h[n] = mul(h[n], turn(-(double)*hz * n / 2000));
	for (int n = 0; n < slots; n++) {
		int lo = n - AROUND, hi = n + AROUND;
		if (lo < 0) lo = 0;
		if (hi >= slots) hi = slots - 1;
		mean[n] = (struct c){0, 0};
		for (int m = lo; m <= hi; m++) mean[n].re += h[m].re, mean[n].im += h[m].im;
		const float w = 1.0f / (float)(hi - lo + 1);
		mean[n].re *= w, mean[n].im *= w;
		noise += power((struct c){h[n].re - mean[n].re, h[n].im - mean[n].im}) / (1 - w);
		count++;
	}
	return noise / (float)count + 1e-6f;
}

static void result(struct nb_ear_result *r, const struct c *h, int slots, float noise)
{
	float p = 0;
	for (int n = 0; n < slots; n++) p += power(h[n]) / (float)slots;
	r->level = sqrtf(p), r->snr = 10 * log10f(p / noise);
}

static const struct c diagonal = {0.70710678f, 0.70710678f};

bool nb_up(const struct nb_air *a, const struct nb_up *u, void *work, uint8_t *pdu, struct nb_ear_result *r)
{
	enum { SLOTS = 160 };
	static struct c h[SLOTS], mean[SLOTS];
	static float sign[2 * 6 * SLOTS];
	static int8_t soft[NB_UP_SOFT];
	const int slots = 16 * u->units, bits = 6 * slots * u->order, K = u->bits + 24;
	if (slots > SLOTS || u->bits > NB_UP_MOST) return false;
	pilots(u->pci, slots, sign);
	for (int n = 0; n < slots; n++) {
		h[n] = mulc(symbol(a, u->tone, u->order, 7 * n + 3), diagonal);
		h[n].re *= sign[n], h[n].im *= sign[n];
	}
	result(r, h, slots, channel(h, mean, slots, &r->hz));
	if (r->snr < -3) return false;
	srsran_sequence_state_t q;
	srsran_sequence_state_init(&q, scrambling(u));
	srsran_sequence_state_gen_f(&q, -45, sign, (uint32_t)bits);	/* a clean bit is 45; > 0: a one */
	for (int n = 0, i = 0; n < slots; n++)
		for (int l = 0; l < 7; l++) {
			if (l == 3) continue;
			const float w = 1.41421356f / (power(mean[n]) + 1e-9f);
			struct c z = mulc(mul(symbol(a, u->tone, u->order, 7 * n + l), turn(-(double)r->hz * (n * 500 + body(l) - body(3)) * 1e-6)), mean[n]);
			const float v[2] = {u->order == 1 ? (z.re + z.im) / 2 : z.re, z.im};
			for (int b = 0; b < u->order; b++, i++) {
				const float s = v[b] * w * sign[i];
				soft[i] = (int8_t)(s > 127 ? 127 : s < -127 ? -127 : s);
			}
		}
	int8_t *d = (int8_t *)work + LTE_TURBO_WORK(K);
	uint8_t *block = (uint8_t *)d + (3 * K + 13) / 2 * 2 + 2 * (K + 3);
	enb_dematch(soft, bits, 1, 0, d, K);
	if (!lte_turbo(d, (int16_t *)(void *)(d + (3 * K + 13) / 2 * 2), work, K, 12, block)) return false;
	memcpy(pdu, block, (size_t)u->bits / 8);
	return true;
}

int nb_ack(const struct nb_air *a, const struct nb_up *u, struct nb_ear_result *r)
{
	enum { SLOTS = 4 };
	struct c h[SLOTS], mean[SLOTS];
	float sign[16], c[8 * 20];
	srsran_sequence_state_t q;
	pilots(u->pci, SLOTS, sign);
	srsran_sequence_state_init(&q, u->pci);
	srsran_sequence_state_gen_f(&q, 1, c, 8 * 20);
	for (int n = 0; n < SLOTS; n++) {
		const int ns = (int)(2U * (u->subframe % 10U)) + n;	/* its three pilots turn by 0, 1 or 2 thirds from one to the next (table 5.5.2.2.1-2) */
		int v = 0;
		for (int i = 0; i < 8; i++) v |= (c[8 * (ns % 20) + i] < 0) << i;
		h[n] = (struct c){0, 0};
		for (int m = 0; m < 3; m++) {
			const struct c x = mul(mulc(symbol(a, u->tone, 1, 7 * n + 2 + m), diagonal), turn(-(v % 3) * m / 3.0));
			h[n].re += x.re * sign[n] / 3, h[n].im += x.im * sign[n] / 3;
		}
	}
	const float noise = channel(h, mean, SLOTS, &r->hz);
	result(r, h, SLOTS, noise);
	srsran_sequence_state_init(&q, scrambling(u));
	srsran_sequence_state_gen_f(&q, 1, sign, 16);
	float yes = 0, all = 0;
	for (int n = 0, i = 0; n < SLOTS; n++)
		for (int l = 0; l < 7; l++) {
			if (l >= 2 && l <= 4) continue;
			const struct c z = mulc(mulc(mul(symbol(a, u->tone, 1, 7 * n + l), turn(-(double)r->hz * (n * 500 + body(l) - body(3)) * 1e-6)), diagonal), mean[n]);
			yes -= z.re * sign[i++], all += sqrtf(power(z));
		}
	/* Nothing there: the 16 bits do not agree. */
	return fabsf(yes) < 0.6f * all ? -1 : yes > 0;
}
