/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NR+: the receiver (dect_phy.h). */
#include <esp_sdr/esp_sdr_rx.h>

#include "dect_priv.h"
#include "lte_phy_internal.h"

/* 16 to 6.912 MS/s, 54 outputs to 125 inputs, by the 20 MHz receiver's vector kernel: 4 outputs from 12 inputs, so 4 taps each: 0.25 + 0.18 cos(pi t / 2),
 * |t| < 2. What it lets fold into the channel lies 6.9 MHz away and more, 26 dB down. */
enum { groups = 27, inputs = 12 };
static int16_t taps[groups + 1][inputs][8] __attribute__((aligned(16)));
static int32_t steps[groups];
/* The STF at 4 MS/s, unit power. */
enum { lag = 37, span = 7 * lag, near = 16 };
static float ref[span][2];

void dect_init(void)
{
	for (int g = 0; g < groups; g++) {
		const int phase = 2 * (7 * g % groups);
		for (int j = 0; j < 4; j++)
			for (int i = 0; i < inputs; i++) {
				const float t = (float)i - 2.0f - (float)(phase + 125 * j) / 54.0f;
				taps[g][i][2 * j] = taps[g][i][2 * j + 1] = (int16_t)(fabsf(t) < 2.0f ? lrintf(16384.0f * (0.25f + 0.18f * cosf((float)M_PI / 2 * t))) : 0);
			}
		steps[g] = 4 * ((phase + 500) / 54 - inputs);
	}
	for (int n = 0; n < span; n++) {
		float re = 0, im = 0;
		for (int i = 0; i < 14; i++) {
			const float a = 6.28318531f * 0.027f / 4.0f * (float)(n * 4 * (i < 7 ? i - 7 : i - 6)) + (float)M_PI / 4;
			re += dect_stf[i] * cosf(a), im += dect_stf[i] * sinf(a);
		}
		const float c = dect_cover[(int)((float)n * 0.25f * 1.728f / 16.0f)] / sqrtf(14.0f);
		ref[n][0] = c * re, ref[n][1] = c * im;
	}
}

/* The sum of 4 samples, without the mean. */
struct iq { int16_t i, q; };
static inline struct iq four(const struct dect_heard *h, const uint32_t *w)
{
	int i = -h->four[0], q = -h->four[1];
	for (int k = 0; k < 4; k++) i += esp_sdr_rx_i(w[k]), q += esp_sdr_rx_q(w[k]);
	return (struct iq){(int16_t)i, (int16_t)q};
}

/* The STF is one pattern of 9.26 us seven times, with signs: 37 samples at 4 MS/s. The sum of all products of neighbours, with the signs taken out: a constant
 * level (DC) cancels in it. On from one place to the next only five products change. */
static bool look(struct dect_heard *h, int *from, int to, void *work)
{
	enum { reach = 7 * lag + 1, thin = 4, sure = 6 * lag };	/* the first patterns alone, after silence, look like a packet too: the best within a whole STF */
	struct iq *const y = work;	/* rings of 512: the samples, and their products with the one a pattern before */
	int32_t (*const r)[2] = (void *)(y + 512);
	int32_t mean[2] = {0};
	if (to > h->count - 4 * (reach + near + 2)) to = h->count - 4 * (reach + near + 2);
	const int m0 = *from / 4, m1 = to / 4;
	*from = h->count;	/* nothing more to look for */
	if (m1 <= m0) return false;
	for (int n = 4 * m0; n < 4 * m1; n += thin + 1) mean[0] += esp_sdr_rx_i(h->words[n]), mean[1] += esp_sdr_rx_q(h->words[n]);
	for (int k = 0; k < 2; k++) h->dc[k] = (float)mean[k] / (float)((4 * (m1 - m0) + thin) / (thin + 1));
	for (int k = 0; k < 2; k++) h->four[k] = (int16_t)lrintf(4 * h->dc[k]);
	static const int16_t weight[5][2] = {{0, 1}, {2 * lag, -2}, {3 * lag, 2}, {4 * lag, -2}, {6 * lag, 1}};	/* the signs' changes, from the first pair's edge on */
	int32_t pr = 0, pi = 0;
	int32_t energy = 0;
	float best = 0, turn = 0;
	int at = -1;
	for (int m = m0 - span; m < m1; m++) {	/* a packet would begin at m + 1 */
		const int lead = m + span;	/* the newest sample */
		const struct iq v = y[lead & 511] = lead >= m0 ? four(h, h->words + 4 * lead) : (struct iq){0, 0};
		const struct iq old = lead - span >= m0 ? y[(lead - span) & 511] : (struct iq){0, 0};
		energy += ((v.i * v.i + v.q * v.q) >> 5) - ((old.i * old.i + old.q * old.q) >> 5);
		const struct iq u = y[(lead - lag) & 511];
		int32_t *const now = r[lead & 511];
		if (lead - lag >= m0) now[0] = (u.i * v.i + u.q * v.q) >> 5, now[1] = (u.i * v.q - u.q * v.i) >> 5;
		else now[0] = now[1] = 0;
		for (int k = 0; k < 5; k++) {
			const int b = lead - weight[k][0];
			if (b >= m0) pr += weight[k][1] * r[b & 511][0], pi += weight[k][1] * r[b & 511][1];
		}
		if (m < m0 || m & 3) continue;
		const float e = (float)energy, p = (float)pr * (float)pr + (float)pi * (float)pi;
		if (p > 0.04f * e * e && p > best * e * e) best = p / (e * e), at = m, turn = atan2f((float)pi, (float)pr);
		if (at >= 0 && m > at + sure) break;
	}
	if (at < 0) return false;
	/* Fine: against the STF itself, with the carrier's offset taken out. */
	float (*const z)[2] = work;
	float hz = turn / 6.28318531f * 4e6f / lag, most = 0, before = 0, sums[2 * near + 1] = {0}, pattern[7][2] = {{0}}, power = 0;
	const int first = at + 1 - near < m0 ? m0 : at + 1 - near;
	const float step = -6.28318531f * hz / 4e6f, wr = cosf(step), wi = sinf(step);
	float c = 1, s = 0;
	for (int n = 0; n < span + 2 * near; n++) {
		const struct iq v = four(h, h->words + 4 * (first + n));
		z[n][0] = v.i * c - v.q * s, z[n][1] = v.i * s + v.q * c;
		const float t = c * wr - s * wi;
		s = c * wi + s * wr, c = t;
		if (n >= near && n < near + span) power += v.i * v.i + v.q * v.q;
	}
	int d0 = 0, even = 0;
	/* Every second place, then the two beside the best. */
	for (int k = 0; k < near + 3; k++) {
		if (k == near + 1) even = d0;
		const int d = k <= near ? 2 * k : k == near + 1 ? even - 1 : even + 1;
		if (d < 0 || d > 2 * near) continue;
		float now[7][2], re = 0, im = 0;
		for (int k = 0, n = 0; k < 7; k++) {
			float a = 0, b = 0;
			for (int e = n + lag; n < e; n++) a += z[d + n][0] * ref[n][0] + z[d + n][1] * ref[n][1], b += z[d + n][1] * ref[n][0] - z[d + n][0] * ref[n][1];
			now[k][0] = a, now[k][1] = b, re += a, im += b;
		}
		sums[d] = re * re + im * im;
		if (sums[d] > most) most = sums[d], d0 = d, memcpy(pattern, now, sizeof(now));
	}
	if (most < 0.1f * power * span) return *from = 4 * (at + near), false;	/* (noise: 1 / span) not the STF: on from there */
	float re = 0, im = 0;
	for (int k = 0; k < 4; k++) re += pattern[k + 3][0] * pattern[k][0] + pattern[k + 3][1] * pattern[k][1], im += pattern[k + 3][1] * pattern[k][0] - pattern[k + 3][0] * pattern[k][1];
	hz += atan2f(im, re) / 6.28318531f * 4e6f / (3 * lag);
	before = d0 ? sums[d0 - 1] : 0;
	const float after = d0 < 2 * near ? sums[d0 + 1] : 0;
	h->start = 4.0f * ((float)(first + d0) + 0.5f * (after - before) / (2 * most - after - before)) + 1.5f;	/* the middle of 4 samples */
	h->hz = hz;
	h->level = sqrtf(power / span) / 4.0f;
	for (h->shift = 0; h->shift < 6 && h->level * 0.70711f * (float)(64 << h->shift) < FFT_LEVEL;) h->shift++;
	return true;
}

bool dect_find(struct dect_heard *h, int from, int to, void *work)
{
	if (to > h->count) to = h->count;
	while (from < to)
		if (look(h, &from, to, work)) return true;
	return false;
}

/* Symbol l's tones: I, Q. The transform begins 8 samples (1.2 us) before the prefix's end. */
static void transform(const struct dect_heard *h, int l, int16_t *room, int16_t *out)
{
	enum { early = 8, taken = 608 };
	uint32_t *const w = (uint32_t *)(room + 2 * points);
	const int sample = begins(l) + prefix - early;
	const int place = 2 * (int)lrintf(27.0f * (h->start + (float)sample * (125.0f / 54.0f)));	/* in 1/54 of a word */
	const int at = place / 54 - 2;
	int g = place % 54 / 2 * 4 % groups, have = h->count - at < taken ? h->count - at : taken;
	if (have < 0) have = 0;
	memcpy(w, h->words + at, 4 * (size_t)have);
	memset(w + have, 0, 4 * (size_t)(taken - have));
	l20_unpack_pie(w, taken / 4);
	const int16_t *in = (const int16_t *)w;
	int16_t *to = room;
	for (int left = points / 4; left; g = 0) {
		const int n = left < groups - g ? left : groups - g;
		in = l20_resamp_pie(in, to, taps[g][0], steps + g, n, 9 - h->shift);
		to += 8 * n, left -= n;
	}
	nr_dc_pie(room, points / 4, ((uint32_t)lrintf(h->dc[0] * (float)(32 << h->shift)) & 0xffffU) | (uint32_t)lrintf(h->dc[1] * (float)(32 << h->shift)) << 16);
	int16_t fine[32] __attribute__((aligned(16)));
	uint32_t coarse[points / 16 + 1];
	const float step = -h->hz / 6.912e6f;
	nr_phasors(fine, 16, 32767, 0, step);
	nr_phasors((int16_t *)coarse, points / 16, 32000, step * (float)sample, 16 * step);
	const struct pie_rotate_job job = {room, points / 16, 0, coarse, fine, 15};
	pie_rotate_core(&job);
	fft256_fwd_sc16(room);
	for (int i = 0; i < tones; i++) memcpy(out + 2 * i, room + 2 * (tone(i) & (points - 1)), 4);
}

/* The channel from the pilots of the first n pilot symbols: one for the whole packet but for its phase, which follows what is left of the carrier's offset. */
static void channel(struct dect_heard *h, int n, int16_t *room)
{
	float p[DECT_MOST][14][2], re = 0, im = 0;
	int16_t *const y = room + 2 * points + 2 * 608 - 2 * tones;
	for (int j = 0; j < n; j++) {
		if (j >= h->pilots) {	/* else the control field has needed them already */
			transform(h, 5 * j + 1, room, y);
			for (int i = 0; i < 14; i++) memcpy(h->pilot[j][i], y + 2 * (4 * i + (j % 2 ? 2 : 0)), 4);
		}
		for (int i = 0; i < 14; i++) {
			const int16_t *const v = h->pilot[j][i];
			p[j][i][0] = (float)(dect_drs[i] * v[0]), p[j][i][1] = (float)(dect_drs[i] * v[1]);
			if (i % 7) re += p[j][i][0] * p[j][i - 1][0] + p[j][i][1] * p[j][i - 1][1], im += p[j][i][1] * p[j][i - 1][0] - p[j][i][0] * p[j][i - 1][1];
		}
	}
	h->slope = atan2f(im, re) / 4, h->pilots = (uint8_t)n, h->phase[0] = 0;
	float sum[tones][3] = {{0}}, all = 0, noise = 0;
	for (int j = 0; j < n; j++) {
		re = im = 0;
		for (int i = 0; i < 14; i++) {
			const float a = -h->slope * (float)tone(4 * i + (j % 2 ? 2 : 0)), c = cosf(a), s = sinf(a), x = p[j][i][0] * c - p[j][i][1] * s;
			p[j][i][1] = p[j][i][0] * s + p[j][i][1] * c, p[j][i][0] = x;
			if (!j) continue;
			const int o = i + (j % 2 ? 1 : -1), other = o < 0 || o > 13 ? i : o;	/* the last symbol's pilots on both sides of this one */
			const float r = p[j - 1][i][0] + p[j - 1][other][0], q = p[j - 1][i][1] + p[j - 1][other][1];
			re += p[j][i][0] * r + p[j][i][1] * q, im += p[j][i][1] * r - p[j][i][0] * q;
		}
		if (j) {	/* p[j - 1] is turned back already; the turn goes on about as it did */
			const float guess = j > 1 ? 2 * h->phase[j - 1] - h->phase[j - 2] : 0, off = atan2f(im, re) - guess;
			h->phase[j] = guess + off - 6.28318531f * roundf(off / 6.28318531f);
		}
		const float c = cosf(-h->phase[j]), s = sinf(-h->phase[j]);
		for (int i = 0; i < 14; i++) {
			const float x = p[j][i][0] * c - p[j][i][1] * s;
			p[j][i][1] = p[j][i][0] * s + p[j][i][1] * c, p[j][i][0] = x;
		}
	}
	/* Each tone: the mean of all pilots at most 6 tones away. */
	enum { reach = 6 };
	for (int j = 0; j < n; j++)
		for (int i = 0; i < 14; i++) {
			const int at = 4 * i + (j % 2 ? 2 : 0);
			for (int t = at < reach ? 0 : at - reach; t <= at + reach && t < tones; t++) sum[t][0] += p[j][i][0], sum[t][1] += p[j][i][1], sum[t][2]++;
		}
	for (int t = 0; t < tones; t++) h->h[t][0] = sum[t][0] / sum[t][2], h->h[t][1] = sum[t][1] / sum[t][2], all += h->h[t][0] * h->h[t][0] + h->h[t][1] * h->h[t][1];
	for (int j = 0; j < n; j++)
		for (int i = 0; i < 14; i++) {
			const int t = 4 * i + (j % 2 ? 2 : 0);
			const float a = p[j][i][0] - h->h[t][0], b = p[j][i][1] - h->h[t][1];
			noise += (a * a + b * b) * sum[t][2] / (sum[t][2] - 1);
		}
	h->power = all / tones;
	h->snr = 10 * log10f(h->power / (noise / (float)(14 * n)) + 1e-6f);
}

/* Soft bits (> 0: 1) of symbol l's tones without pilots, bps each; returns behind the last. */
static int8_t *soften(const struct dect_heard *h, int l, int bps, int8_t *to, int16_t *room)
{
	int16_t *const y = room + 2 * points + 2 * 608 - 2 * tones;
	transform(h, l, room, y);
	int j = (l - 1) / 5;
	if (j > h->pilots - 2) j = h->pilots - 2;
	const float phase = h->phase[j] + (h->phase[j + 1] - h->phase[j]) * (float)(l - 1 - 5 * j) / 5, gain = 40.0f / h->power;
	const float wr = cosf(h->slope), wi = sinf(h->slope);
	float c = cosf(phase + h->slope * (float)tone(0)) * gain, s = sinf(phase + h->slope * (float)tone(0)) * gain;
	for (int i = 0; i < tones; i++) {
		const float hr = h->h[i][0] * c - h->h[i][1] * s, hi = h->h[i][0] * s + h->h[i][1] * c, a = y[2 * i], b = y[2 * i + 1];
		const float re = a * hr + b * hi, im = b * hr - a * hi;
		for (int k = 0; k < (i == tones / 2 - 1 ? 2 : 1); k++) {	/* there is no tone at 0 Hz */
			const float t = c * wr - s * wi;
			s = c * wi + s * wr, c = t;
		}
		if (is_pilot(l, i)) continue;
		const float middle = 0.63246f * gain * (h->h[i][0] * h->h[i][0] + h->h[i][1] * h->h[i][1]);
		const float v[4] = {bps == 1 ? -re - im : -re, -im, fabsf(re) - middle, fabsf(im) - middle};
		for (int k = 0; k < bps; k++) *to++ = (int8_t)(v[k] > 127 ? 127 : v[k] < -127 ? -127 : v[k]);
	}
	return to;
}

/* A code block of k bits from its `air` soft bits, `at` bits into what `seed` scrambles. true: its CRC is good; the bits are in out either way. */
static bool decode(const int8_t *soft, int air, int k, const uint8_t *code, int at, uint32_t crc, int order, int halves, uint8_t *out, uint8_t *work)
{
	int8_t *const d = (int8_t *)work;
	int16_t *const x = (int16_t *)(work + ((3 * (k + 4) + 15) & ~15));
	struct dect_match m = dect_match(k);
	memset(d, 0, 3 * (size_t)(k + 4));
	for (int i = 0; i < air; i++, at++) {
		dect_next(&m);
		int8_t *const p = d + m.stream * (k + 4) + m.place;
		const int v = *p + (code[at / 8] >> (7 - at % 8) & 1 ? -soft[i] : soft[i]);
		*p = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
	}
	return lte_turbo_crc(d, x, (uint8_t *)x + ((2 * (k + 3) + 15) & ~15), k, halves, crc, order, out) == 1;
}

int dect_control(struct dect_heard *h, void *work, int16_t *room)
{
	int8_t soft[pcc_bits];
	uint8_t code[pcc_bits / 8 + 1] = {0};
	h->type = 0, h->pilots = 0;
	channel(h, 2, room);
	(void)soften(h, 2, 2, soften(h, 1, 2, soft, room), room);
	srsran_sequence_apply_packed(code, code, pcc_bits, pcc_seed);
	for (int type = 1; type <= 2; type++) {
		uint8_t c[12];
		if (!decode(soft, pcc_bits, 40 * type + 16, code, 0, crc16, 16, 8, c, work)) continue;
		const struct dect_shape s = dect_shape(c, type);
		if (c[0] >> 5 >= type || !dect_bytes(s)) continue;	/* a format or a packet we do not know */
		memcpy(h->control, c, sizeof(h->control));
		h->shape = s, h->type = (uint8_t)type;
	}
	return h->type;
}

/* Every second symbol with data, on either core. */
struct half { const struct dect_heard *h; int first; int8_t *soft; int16_t *room; };
static void half(void *arg)
{
	struct half *const j = arg;
	const int bps = dect_bps[j->h->shape.mcs], end = 5 * j->h->shape.subslots - 1;
	int8_t *to = j->soft;
	for (int l = 3; l < end; l++) {
		int bits = 0;
		for (int i = 0; i < tones; i++) bits += is_pilot(l, i) ? 0 : bps;
		if ((l & 1) == j->first) (void)soften(j->h, l, bps, to, j->room);
		to += bits;
	}
	j->soft = to;
}

int dect_block(struct dect_heard *h, uint32_t network, uint8_t *out, void *work, int16_t *room)
{
	const struct dect_blocks b = dect_blocks(h->shape);
	const int bps = dect_bps[h->shape.mcs], size = dect_bytes(h->shape);
	int8_t *const soft = work;
	uint8_t *const code = (uint8_t *)work + DECT_CODED, *const block = code + DECT_CODED / 8, *const mem = (uint8_t *)work + ((DECT_CODED + DECT_CODED / 8 + 256 + 15) & ~15);
	if (h->shape.subslots < 2) return 0;
	channel(h, h->shape.subslots, room);
	struct half here = {h, 1, soft, room}, there = {h, 0, soft, room + DECT_ROOM};
	const bool both = sdr_phy_worker_start() == 0 && sdr_phy_worker_submit_if_idle(half, &there);
	half(&here);
	both ? sdr_phy_worker_join() : half(&there);
	const int8_t *const end = here.soft;
	memset(code, 0, DECT_CODED / 8);
	srsran_sequence_apply_packed(code, code, (uint32_t)(end - soft), dect_scrambling(h->type, network));
	uint32_t whole = 0, any = 0;
	for (int i = 0, at = 0, to = 0; i < b.n; i++) {
		const int k = b.k[i >= b.small], air = b.air + (i >= b.n - b.more ? bps : 0), bytes = k / 8 - (b.n > 1 ? 3 : 0);
		(void)decode(soft + at, air, k, code, at, b.n > 1 ? crc24b : crc24a, 24, 6, block, mem);
		whole = dect_crc(whole, block, bytes, crc24a, 24);
		for (int j = 0; j < bytes && to < size; j++) any |= out[to++] = block[j];
		at += air;
	}
	return any && !whole ? size : 0;
}
