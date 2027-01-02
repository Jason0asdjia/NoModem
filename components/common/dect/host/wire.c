/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Our sender and receiver at the radio's own words, and a cable with noise, a carrier offset, a delay and a crystal's error (wire.h). */
#include <stdlib.h>

#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "dect_mac.h"
#include "dect_priv.h"
#include "wire.h"

#define OUT __attribute__((visibility("default")))
enum { hole = 14, bank_words = 16380 };
static const double rate = 3.456e6, tau = 6.283185307179586;
static uint8_t work[DECT_WORK] __attribute__((aligned(16)));
static int16_t room[2 * DECT_ROOM] __attribute__((aligned(16)));

static float gauss(void) { return sqrtf(-2 * logf(((float)rand() + 1) / ((float)RAND_MAX + 1))) * cosf(6.2831853f * (float)rand() / (float)RAND_MAX); }
/* A low-pass of half width `half` input samples, cut at `cut` of their rate. */
static double filter(double t, double half, double cut)
{
	const double r = t / half;
	if (fabs(r) >= 1) return 0;
	const double x = tau * cut * t, w = 0.42 + 0.5 * cos(tau / 2 * r) + 0.08 * cos(tau * r);
	return (fabs(x) < 1e-9 ? 1 : sin(x) / x) * 2 * cut * w;
}

OUT int wire_bytes(int subslots, int mcs) { return dect_bytes((struct dect_shape){(uint8_t)subslots, (uint8_t)mcs}); }

OUT void wire_noise(const struct wire *w, float *iq, int n)
{
	const float s = sqrtf((float)(rate / (56 * 27e3)) * powf(10, -w->snr / 10) / 2);	/* for a signal of power 1 */
	for (int i = 0; i < 2 * n; i++) iq[i] += s * gauss();
}

OUT int wire_send(const struct wire *w, const uint8_t *control, int type, uint32_t network, const uint8_t *block, float *iq, int n)
{
	static uint32_t bank[3][bank_words];
	static float dac[3 * (bank_words + hole)][2];
	struct dect_send s;
	int count = 0;
	dect_init();
	memset(bank, 0xff, sizeof(bank));
	if (!dect_send(&s, control, type, network, block, 0, work)) return 0;
	uint32_t *const b[3] = {bank[0], bank[1], bank[2]};
	for (int l = s.symbols - 1; l >= 0; l--) dect_send_symbol(&s, l, b, hole, room);	/* any order */
	memset(dac, 0, sizeof(dac));
	for (int k = 0; k < 3; k++) {
		const int words = dect_send_words(s.symbols, k, hole);
		if (words <= 0) break;
		if (words > bank_words) abort();
		if (k) count += hole;
		for (int i = 0; i < words; i++, count++) dac[count][0] = (float)((int32_t)(bank[k][i] << 22) >> 22) / 140, dac[count][1] = (float)((int32_t)(bank[k][i] << 12) >> 22) / 140;
	}
	enum { half = 60 };	/* DAC words */
	const double phase = tau * rand() / RAND_MAX;
	for (int i = 0; i < n; i++) {
		const double t = ((double)i / rate - w->delay_us * 1e-6) * (1 + w->ppm * 1e-6) * 40e6;
		if (t < -half || t > count + half) continue;
		double re = 0, im = 0;
		for (int j = (int)ceil(t - half); j < t + half; j++)
			if (j >= 0 && j < count) { const double f = filter(t - j, half, 1.4 / 40); re += f * dac[j][0], im += f * dac[j][1]; }
		const double a = phase + tau * w->hz * i / rate, c = cos(a), d = sin(a);
		iq[2 * i] += (float)(re * c - im * d), iq[2 * i + 1] += (float)(re * d + im * c);
	}
	return count;
}

OUT struct wire_heard wire_hear(const struct wire *w, const float *iq, int n, uint32_t network)
{
	enum { half = 16 };
	const int count = (int)(n / rate * 16e6);
	uint32_t *words = malloc(4 * (size_t)count);
	const float s = w->rms * sqrtf((float)(16e6 / (56 * 27e3)) * powf(10, -w->snr / 10) / 2);
	const double phase = tau * rand() / RAND_MAX;
	for (int i = 0; i < count; i++) {
		const double t = ((double)i / 16e6 * (1 + w->ppm * 1e-6) - w->delay_us * 1e-6) * rate;
		double re = 0, im = 0;
		for (int j = (int)ceil(t - half); j < t + half; j++)
			if (j >= 0 && j < n) { const double f = filter(t - j, half, 0.36); re += f * iq[2 * j], im += f * iq[2 * j + 1]; }
		const double a = phase + tau * w->hz * i / 16e6, c = cos(a), d = sin(a);
		int x = (int)lrint((re * c - im * d) * w->rms + s * gauss() + w->dc), y = (int)lrint((re * d + im * c) * w->rms + s * gauss() - w->dc * 0.7);
		x = x > 511 ? 511 : x < -512 ? -512 : x, y = y > 511 ? 511 : y < -512 ? -512 : y;
		words[i] = ((uint32_t)x & 0x3ffU) << 10 | ((uint32_t)y & 0x3ffU);
	}
	struct wire_heard r = {0};
	struct dect_heard h = {.words = words, .count = count};
	dect_init();
	if (dect_find(&h, 0, count, work)) {
		r.found = 1, r.start_us = h.start / 16, r.hz = h.hz;
		if (dect_control(&h, work, room)) {
			r.found |= 2, r.type = h.type, memcpy(r.control, h.control, 10);
			r.bytes = dect_block(&h, network, r.block, work, room);
			if (r.bytes) r.found |= 4;
			r.snr = h.snr;
		}
	}
	free(words);
	return r;
}

/* The MAC's packets (dect_mac.c) by themselves. */
static struct dect_mac mac_of(bool fixed)
{
	struct dect_mac m = {.fixed = fixed, .network = 0x12345678, .device = fixed ? 0x11223344 : 0x55667788, .id = fixed ? 0x1234 : 0x5678, .peer = fixed ? 0x55667788 : 0x11223344, .peer_id = fixed ? 0x5678 : 0x1234, .power = 10, .mcs = 1, .now = 1,
			     .linked = true, .sfn = 77, .beacon_every = 10, .rach = {.start = 4, .length = 6, .every = 2, .from = 1, .window = 16, .half = true, .cw_min = 8, .cw_max = 256}, .new_out = true, .answer = 2, .cqi = 3, .sn_out = 0x234, .share = {28, 2, 32, 2, 2, 78}, .waiting = 11, .sink = 0x11223344, .sequence = 9};
	memcpy(m.out, "hello there", 11);
	return m;
}
OUT int wire_mac_make(int what, uint8_t *control, uint8_t *block)
{
	struct dect_mac m = mac_of(what == DECT_BEACON || what == DECT_RESPONSE || what == DECT_REFUSED);
	return dect_mac_make(&m, what, control, block);
}
OUT bool wire_mac_answered(const uint8_t *control)
{
	struct dect_mac m = mac_of(false);
	m.on_way = true, m.part = 11;
	dect_mac_answer(&m, control, true);
	return !m.waiting;
}
static uint8_t text[128];
static void take(void *user, const uint8_t *data, int size, bool routed) { (void)routed, memcpy(user, data, (size_t)size); }
/* One side with keys, for secure_test.py; NULL: without. count: where its counter begins. */
static void keep(struct dect_mac *m) { (void)m; }
OUT struct dect_mac *wire_side(bool fixed, const uint8_t *keys, uint32_t kept)
{
	struct dect_mac *const m = malloc(sizeof(*m));
	*m = mac_of(fixed), m->in = take, m->user = text;
	if (keys) dect_mac_secure(m, keys, kept, keep);
	return m;
}
OUT void wire_side_search(struct dect_mac *m) { m->peer = 0, m->linked = false; }	/* as dect_link_portable() begins */
OUT uint32_t wire_side_kept(const struct dect_mac *m) { return m->kept; }
/* Data: the next piece, or with `again` the last one once more. */
OUT int wire_side_make(struct dect_mac *m, int what, bool again, uint8_t *control, uint8_t *block)
{
	if (!again && m->on_way) m->new_out = !m->new_out, m->sn_out = (m->sn_out + 1) & 0x3ff;	/* not confirmed: given up */
	if (!again) m->on_way = m->held = false, m->through = 0, m->now = 1, m->waiting = 11, memcpy(m->out, "hello there", 11);
	return dect_mac_make(m, what, control, block);
}
OUT int wire_side_hear(struct dect_mac *m, int type, const uint8_t *control, uint8_t *block, int size, char *said)
{
	memset(text, 0, sizeof(text));
	if (type == 2) dect_mac_answer(m, control, true);
	const int what = dect_mac_heard(m, type, control, block, size);
	return strcpy(said, (const char *)text), what;
}
OUT int wire_mac_heard(bool fixed, int type, const uint8_t *control, const uint8_t *sent, int size, int v[12], char *said)
{
	uint8_t block[DECT_BYTES];
	memcpy(block, sent, (size_t)size);
	struct dect_mac m = mac_of(fixed);
	m.rach.start = m.rach.length = m.rach.every = m.rach.from = m.share.down = m.share.up = m.share.every = 0, m.in = take, m.user = text;
	memset(text, 0, sizeof(text));
	const int what = dect_mac_heard(&m, type, control, block, size);
	const int all[12] = {m.sfn, m.beacon_every, m.rach.start, m.rach.length, m.rach.every, m.rach.window, m.rach.half, m.share.down, m.share.down_length, m.share.up, m.share.up_length, m.share.every};
	memcpy(v, all, sizeof(all)), strcpy(said, (const char *)text);
	return what;
}
