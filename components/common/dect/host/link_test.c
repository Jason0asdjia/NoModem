/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Both sides of a link in simulated time: two threads with clocks and carriers of their own, the words that go to one DAC come back from the other's converter.
 * link_test <seconds> [crystal difference, ppm] [its drift, ppm a minute] [SNR dB] [chip time, %] [second from which nothing passes for 4 s] [MCS]
 * [% of the packets spoiled on the way to the fixed side] [the same to the portable one]
 * [dB of the copy at 7/5 of the frequency that the fixed side hears]: what reading and building takes on the chip is charged.
 * IP=1: IPv6 packets of 40 to 1,280 bytes each way (dect_ip.h), after the portable side has asked for its address; RELEASE=2: as if the portable side had said so.
 * SECURE=1: both sides have the same keys; 2: other ones; 3: the fixed side none; 4: the portable side none: no link then. RESTART=<s>: at that time both boards restart, with
 * the same numbers and nothing left but the stored counter. Always: no counter block comes twice with something else.
 * LOUD=1: 4 subslots before each answer to a request comes a copy of the beacon, louder than the answer: no answer may be lost.
 * WARM=<ppm a minute>: the fixed side's crystal goes away, too, and it is told so every second (board_xtal_watch()). */
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../esp_sdr/src/esp_sdr_pll.h"
#include "dect_ip.h"
#include "dect_link.h"
#include "s3_lte_sec.h"

#ifndef ROUNDS
#define ROUNDS 6	/* dect_hear.c */
#endif
enum { words_most = 16384, kept = 64 };
static const double tau = 6.283185307179586;
static int mcs = 4, spoiled[2];
static bool with_ip;
static double copy;	/* its part of the signal */
static uint32_t bytes[2];
static int secure;
static double restart = 1e9, first /* beacon */, fc = 1890.432e6, snr = 25, cost = 1, drift, warm, wander, until, cut = 1e9;	/* s; wander: the beacons beside their true times */
struct side { double now /* true time */, rest /* of a cycle */, ppm, corr, left, phase; uint64_t cycles; uint32_t bank[3][words_most], capture[ESP_SDR_RX_SPAN_MAX]; struct dect_link l; struct dect_ip ip; double online; bool warm[8], other, restarted; uint32_t kept; uint32_t good, wrong, next, due; };
static struct side side[2];
static _Thread_local struct side *me;
static bool loud;
static struct sent { bool beacon; int by, count, dice; double from, hz, lo; float *iq; } sent[kept];
static unsigned sends;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t moved = PTHREAD_COND_INITIALIZER;

static double off(const struct side *s, double t) { return s == side ? warm * t / 60 * 1e-6 : (s->ppm + drift * t / 60) * 1e-6; }	/* the portable side's crystal runs high by this */
static double lo(const struct side *s, double t) { return fc * (off(s, t) - s->corr) + s->left; }	/* its LO above the channel, Hz */
static void go(double t) { pthread_mutex_lock(&lock); if (t > me->now) me->rest += (t - me->now) * 240e6 * (1 + off(me, t)), me->cycles += (uint64_t)me->rest, me->rest -= floor(me->rest), me->now = t; pthread_cond_broadcast(&moved); pthread_mutex_unlock(&lock); }
static double true_time(uint64_t cycles) { return me->now + ((double)(int64_t)(cycles - me->cycles) - me->rest) / (240e6 * (1 + off(me, me->now))); }
/* The first use of a path, with nothing of it in the cache: twice as long (the first answer to a request came 33 to 39 subslots behind it on boards, later ones 31). */
static void spend(int path, double us);
/* The PLL has steps: what they leave, by the driver's own arithmetic. */
static double plan(int32_t ppb) { uint32_t pll; int32_t khz; return esp_sdr_pll_plan(1890, 432, ppb, &pll, &khz); }
int dect_air_tune(int32_t ppb, float *residual_hz) { go(me->now + 4.5e-3), me->corr = ppb * 1e-9, *residual_hz = (float)(me->left = plan(ppb)); return 0; }
static void spend(int path, double us)
{
	if (me->other) return;	/* on the second core */
	go(me->now + us * 1e-6 * cost * (me->warm[path] ? 1 : 2)), me->warm[path] = true;
}
int __wrap_sdr_phy_worker_start(void) { return 0; }
bool __wrap_sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg) { me->other = true, fn(arg), me->other = false; return true; }
void __wrap_sdr_phy_worker_join(void) { }
uint32_t esp_random(void) { return (uint32_t)rand() ^ (uint32_t)rand() << 15; }
uint64_t dect_air_now(void) { return me->cycles; }
uint32_t *dect_air_bank(int k) { return me->bank[k]; }
/* It wakes a little late, as the chip does. */
void dect_air_wait(uint64_t until_cycles) { if ((int64_t)(until_cycles - me->cycles) > 0) go(true_time(until_cycles) + 2e-6); }

int dect_air_send(int bank, int words, int tail, uint64_t at)
{
	const int count = words + (tail ? DECT_AIR_HOLE + tail : 0);
	const double t = true_time(at);
	if (t < me->now + 60e-6) return -ETIME;
	go(t - 150e-6), spend(0, 36);	/* the turn */
	if (me == side && bank == 2) first = first ? first : t, wander = fmax(wander, fabs(remainder(t - first, 0.1)));
	if (t < me->now + 10e-6) return -ETIME;
	struct sent s = {.beacon = me == side && bank == 2, .by = (int)(me - side), .lo = lo(me, t), .count = count, .dice = rand() % 100, .from = t, .hz = lo(me, t), .iq = malloc(8 * (size_t)count)};
	for (int i = 0; i < count; i++) {	/* both banks, with the hole between them */
		const uint32_t w = i < words ? me->bank[bank][i] : i < words + DECT_AIR_HOLE ? 0 : me->bank[bank + 1][i - words - DECT_AIR_HOLE];
		s.iq[2 * i] = (float)((int32_t)(w << 22) >> 22), s.iq[2 * i + 1] = (float)((int32_t)(w << 12) >> 22);
	}
	pthread_mutex_lock(&lock);
	free(sent[sends % kept].iq);
	sent[sends++ % kept] = s;
	/* (nobody has captured that time yet: a capture waits until this side is beyond its end) */
	const struct sent *beacon = NULL;
	for (int k = 0; k < kept; k++) if (sent[k].iq && !sent[k].by && sent[k].beacon) beacon = &sent[k];
	if (loud && beacon && me == side && bank == 1 && !side[1].l.mac.linked) {
		struct sent copy = *beacon;
		copy.iq = malloc(8 * (size_t)copy.count), copy.from = t - 4 * 0.01 / 48, copy.beacon = false, copy.dice = 100;
		for (int i = 0; i < 2 * copy.count; i++) copy.iq[i] = 1.4f * beacon->iq[i];
		free(sent[sends % kept].iq);
		sent[sends++ % kept] = copy;
	}
	pthread_mutex_unlock(&lock);
	go(t + count / 40e6 + 40e-6);
	return 0;
}
/* What a side ciphers itself, by its counter block. */
void __real_s3_lte_ctr(const uint8_t *, uint8_t *, const uint8_t *, size_t, uint8_t *);
static unsigned repeats;
void __wrap_s3_lte_ctr(const uint8_t *key, uint8_t *counter, const uint8_t *in, size_t bytes, uint8_t *out)
{
	static _Thread_local struct { uint8_t block[16], text[256]; } *all;
	static _Thread_local unsigned n;
	const bool ours = (uint32_t)(counter[0] << 24 | counter[1] << 16 | counter[2] << 8 | counter[3]) == me->l.mac.device;
	if (!all) all = calloc(1 << 16, sizeof(*all));
	if (ours) {
		unsigned k = 0;
		while (k < n && memcmp(all[k].block, counter, 16)) k++;
		if (k == n && n < 1 << 16) memcpy(all[n].block, counter, 16), memcpy(all[n++].text, in, bytes < 256 ? bytes : 256);
		else repeats += memcmp(all[k].text, in, bytes < 256 ? bytes : 256) != 0;
	}
	__real_s3_lte_ctr(key, counter, in, bytes, out);
}
static void keep(struct dect_mac *m) { side[!m->fixed].kept = m->kept, go(me->now + 2.3e-3); }	/* flash: from the answers on boards */
static float gauss(void) { return sqrtf(-2 * logf(((float)rand() + 1) / ((float)RAND_MAX + 1))) * cosf(6.2831853f * (float)rand() / (float)RAND_MAX); }
int dect_air_hear(uint64_t at, int count, const uint32_t **words, uint64_t *first)
{
	const double t = true_time(at), end = t + count / 16e6;
	if (t < me->now) return -ETIME;
	*words = me->capture, *first = at;
	go(end);
	struct side *const you = &side[me == side];
	pthread_mutex_lock(&lock);
	while (you->now < end && you->now < until) pthread_cond_wait(&moved, &lock);	/* until nothing more can come into this capture */
	static _Thread_local float sum[ESP_SDR_RX_SPAN_MAX][2];
	memset(sum, 0, sizeof(sum));
	for (unsigned k = 0; k < kept; k++) {
		const struct sent *const s = &sent[k];
		if (!s->iq || &side[s->by] == me || (s->from > cut && s->from < cut + 4) || s->from > end || s->from + s->count / 40e6 < t) continue;
		const bool spoil = s->dice < spoiled[me - side];	/* its second half is noise: the control field stays */
		const double other = tau * rand() / RAND_MAX, part = me == side ? copy : 0;
		const double hz = s->hz - lo(me, t), phase = me->phase += 1.7, step = 40.0 / 16 * (1 + off(&side[s->by], t) - off(me, t));
		for (int i = 0; i < count; i++) {
			const double at_word = (t - s->from) * 40e6 + i * step - 8.3 * 40;	/* the way: 8.3 us */
			const int j = (int)floor(at_word);
			if (j < 0 || j + 1 >= s->count) continue;
			const double f = at_word - j, re = s->iq[2 * j] * (1 - f) + s->iq[2 * j + 2] * f, im = s->iq[2 * j + 1] * (1 - f) + s->iq[2 * j + 3] * f, a = phase + tau * hz * i / 16e6,
				     b = other + tau * (hz - 2.4 * (s->lo - lo(me, t))) * i / 16e6;
			if (spoil && j > s->count / 2) {
				sum[i][0] += 50 * gauss(), sum[i][1] += 50 * gauss();
				continue;
			}
			const double c = cos(a) + part * cos(b), d = sin(a) + part * sin(b);
			sum[i][0] += (float)((re * c - im * d) * 0.35), sum[i][1] += (float)((re * d + im * c) * 0.35);
		}
	}
	pthread_mutex_unlock(&lock);
	const float noise = (float)(0.35 * 140 * sqrt(16e6 / (56 * 27e3) * pow(10, -snr / 10) / 2));
	for (int i = 0; i < count; i++) {
		int x = (int)lrintf(sum[i][0] + noise * gauss() + 6), y = (int)lrintf(sum[i][1] + noise * gauss() - 4);
		x = x > 511 ? 511 : x < -512 ? -512 : x, y = y > 511 ? 511 : y < -512 ? -512 : y;
		me->capture[i] = ((uint32_t)x & 0x3ffU) << 10 | ((uint32_t)y & 0x3ffU);
	}
	return 0;
}

void dect_air_clear(void) { go(me->now + 300e-6); }
/* In runs as on the chip, where a bank ends and where the engine goes round in it. */
int dect_air_long(uint64_t at, struct esp_sdr_rx_span *all)
{
	static const uint32_t runs[] = {15360, 1024, 14336, 2048, 13312};
	const uint32_t *w;
	const int bad = dect_air_hear(at, ESP_SDR_RX_SPAN_MAX, &w, &all->t0);
	for (all->segs = all->count = 0; all->segs < 5; all->count += runs[all->segs++]) all->seg[all->segs].words = w + all->count, all->seg[all->segs].count = runs[all->segs];
	go(me->now + 450e-6);	/* a guess: the look at its level */
	return bad;
}
void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *all, size_t from, size_t count, uint32_t *to) { memcpy(to, all->seg[0].words + from, count * 4), go(me->now + 400e-6); }

/* The chip's times as measured there; the second core's part of reading is taken off by count, a search that finds nothing is a guess. */
bool __real_dect_find(struct dect_heard *, int, int, void *);
bool __wrap_dect_find(struct dect_heard *h, int from, int to, void *w) 
{
	/* One that finds nothing takes longer: from the first runs on boards, 1.8 ms and more for a third of a capture. */
	const bool found = __real_dect_find(h, from, to, w);
	spend(1, 300 + (found ? h->start - (float)from + 6000 : ((to < h->count ? to : h->count) - from) * 3.5f) * 0.12);
	return found;
}
int __real_dect_control(struct dect_heard *, void *, int16_t *);
int __wrap_dect_control(struct dect_heard *h, void *w, int16_t *r) { spend(2, 980); return __real_dect_control(h, w, r); }
int __real_dect_block(struct dect_heard *, uint32_t, uint8_t *, void *, int16_t *);
int __wrap_dect_block(struct dect_heard *h, uint32_t n, uint8_t *o, void *w, int16_t *r)
{
	/* A block that cannot be read costs all rounds of the decoder, a good one two or three: 0.45 us a bit and round, from the times of the self-test. */
	const int size = __real_dect_block(h, n, o, w, r);
	spend(3, 374 + 287 * (h->shape.subslots - 2) + (8.5 + (size ? 0 : (ROUNDS - 2) * 3.6)) * dect_bytes(h->shape));
	return size;
}
void __real_dect_send_symbol(const struct dect_send *, int, uint32_t *const [3], int, int16_t *);
void __wrap_dect_send_symbol(const struct dect_send *s, int l, uint32_t *const b[3], int h, int16_t *r) { if (!l) spend(4, 170 + 5.8 * dect_bytes((struct dect_shape){(uint8_t)((s->symbols + 1) / 5), s->mcs})); spend(5, 190); __real_dect_send_symbol(s, l, b, h, r); }

/* IPv6: the number, then a pattern, behind a header with both addresses. */
static int next(void *user, uint8_t *to)
{
	struct side *const s = user;
	const uint32_t n = s->next++;
	const int size = n % 5 == 0 ? 1280 : 44 + (int)(n * 37 % 900);
	memset(to, 0, 40);
	to[0] = 0x60, to[4] = (uint8_t)((size - 40) >> 8), to[5] = (uint8_t)(size - 40), to[6] = 59, to[7] = 64;
	memcpy(to + 8, s == side ? s->ip.dns : s->ip.address, 16), memcpy(to + 24, s == side ? side[1].ip.address : s->ip.dns, 16);
	memcpy(to + 40, &n, 4);
	for (int i = 44; i < size; i++) to[i] = (uint8_t)(n * 7 + (uint32_t)i);
	return size;
}
static void got(void *user, const uint8_t *p, int size)
{
	struct side *const s = user;
	uint32_t n;
	memcpy(&n, p + 40, 4);
	bool good = (n == s->due || s->due == ~0U) && !memcmp(p + 24, s->ip.address, 16);
	for (int i = 44; good && i < size; i++) good = p[i] == (uint8_t)(n * 7 + (uint32_t)i);
	if (!good) printf("packet %u of %d bytes, %u was due\n", n, size, s->due);
	s->due = n + 1, bytes[s - side] += (uint32_t)size, good ? s->good++ : s->wrong++;
}
static void in(void *user, const uint8_t *data, int size, bool routed)
{
	if (routed) return dect_ip_in(&((struct side *)user)->ip, &((struct side *)user)->l.mac, data, size);
	int endpoint;
	data = dect_cvg_get(data, &size, &endpoint);
	struct side *const s = user;
	uint32_t n = 0;
	bool good = data && size >= 5 && endpoint == (size > 1000 ? DECT_EP_IPV6 : 0);
	if (good) memcpy(&n, data, 4);
	for (int i = 4; good && i < size; i++) good = data[i] == (uint8_t)(n * 7 + (uint32_t)i);
	if (n != s->due) printf("piece %u, %u was due\n", n, s->due), good = false;	/* all of them, once, in order */
	s->due = n + 1, bytes[s - side] += (uint32_t)size;
	good ? s->good++ : s->wrong++;
}
static void poll(struct dect_link *l)
{
	struct side *const s = me;
	if (s->now > until || (!s->restarted && s->now > restart)) l->stop = true;
	const double by_now = off(s, s->now) * 1e9;
	if (s == side && fabs(by_now - l->wanted) >= 100) l->wanted = (int32_t)by_now;
	if (with_ip) {
		if (getenv("RELEASE")) l->mac.release = (uint8_t)atoi(getenv("RELEASE"));
		dect_ip_out(&s->ip, &l->mac, l->frame);
		if (s->ip.fresh) {
			static const uint8_t due[16] = {0xfd, 1, 2, 3, 4, 5, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
			if (memcmp(s->ip.address, due, 16) || memcmp(s->ip.dns, side[0].ip.address, 16)) s->wrong++, puts("another address or name server");
			s->ip.fresh = false, s->online = s->now;
		}
		return;
	}
	if (!l->mac.linked || l->mac.waiting) return;
	static _Thread_local uint16_t number;
	const uint32_t n = s->next++;
	const bool large = n % 50 == 0;	/* as large as an IPv6 packet may be, in many packets */
	uint8_t *const to = l->mac.out + dect_cvg_put(l->mac.out, large ? DECT_EP_IPV6 : 0, &number);
	const int size = large ? 1280 : dect_mac_room(&l->mac) - 1;
	memcpy(to, &n, 4);
	for (int i = 4; i < size; i++) to[i] = (uint8_t)(n * 7 + (uint32_t)i);
	l->mac.waiting = (uint16_t)(to - l->mac.out + size);
}
static void *run(void *arg)
{
	me = arg;
	struct dect_link *const l = &me->l;
	l->work = aligned_alloc(64, (DECT_WORK + 63) & ~63), l->room = aligned_alloc(64, (4 * DECT_ROOM + 63) & ~63);
	l->khz = 1890432, l->residual_hz = (float)(me->left = plan(0)), l->poll = poll, l->mac.mcs = (uint8_t)mcs, l->mac.power = 10, l->mac.in = in, l->mac.user = me;
	l->mac.device = me == side ? 0x11223344 : 0x55667788, l->mac.id = me == side ? 0x1234 : 0x5678;
	static const uint8_t keys[2][32] = {{1, 2, 3, [16] = 4, 5, 6}, {1, 2, 3, [16] = 4, 5, 7}};
	me->kept = me == side ? 70000 : 5;
once_more:
	if (secure && secure != (me == side ? 3 : 4)) dect_mac_secure(&l->mac, keys[secure == 2 && me != side], me->kept, keep);
	me->ip = (struct dect_ip){.next = next, .got = got, .user = me};
	if (with_ip && me == side) dect_ip_give(&me->ip, &l->mac, (const uint8_t[]){0xfd, 1, 2, 3, 4, 5, 0, 0}, 9);
	if (me == side) l->mac.network = 0x12345678, dect_link_fixed(l);
	else while (!l->stop) (void)dect_link_portable(l, 10);
	if (me->now < until) {
		const struct dect_mac was = l->mac;
		l->mac = (struct dect_mac){.mcs = was.mcs, .power = was.power, .in = in, .user = me, .device = was.device, .id = was.id, .n = was.n};
		if (me == side) first = 0;
		me->restarted = true, l->stop = false, me->due = ~0U /* one may be lost */, go(me->now + (me == side ? 0.5 : 0.8));
		goto once_more;
	}
	go(1e9);
	return NULL;
}
int main(int c, char **v)
{
	until = c > 1 ? atof(v[1]) : 10;
	side[1].ppm = c > 2 ? atof(v[2]) : 5, drift = c > 3 ? atof(v[3]) : 0, snr = c > 4 ? atof(v[4]) : 25, cost = c > 5 ? atof(v[5]) / 100 : 1, cut = c > 6 ? atof(v[6]) : 1e9;
	if (c > 7) mcs = atoi(v[7]);
	with_ip = getenv("IP") != NULL;
	loud = getenv("LOUD") != NULL;
	if (getenv("SECURE")) secure = atoi(getenv("SECURE"));
	if (getenv("RESTART")) restart = atof(getenv("RESTART"));
	if (getenv("WARM")) warm = atof(getenv("WARM"));
	for (int i = 0; i < 2 && c > 8 + i; i++) spoiled[i] = atoi(v[8 + i]);
	if (c > 10) copy = pow(10, atof(v[10]) / 20);
	side[1].now = 0.0123, side[1].cycles = 987654321;
	if (getenv("SEED")) srand((unsigned)atoi(getenv("SEED")));
	dect_init();
	pthread_t t[2];
	for (int i = 0; i < 2; i++) pthread_create(&t[i], NULL, run, &side[i]);
	for (int i = 0; i < 2; i++) pthread_join(t[i], NULL);
	int bad = 0;
	for (int i = 0; i < 2; i++) {
		const struct dect_link *const l = &side[i].l;
		printf("%s: pieces sent %u, repeated %u, confirmed %u, heard %u, twice %u, not read %u, right %u, wrong %u; beacons %u, missed %u; sent %u, late %u, busy %u, requests %u, links %u, lost links %u, retunes %u; MCS %d; start %.2f us off, carrier %.0f Hz, SNR %.1f; %u bytes a second\n", i ? "portable" : "fixed   ", l->mac.n.sent, l->mac.n.again,
		       l->mac.n.done, l->mac.n.heard, l->mac.n.twice, l->mac.n.unread, side[i].good, side[i].wrong, l->mac.n.beacons, l->n.missed, l->n.sent, l->n.late, l->n.busy, l->n.tries, l->n.links, l->n.drops, l->n.tunes, l->mac.now, l->late_us, l->hz, l->snr, (unsigned)(bytes[i] / until));
		const uint32_t breaks = (cut < until) + (restart < until);
		static const int most[] = {1000, 2900, 4500, 6000, 8800};	/* bytes a second at each MCS */
		const double rate = copy ? 500 : spoiled[i] ? 700 : (cost > 1.05 ? 0.3 : 0.75) * most[mcs];	/* with room: no two runs are the same */
		bad |= side[i].wrong || (i && l->n.links != 1 + breaks) || (restart > until && l->n.drops != breaks) || side[i].good + 2 < side[1 - i].l.mac.n.done || bytes[i] < rate * (100 - spoiled[i]) / 100. * (100 - spoiled[1 - i] / 4.) / 100 * (until - 5 - 9 * breaks) || l->mac.n.beacons + 1 <= (i ? 9 * (until - 1 - fmax(4, breaks ? 0 : side[1].online) - 8 * breaks) * (97 - spoiled[1]) / 100 : 9 * until);
	}
	printf("beacons at most %.1f us beside their time\n", 1e6 * wander), bad |= wander > 5e-6;
	if (with_ip) printf("IPv6 after %.1f s\n", side[1].online), bad |= !side[1].online || !side[0].good || !side[1].good;
	if (secure > 1) bad = side[0].l.n.links || side[1].l.n.links || side[0].good || side[1].good;
	if (secure) printf("security: %u and %u packets not genuine; counters used twice: %u\n", side[0].l.mac.n.foreign, side[1].l.mac.n.foreign, repeats), bad |= repeats > 0;
	if (loud) bad = side[1].l.n.links != 1 || side[0].l.n.links > 1;
	puts(bad ? "FAIL" : "PASS");
	return bad;
}
