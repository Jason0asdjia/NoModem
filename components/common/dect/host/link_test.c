/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Both sides of a link in simulated time: two threads with clocks and carriers of their own, the words that go to one DAC come back from the other's converter.
 * link_test <seconds> [crystal difference, ppm] [its drift, ppm a minute] [SNR dB] [chip time, %] [second from which nothing passes for 4 s] [MCS]
 * [% of the packets spoiled on the way to the fixed side] [the same to the portable one]
 * [dB of the copy at 7/5 of the frequency that the fixed side hears]: what reading and building takes on the chip is charged.
 * WARM=<ppm a minute>: the fixed side's crystal goes away, too, and it is told so every second (board_xtal_watch()). */
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../esp_sdr/src/esp_sdr_pll.h"
#include "dect_link.h"

#ifndef ROUNDS
#define ROUNDS 6	/* dect_hear.c */
#endif
enum { words_most = 16384, kept = 64 };
static const double tau = 6.283185307179586;
static int mcs = 4, spoiled[2];
static double copy;	/* its part of the signal */
static uint32_t bytes[2];
static double fc = 1890.432e6, snr = 25, cost = 1, drift, warm, wander, until, cut = 1e9;	/* s; wander: the beacons beside their true times */
struct side { double now /* true time */, rest /* of a cycle */, ppm, corr, left, phase; uint64_t cycles; uint32_t bank[3][words_most], capture[words_most]; struct dect_link l; bool warm[8], other; uint32_t good, wrong, next, due; };
static struct side side[2];
static _Thread_local struct side *me;
static struct sent { int by, count, dice; double from, hz, lo; float *iq; } sent[kept];
static unsigned sends;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t moved = PTHREAD_COND_INITIALIZER;

static double off(const struct side *s, double t) { return s == side ? warm * t / 60 * 1e-6 : (s->ppm + drift * t / 60) * 1e-6; }	/* the portable side's crystal runs high by this */
static double lo(const struct side *s, double t) { return fc * (off(s, t) - s->corr) + s->left; }	/* its LO above the channel, Hz */
static void go(double t) { pthread_mutex_lock(&lock); if (t > me->now) me->rest += (t - me->now) * 240e6 * (1 + off(me, t)), me->cycles += (uint64_t)me->rest, me->rest -= floor(me->rest), me->now = t; pthread_cond_broadcast(&moved); pthread_mutex_unlock(&lock); }
static double true_time(uint64_t cycles) { return me->now + ((double)(int64_t)(cycles - me->cycles) - me->rest) / (240e6 * (1 + off(me, me->now))); }
/* The first use of a path, with nothing of it in the cache: 5 times as long. */
static void spend(int path, double us);
/* The PLL has steps: what they leave, by the driver's own arithmetic. */
static double plan(int32_t ppb) { uint32_t pll; int32_t khz; return esp_sdr_pll_plan(1890, 432, ppb, &pll, &khz); }
int dect_air_tune(int32_t ppb, float *residual_hz) { go(me->now + 4.5e-3), me->corr = ppb * 1e-9, *residual_hz = (float)(me->left = plan(ppb)); return 0; }
static void spend(int path, double us)
{
	if (me->other) return;	/* on the second core */
	go(me->now + us * 1e-6 * cost * (me->warm[path] ? 1 : 5)), me->warm[path] = true;
}
int __wrap_sdr_phy_worker_start(void) { return 0; }
bool __wrap_sdr_phy_worker_submit_if_idle(void (*fn)(void *), void *arg) { me->other = true, fn(arg), me->other = false; return true; }
void __wrap_sdr_phy_worker_join(void) { }
uint32_t esp_random(void) { return (uint32_t)rand() ^ (uint32_t)rand() << 15; }
uint64_t dect_air_now(void) { return me->cycles; }
uint32_t *dect_air_bank(int k) { return me->bank[k]; }
/* It wakes a little late, as the chip does. */
void dect_air_wait(uint64_t until_cycles) { if ((int64_t)(until_cycles - me->cycles) > 0) go(true_time(until_cycles) + 2e-6); }

int dect_air_send(int bank, int count, uint64_t at)
{
	const double t = true_time(at);
	if (t < me->now + 60e-6) return -ETIME;
	go(t - 150e-6), spend(0, 36);	/* the turn */
	static double first;
	if (me == side && bank == 2) first = first ? first : t, wander = fmax(wander, fabs(remainder(t - first, 0.1)));
	if (t < me->now + 10e-6) return -ETIME;
	struct sent s = {.by = (int)(me - side), .lo = lo(me, t), .count = count, .dice = rand() % 100, .from = t, .hz = lo(me, t), .iq = malloc(8 * (size_t)count)};
	for (int i = 0; i < count; i++) s.iq[2 * i] = (float)((int32_t)(me->bank[bank][i] << 22) >> 22), s.iq[2 * i + 1] = (float)((int32_t)(me->bank[bank][i] << 12) >> 22);
	pthread_mutex_lock(&lock);
	free(sent[sends % kept].iq);
	sent[sends++ % kept] = s;
	pthread_mutex_unlock(&lock);
	go(t + count / 40e6 + 40e-6);
	return 0;
}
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
	static _Thread_local float sum[words_most][2];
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

/* The chip's times as measured there, for 2 subslots; a search that finds nothing is a guess. */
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
	spend(3, (410 + 106 * h->shape.mcs) * h->shape.subslots + (size ? 0 : (ROUNDS - 2) * 3.6 * dect_bytes(h->shape)));
	return size;
}
void __real_dect_send_symbol(const struct dect_send *, int, uint32_t *const [3], int, int16_t *);
void __wrap_dect_send_symbol(const struct dect_send *s, int l, uint32_t *const b[3], int h, int16_t *r) { if (!l) spend(4, 260 + 135 * s->mcs); spend(5, 190); __real_dect_send_symbol(s, l, b, h, r); }

static void in(void *user, const uint8_t *data, int size)
{
	struct side *const s = user;
	uint32_t n = 0;
	bool good = size >= 5;
	if (good) memcpy(&n, data, 4);
	for (int i = 4; good && i < size; i++) good = data[i] == (uint8_t)(n * 7 + (uint32_t)i);
	if (n != s->due) printf("piece %u, %u was due\n", n, s->due), good = false;	/* all of them, once, in order */
	s->due = n + 1, bytes[s - side] += (uint32_t)size;
	good ? s->good++ : s->wrong++;
}
static void poll(struct dect_link *l)
{
	struct side *const s = me;
	if (s->now > until) l->stop = true;
	const double by_now = off(s, s->now) * 1e9;
	if (s == side && fabs(by_now - l->wanted) >= 100) l->wanted = (int32_t)by_now;
	if (!l->mac.linked || l->mac.waiting) return;
	const uint32_t n = s->next++;
	const int size = n % 50 ? dect_mac_room(&l->mac) : 200;	/* now and then one for many packets */
	memcpy(l->mac.out, &n, 4);
	for (int i = 4; i < size; i++) l->mac.out[i] = (uint8_t)(n * 7 + (uint32_t)i);
	l->mac.waiting = (uint16_t)size;
}
static void *run(void *arg)
{
	me = arg;
	struct dect_link *const l = &me->l;
	l->work = aligned_alloc(64, (DECT_WORK + 63) & ~63), l->room = aligned_alloc(64, (4 * DECT_ROOM + 63) & ~63);
	l->khz = 1890432, l->residual_hz = (float)(me->left = plan(0)), l->poll = poll, l->mac.mcs = (uint8_t)mcs, l->mac.power = 10, l->mac.in = in, l->mac.user = me;
	l->mac.device = me == side ? 0x11223344 : 0x55667788, l->mac.id = me == side ? 0x1234 : 0x5678;
	if (me == side) l->mac.network = 0x12345678, dect_link_fixed(l);
	else while (!l->stop) (void)dect_link_portable(l, 10);
	go(1e9);
	return NULL;
}
int main(int c, char **v)
{
	until = c > 1 ? atof(v[1]) : 10;
	side[1].ppm = c > 2 ? atof(v[2]) : 5, drift = c > 3 ? atof(v[3]) : 0, snr = c > 4 ? atof(v[4]) : 25, cost = c > 5 ? atof(v[5]) / 100 : 1, cut = c > 6 ? atof(v[6]) : 1e9;
	if (c > 7) mcs = atoi(v[7]);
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
		const uint32_t breaks = cut < until;
		bad |= side[i].wrong || (i && l->n.links != 1 + breaks) || l->n.drops != breaks || side[i].good + 2 < side[1 - i].l.mac.n.done || l->mac.n.heard < (uint32_t)((copy ? 25 : spoiled[i] ? 25 : 44) * (100 - spoiled[i]) / 100. * (100 - spoiled[1 - i] / 4.) / 100 * (until - 2 - 8 * breaks)) || l->mac.n.beacons < (uint32_t)(i ? 9 * (until - 3 - 8 * breaks) : 9 * until);
	}
	printf("beacons at most %.1f us beside their time\n", 1e6 * wander), bad |= wander > 5e-6;
	puts(bad ? "FAIL" : "PASS");
	return bad;
}
