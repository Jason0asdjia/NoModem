/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The phone behind lte_netif for minutes (nr_hold.c, nr_connect.c, nr_air.c as they are) with the cell's core (nr_core.c), on a clock that only moves by what
 * they do. Made up: the signals (a slot is heard or lost), the search, the access, and the cell's loop, which does one thing at a time as nr_gnb.c. What is
 * tried: rest and page, texts, packets, a cell that goes away, forgets, refuses, a crystal that warms up and cools down. Card: TS 35.208 test set 3, network 001-01. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdr_os.h"

static uint64_t now = 1000000;
uint64_t sdr_cycles64(void) { return now += 240; }
uint32_t sdr_cycles32(void) { return (uint32_t)sdr_cycles64(); }
static int64_t sdr_uptime_ms(void) { return (int64_t)(now / 240000); }
static void sdr_sleep_us(uint32_t us) { now += 240ull * us; }
static void sdr_sleep_ms(uint32_t n) { now += 240000ull * n + 120000; }
static void sdr_random_fill(void *p, size_t n) { for (uint8_t *b = p; n--;) *b++ = (uint8_t)(rand() >> 7); }
#define sdr_us_to_cycles(us) (240U * (us))
#define uxTaskGetStackHighWaterMark(t) 0
static bool verbose;
#define sdr_console_printf(...) (verbose ? printf(__VA_ARGS__) : 0)
#include "../nr_connect.c"
#include "../nr_air.c"
#include "../nr_hold.c"
#include "nr_core.h"
#include "nr_gnb.h"

static int bad;
static void check(bool ok, const char *what) { printf("  %-112s %s\n", what, ok ? "ok" : "FAIL"), bad += !ok; }

/* The cell: one connection, a block or an order at a time, 13 slots each: a phone that listens in every second one hears it in the end. */
static struct nr_gnb gnb;
static struct tower_net net;
static struct nr_sub subs[1];
static struct nr_box boxes[1];
static struct nr_core core;
static struct { bool off, live, asked, got /* the last order's block */, ndi_down, ndi_up; int loss, slot, free, copies, bytes, k1, order; enum { NONE, BLOCK, ORDER } sent; uint16_t rnti; uint8_t block[256]; } cell;
static int accesses, pages, texts, tpc_up = 1;
static char came[164];
static const uint64_t cell_t0 = 777777;

/* The board's crystal is so much too fast (ppb): from 0 to `swing` and back, 1 ppm in 20 s. Its cycles as the cell's: */
static double swing, warm_from, hot, real = 1000000, corr;	/* hot: always so much more; corr: what the radio was told */
static uint64_t seen_at = 1000000;
static double fast(void)
{
	const double way = fabs(swing), at = fmod((real / 240e6 - warm_from) * 50, 2 * way + 1);
	return hot + copysign(at < way ? at : fmax(0, 2 * way - at), swing);
}
static double real_at(uint64_t cycles)
{
	for (uint64_t step; seen_at < now; seen_at += step) step = now - seen_at < 24000000 ? now - seen_at : 24000000, real += (double)step * (1 - fast() * 1e-9);
	return real + (double)(int64_t)(cycles - seen_at) * (1 - fast() * 1e-9);
}
static int slot_of(uint64_t cycles) { return (int)((real_at(cycles) + 24000 - (double)cell_t0) / 240000); }
static double off_ppb(void) { return corr - fast(); }	/* the cell's frequencies against the radio's */
static double worst_ppb, worst_us;	/* what was sent: its frequency, its time */
static void sent_with(double ppb, uint64_t cycles, int slot)
{
	worst_ppb = fmax(worst_ppb, fabs(ppb - off_ppb())), worst_us = fmax(worst_us, fabs(real_at(cycles) - (double)cell_t0 - 240000.0 * slot) / 240);
}
static bool lost(void) { return cell.off || rand() % 100 < cell.loss; }
static void text_at_cell(void *context, unsigned who, const char *to, const char *what) { (void)context, (void)who, (void)to, strcpy(came, what), texts++; }

/* The cell's slots up to n; true: in n it sends for the phone. */
static bool cell_to(int n)
{
	for (; cell.slot < n; cell.slot++) {
		const uint32_t t = (uint32_t)cell.slot + 1;
		if (cell.off || !cell.live) continue;
		nr_core_tick(&core, t);
		if (!nr_core_live(&core)) cell.live = false;
		if ((int)t < cell.free || !cell.live || (int)t % 20 == nr_gnb_sib1_slot) continue;	/* that one is SIB1's */
		if (cell.sent == BLOCK && ++cell.copies < 4) {	/* no answer came */
			cell.free = (int)t + 13;
			if ((int)t == n) return cell.slot++, true;
			continue;
		}
		cell.sent = NONE;
		if (nr_core_dl(&core, cell.block, cell.bytes = 133, t) > 0) cell.sent = BLOCK, cell.ndi_down = !cell.ndi_down, cell.copies = 0;
		else if (cell.asked || nr_core_grant(&core)) cell.sent = ORDER, cell.ndi_up ^= cell.got, cell.got = false;	/* else the same block again */
		if (cell.sent == NONE) continue;
		cell.free = (int)t + 13;
		if ((int)t == n) return cell.slot++, true;
	}
	return false;
}

static float left_hz;
int nr_radio_slot(struct nr_dl_slot *s, uint16_t rnti, enum nr_kind kind, uint64_t at, int8_t *soft, struct nr_answer *ack, struct nr_run *r, uint8_t *out)
{
	const int n = slot_of(at + (uint64_t)(164 * 15.625));
	*r = (struct nr_run){.s = s, .soft = soft, .quiet = true, .held = r->held};
	if (at < now) return -ETIME;
	now = at + 240 * 200;
	/* Off by more than 32 samples or a fifth of a tone, nothing can be read. */
	const float late = (float)(((double)cell_t0 + 240000.0 * n - real_at(at + (uint64_t)(164 * 15.625))) / 15.625), left = (float)(off_ppb() * s->lo_khz * 1e-6) - s->cfo_hz;
	const bool deaf = fabsf(late) > 32 || fabsf(left) > 3000;
	const bool ours = cell_to(n) && kind == NR_TC && rnti == cell.rnti && !lost() && !deaf;
	if (kind == NR_SI && n % 20 == nr_gnb_sib1_slot && !lost() && !deaf) {
		r->found = 1, r->quiet = false, r->d.tbs = 8 * gnb.sib1_bytes;
		if (soft) memcpy(out, gnb.sib1, (size_t)gnb.sib1_bytes);
	}
	if (kind == NR_PG && n % 10 == 0 && n / 10 % 2 && !cell.off && nr_core_page(&core, (uint32_t)(n / 10 % 1024), out) == 8 && ++pages && !lost() && !deaf) r->found = 1, r->quiet = false, r->d.tbs = 64;
	if (ours && cell.sent == BLOCK) {
		r->d = (struct nr_dci){.tbs = 8 * cell.bytes, .ndi = cell.ndi_down, .k1 = 5, .cces = 8};
		memcpy(out, cell.block, (size_t)cell.bytes);
		r->found = 1, r->quiet = false, now += 240 * 1000;
		(void)ack;
	} else if (ours && cell.sent == ORDER) {
		r->d = (struct nr_dci){.uplink = true, .tpc = tpc_up, .prb = nr_gnb_orders.prb, .prbs = nr_gnb_orders.prbs, .mcs = nr_gnb_orders.mcs, .ndi = cell.ndi_up};
		r->found = 1, r->quiet = false;
	}
	if (r->found) r->late = late, left_hz = left;
	return r->found;
}
float nr_radio_offset(struct nr_run *r) { (void)r; return left_hz; }
int8_t nr_radio_soft[NR_SOFT];
struct nr_answer nr_radio_answer;
static bool request;
static int up_size;
void nr_radio_request(void) { request = true; }
int nr_radio_msg3(const struct nr_pusch *p, const uint8_t *block, int32_t lo, int32_t up, float hz, size_t counts[3]) { (void)block, (void)up, (void)counts; worst_ppb = fmax(worst_ppb, fabs(hz * 1e6 / lo - off_ppb())); return up_size = p->tbs / 8, now += 240 * 1000, 0; }
void nr_answer_for(const struct nr_air *l) { (void)l; nr_radio_answer = (struct nr_answer){.ack = true}; }
int nr_send_lo(const struct nr_air *l, const struct nr_pusch *p) { (void)p; return l->camp.up_lo_mhz; }
static int due_slot;
uint32_t nr_send_cycle(const struct nr_air *l, int n, int advance) { (void)advance; due_slot = slot_of(nr_air_cycle(l, n)), sent_with(l->off * 1e9, nr_air_cycle(l, n), due_slot); return (uint32_t)nr_air_cycle(l, n); }
int nr_send(const struct nr_air *l, int mhz, const size_t counts[3], uint32_t at)
{
	(void)l, (void)mhz, (void)counts;
	const int32_t wait = (int32_t)(at - (uint32_t)now);
	if (wait < 0) return printf("sent too late\n"), bad++, -ETIME;
	now += (uint32_t)wait + 240 * 1000;
	(void)cell_to(due_slot);
	const bool heard = !lost() && cell.live;
	uint8_t dice[16];
	sdr_random_fill(dice, sizeof(dice));
	if (up_size && heard && cell.sent == ORDER) cell.asked = false, cell.got = true, (void)nr_core_ul(&core, c.up, (size_t)up_size, (uint32_t)due_slot, dice);
	else if (request && heard) cell.asked = true;
	else if (!up_size && !request && heard && cell.sent == BLOCK) cell.sent = NONE;
	request = false, up_size = 0;
	return 0;
}
static float told_dbm;	/* the power of the last sending */
float nr_send_most(const struct nr_air *l, const struct nr_ded *d, int most) { (void)d; return fminf(8, (float)l->camp.sib.most_dbm); }
void nr_send_with(const struct nr_air *l, const struct nr_ded *d, int most, float dbm) { told_dbm = fminf(dbm, nr_send_most(l, d, most)); }
int nr_access_prepare(struct nr_air *l, int rapid) { (void)l, (void)rapid; return 0; }
void nr_access(struct nr_air *l, struct nr_access *a)
{
	struct nr_core *k;
	uint8_t msg3[7];
	now += 240000ull * 40, accesses++;
	a->step = NR_AT_PREAMBLE, a->error = 0;
	const int n = slot_of(now);
	(void)cell_to(n);
	const int next = nr_air_next(l, 0);
	sent_with(l->off * 1e9, nr_air_cycle(l, next), slot_of(nr_air_cycle(l, next)));
	if (lost() || a->fill(a->context, msg3, 7) != 7) return;
	const int what = nr_core_access(&core, 1, msg3, 7, (uint16_t)(0x4601 + accesses), (uint32_t)n, &k);
	a->step = NR_AT_MSG3;
	if (what == NR_MSG3_CRNTI) cell.asked = true;
	if (what != NR_MSG3_REQUEST || a->connected) return;
	a->rar = (struct nr_rar){.tc_rnti = 0x4601 + accesses};
	a->bytes = nr_core_msg4(k, NULL, 0), a->dci.ndi = true;
	(void)nr_core_msg4(k, a->block, (size_t)a->bytes);
	cell.live = true, cell.sent = NONE, cell.asked = false, cell.ndi_down = true, cell.ndi_up = false, cell.got = true, cell.rnti = (uint16_t)a->rar.tc_rnti, cell.free = n + 13;
	a->step = NR_AT_ANSWER, a->ours = true;
}

const uint8_t nr_gnb_shift[nr_gnb_phones] = {6, 3, 9};
void nr_front_init(void) {}
void nr_front_level(struct nr_dl_slot *s, const uint32_t *w, int n) { (void)s, (void)w, (void)n; }
int nr_wide_words(int start) { return start; }	/* a cell of 10 MHz needs no wide look */
void nr_wide_tones(struct nr_wide *g, const uint32_t *w, int start, int16_t *room, int16_t *tones) { (void)g, (void)w, (void)start, (void)room, (void)tones; }
int nr_wide_find(const struct nr_wide *g, const int16_t *t, int pci, int slot, uint16_t rnti, const struct nr_try *k, uint8_t *m, struct nr_heard *f, float *late) { (void)g, (void)t, (void)pci, (void)slot, (void)rnti, (void)k, (void)m, (void)f, (void)late; return 0; }

/* The search. */
static struct nr_found found;
static const struct lte_ue_tower tower = {.dl_khz = NR_GNB_DL_MHZ * 1000 - 150, .pci = 0xffff}, any = {.pci = 0xffff};
static int band_scans;
static float window;	/* nr_scan.c's */
static bool barred_cell;
void nr_scan(int band, int32_t khz, bool known)
{
	now += 240000ull * (band ? 8000 : 1200) * (known ? 1 : 4), band_scans += band != 0;
	window = !known ? 51000 : khz ? 11700 : 3900;
	const int frame = slot_of(now) / 20 * 2;
	found = (struct nr_found){.khz = khz ? khz : (int32_t)tower.dl_khz, .band = 1, .u = 1, .hz = (float)(off_ppb() * tower.dl_khz * 1e-6),
				  .t_pss = now - (uint64_t)((real_at(now) - (double)cell_t0 - 2400000.0 * frame) * (1 + fast() * 1e-9)) + (uint64_t)((80 + 1096 * 2) * 15.625f),
				  .c = {.pci = gnb.pci, .mib = true, .kssb = gnb.kssb, .coreset0 = nr_gnb_coreset0, .ss0 = 6, .dmrs = 2, .sfn = frame % 1024, .signal_db = -34, .barred = barred_cell}};
}
const struct nr_found *nr_scan_found(int *n) { return *n = !cell.off && fabsf(found.hz) < window, &found; }
int scan_init(float *m) { (void)m; return 0; }
int32_t esp_sdr_fofs_khz;
uint32_t *esp_sdr_rx_ring_bank(unsigned int k) { (void)k; return NULL; }
int esp_sdr_rx_capture_at(enum esp_sdr_rate r, size_t n, struct esp_sdr_rx_burst *b, uint64_t at, uint32_t wait, uint64_t *t0) { static uint32_t w[16]; (void)r, (void)n, (void)at, (void)wait, (void)t0; *b = (struct esp_sdr_rx_burst){w, 16}; return 0; }
void esp_sdr_fastlock_reset(void) {}
void esp_sdr_fastlock_enable(int o) { (void)o; }
void esp_sdr_fastlock_set_settle(uint32_t us) { (void)us; }
int esp_sdr_set_freq(uint32_t mhz) { (void)mhz; return 0; }
int32_t esp_sdr_get_lo_residual_hz(void) { return 0; }
int32_t esp_sdr_lo_residual_at_hz(uint32_t mhz) { (void)mhz; return 0; }
int32_t esp_sdr_get_freq_corr_ppb(void) { return (int32_t)corr; }
int esp_sdr_set_freq_corr_ppb(int32_t p) { return corr = p, 0; }
int esp_sdr_init(void) { return 0; }
int esp_sdr_rx_set_gain(int g) { (void)g; return 0; }
int esp_sdr_rx_set_lpf(int l) { (void)l; return 0; }
int esp_sdr_tx_set_gain(int g) { (void)g; return 0; }
int sdr_phy_worker_start(void) { return 0; }
int board_xtal_load(int32_t *p) { *p = 0; return 0; }
static int32_t kept;	/* the frequency of the last time */
int board_value_load(const char *key, int32_t *v) { (void)key; return kept ? *v = kept, 0 : -1; }
int board_value_store(const char *key, int32_t v) { (void)key; return kept = v, 0; }
uint32_t esp_rom_crc32_le(uint32_t c0, const uint8_t *p, uint32_t n) { (void)p, (void)n; return c0; }

/* The app: a ping a second when told to, and a plan of what happens when. */
static struct { int ups, pings, answers, texts, done, good; bool pinging, full, broken; unsigned silent; uint32_t worst; int64_t sent, stop; char text[164]; void (*plan)(int second); int second; } app;
static uint16_t ones(const uint8_t *p, size_t n) { uint32_t s = 0; for (size_t i = 0; i < n; i++) s += i % 2 ? p[i] : (uint32_t)p[i] << 8; while (s >> 16) s = (s & 0xffff) + (s >> 16); return (uint16_t)~s; }
static void app_up(void *arg, const uint8_t ip[4], const uint8_t dns[4]) { (void)arg, (void)ip, (void)dns, app.ups++; }
static bool ping_due;
static size_t app_ul(void *arg, uint8_t *b, size_t n)
{
	(void)arg, (void)n;
	if (!ping_due) return 0;
	ping_due = false, app.pings++, app.sent = sdr_uptime_ms();
	memset(b, 0, 60);
	b[0] = 0x45, b[3] = 60, b[8] = 64, b[9] = 1, memcpy(b + 12, ue.ip, 4), memcpy(b + 16, ue.dns, 4), b[20] = 8, b[27] = (uint8_t)app.pings;
	uint16_t s = ones(b, 20);
	b[10] = (uint8_t)(s >> 8), b[11] = (uint8_t)(s ^ app.broken), s = ones(b + 20, 40), b[22] = (uint8_t)(s >> 8), b[23] = (uint8_t)s;
	return 60;
}
static void app_dl(void *arg, const uint8_t *b, size_t n)
{
	(void)arg;
	if (n != 60 || b[20] || b[27] != (uint8_t)app.pings) return;
	const uint32_t t = (uint32_t)(sdr_uptime_ms() - app.sent);
	app.answers++;
	if (t > app.worst) app.worst = t;
}
static bool app_keep(void *arg)
{
	(void)arg;
	const int s = (int)(sdr_uptime_ms() / 1000);
	struct lte_ue_status now;
	lte_ue_status(&me, &now);
	if (now.silent_s > app.silent) app.silent = now.silent_s;
	while (app.second < s) {	/* a search takes some at once */
		app.second++;
		if (app.pinging) ping_due = true;
		if (app.plan) app.plan(app.second);
	}
	return !app.stop || sdr_uptime_ms() < app.stop;
}
static bool app_text(void *arg, const char *from, const char *what) { (void)arg, (void)from; return app.full ? false : (strcpy(app.text, what), app.texts++, true); }
static void app_done(void *arg, bool good) { (void)arg, app.done++, app.good += good; }
static const struct lte_ue_hold hooks_of_app = {.up = app_up, .next_ul = app_ul, .dl = app_dl, .keep = app_keep, .text_in = app_text, .text_done = app_done};
static const struct lte_ue_tower *where = &tower;

static int t0;	/* the run's first second */
static lte_ue_err_t run(int seconds, void (*plan)(int), bool pinging)
{
	memset(&app, 0, sizeof(app)), ping_due = false, worst_ppb = worst_us = 0;
	t0 = app.second = (int)(sdr_uptime_ms() / 1000);
	app.stop = sdr_uptime_ms() + 1000LL * seconds, app.plan = plan, app.pinging = pinging;
	return lte_ue_hold(&me, where, &hooks_of_app);
}
static void restart(void)	/* the cell, as after a reset */
{
	memset(subs, 0, sizeof(subs)), memset(&core, 0, sizeof(core)), memset(boxes, 0, sizeof(boxes));
	memcpy(subs[0].card.key, "\x46\x5b\x5c\xe8\xb1\x99\xb4\x9f\xaa\x5f\x0a\x2e\xe2\x38\xa6\xbc", 16), memcpy(subs[0].card.opc, "\xcd\x63\xcb\x71\x95\x4a\x9f\x4e\x48\xa5\x99\x4e\x37\xa0\x2b\xaf", 16);
	strcpy(subs[0].card.imsi, "001010000000001"), subs[0].card.amf[0] = 0x80, subs[0].card.sqn = 32;
	strcpy(boxes[0].number, "99910001");
	nr_core_init(&core, &net, subs, 1);
	core.group = (uint8_t)(gnb.own0 / 6), core.shift = nr_gnb_shift[0], core.boxes = boxes, core.console = "15550100", core.text_in = text_at_cell;
	cell.live = cell.off = false, texts = 0;
}
static void new_sim(char last)
{
	struct lte_ue_sim sim = {.imsi = "001010000000001", .classes = 1 << 15};
	sim.imsi[14] = last;
	memcpy(sim.k, subs[0].card.key, 16), memcpy(sim.opc, subs[0].card.opc, 16);
	(void)lte_ue_load_sim(&me, &sim);
}

#define LONG "0123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789"
static int64_t asked_at, there_at;
static void quiet_plan(int s)
{
	if (s - t0 == 100) (void)nr_core_text(&core, "99910001", "1234", "Wake up"), asked_at = sdr_uptime_ms();
	if (app.texts && !there_at) there_at = sdr_uptime_ms();
	if (s - t0 == 160) (void)lte_ue_send_text("15550100", LONG "From my sleep");
	if (s - t0 == 220) ping_due = true;
}
static void rests_plan(int s) { if ((s - t0) % 195 == 194) ping_due = true; }
static void broken_plan(int s) { app.broken = s - t0 >= 20 && s - t0 < 40; }	/* packets that nobody answers */
static void gone_plan(int s) { if (s - t0 == 20) cell.off = true; if (s - t0 == 30) cell.off = false; }
static void reset_plan(int s) { if (s - t0 == 20) cell.off = true; if (s - t0 == 25) restart(); }
static void end_plan(int s) { if (s - t0 == 20) cell.off = true; }
static void full_plan(int s)
{
	app.full = s - t0 < 15;
	if (s - t0 == 10) (void)nr_core_text(&core, "99910001", "1234", "No room"), asked_at = sdr_uptime_ms();
	if (app.texts && !there_at) there_at = sdr_uptime_ms();
}

/* 38.213 clause 7 by hand, for our cell (preambles -100 dBm, 2 dB more each time, Msg3 8 dB over them, answers -100, SSB -10 dBm) with -80 dBm of its SSB here. */
static void power(void)
{
	const struct nr_camp *k = &air.camp;
	const struct nr_place o = {.symbols = 4}, brief = {.symbols = 1, .brief = true};
	struct nr_ded d;
	float sum = 0;
	nr_ded_init(&d);
	const bool open = fabsf(nr_camp_preamble_dbm(k, 0, -80) + 30) < 0.01f && fabsf(nr_camp_preamble_dbm(k, 3, -80) + 24) < 0.01f && fabsf(nr_camp_block_dbm(k, NULL, 10, -80) + 12) < 0.01f &&
			  fabsf(nr_camp_answer_dbm(k, &d, &o, -80) + 24.56f) < 0.01f && fabsf(nr_camp_answer_dbm(k, &d, &brief, -80) + 26.99f) < 0.01f && k->sib.tries == 10 && k->sib.most_dbm == 10;
	d.pusch.power = true, d.pusch.p0 = 2, d.pusch.alpha = 8;	/* -76 + 2 + 10 + 0.8 x 70 */
	command(&sum, 3, false), command(&sum, 0, false), command(&sum, 3, true), command(&sum, 0, true);
	check(open && fabsf(nr_camp_block_dbm(k, &d, 10, -80) + 8) < 0.01f && sum == 1, "power by the standard's rule: preambles, blocks, answers, single commands");
}

/* Another make of cell: the RRCSetup of srsRAN 4G's 5G base station (its own code, as it sends it by itself: 10 MHz, FDD, 15 kHz). */
static void foreign(void)
{
	static const char message[] =
		"204004085ae0048020c3c000e80411507082882491032a0005fe00000000020dc22080012444940081208000081a60405142800392042062ac90838002081840a1839388122858c1a38791"
		"400cc00428020466002940104330018a0083198008501420cc005280a146600314050c330010a048719800a502440046482089008c904914011920a22c023241646004648308d008c90691"
		"c011920e23c6401410480cc006281244640141281250c0a201048800520bffa529318c6ea028023800c00041000710801204038080842000710800e58070201104000e21001cb00e060210"
		"8001c420039801c10044100038840073000200000020860204060804010002014008802d000008e04044e31f81a000";
	uint8_t b[sizeof(message) / 2];
	struct nr_rrc r;
	struct nr_ded d;
	struct nr_own o;
	for (unsigned i = 0, x; i < sizeof(b); i++) sscanf(message + 2 * i, "%2x", &x), b[i] = (uint8_t)x;
	nr_ded_init(&d);
	const bool read = !nr_rrc_read(NR_DL_CCCH, b, sizeof(b), &r) && !nr_rrc_ded(b, &r, &d) && !nr_camp_own(&d, &o);
	check(read && can(&c, &d) && o.places == 8 && o.place[7].occ == 2 && o.every == 40 && o.report[0].every == 80 && o.report[0].offset == 1 && o.report[0].bits == 4 && nr_camp_report(&o.report[0], 20, -90, 0) == 6 && nr_camp_report(&o.report[0], 1, -90, 0) == 12, "another make of cell: its settings are read, the phone can do them all");
}

/* The sizes of a wide region's orders, from settings that a cell of 10 MHz may send: 48 bits, and 8 or 9 more with code block groups. The polar code reads up to 56. */
static void order_sizes(void)
{
	struct nr_sib1 s = {.down.prbs = 52, .up.prbs = 52};
	struct nr_look k;
	struct nr_ded d;
	nr_ded_init(&d);
	d.codebook_dynamic = true, d.k1s = 8, d.coresets = d.spaces = 1;
	d.coreset[0].groups = 0xff, d.coreset[0].symbols = 1, d.coreset[0].tci = true;
	d.space[0].own = d.space[0].formats11 = true, d.space[0].every = 1, d.space[0].symbols = 0x2000;
	d.pdsch.allocation = d.pusch.allocation = 1;
	bool ok = !nr_look_set(&k, &d, &s) && k.wide.sizes[0] == 48;
	d.pdsch.cbg = 8;
	ok &= !nr_look_set(&k, &d, &s) && k.wide.sizes[0] == 56;
	d.pdsch.cbg_flush = true;
	check(ok && nr_look_set(&k, &d, &s), "orders of 48 and 56 bits are looked for, settings that make 57 are refused");
}

int main(int n, char **v)
{
	struct lte_ue_config config = {.tx_gain = 15, .allow_tx = true};
	lte_ue_t *u;
	verbose = n > 1 && !strcmp(v[1], "-v");
	if (nr_gnb_init(&gnb, NR_GNB_PCI, 52, "00101") || nr_net_init(&net, 1, 1) || lte_ue_start(&config, &u) != LTE_UE_OK) return printf("set-up\n"), 1;
	restart(), new_sim('1');
	check(run(600, NULL, true) == LTE_UE_OK && app.ups == 1 && app.answers >= app.pings - 1 && app.pings > 590 && app.worst < 200 && !subs[0].registered, "10 minutes, a ping a second: all answered, one address; signed off at the end");
	foreign(), power(), order_sizes();
	tpc_up = 0;	/* "1 dB less" with every order: the phone must follow */
	(void)run(20, NULL, true);
	check(c.up_db < -35 && app.answers >= app.pings - 1, "the cell wants less with every order: less it gets"), tpc_up = 1;
	const int once = accesses;
	cell.loss = 5;
	(void)run(600, NULL, true);
	printf("  (5 %% of all slots lost: %d of %d pings, the slowest %u ms, %d accesses)\n", app.answers, app.pings, app.worst, accesses - once);
	check(app.ups == 1 && app.answers >= app.pings * 97 / 100, "the same with 5 % of all slots lost: still one address, 97 % of the pings");
	cell.loss = 0, there_at = pages = 0;
	check(run(60, broken_plan, true) == LTE_UE_OK && app.silent >= 18 && app.silent <= 21 && app.answers > 35, "nothing comes down for 20 s: the time of silence is told, and over with the next answer");
	int had = accesses;
	const lte_ue_err_t rc = run(260, quiet_plan, false);
	check(rc == LTE_UE_OK && app.ups == 1 && pages && app.texts == 1 && !strcmp(app.text, "Wake up") && there_at - asked_at < 4000, "resting: called for a text, there within 4 s");
	check(texts == 2 && !strcmp(came + strlen(came) - 13, "From my sleep") && app.done == 1 && app.good == 1, "resting: its own text of 173 letters goes out in two parts and is reported once");
	check(app.pings == 1 && app.answers == 1 && accesses - had == 4, "resting: a packet wakes it and is answered; one access for each");
	const uint64_t sqn = subs[0].card.sqn;
	check(run(60, gone_plan, true) == LTE_UE_OK && app.ups == 1 && app.answers >= app.pings - 17 && app.pings > 40 && subs[0].card.sqn == sqn + 1, "the cell away for 10 s: back with the keys and the address it had");
	check(run(60, reset_plan, true) == LTE_UE_OK && app.answers > 40 && app.answers < app.pings && subs[0].card.sqn > 32, "the cell restarted, all forgotten: signed in anew by itself");
	check(run(90, end_plan, true) == LTE_UE_OK && sdr_uptime_ms() < app.stop - 20000, "the cell gone for good: the link is given up after 30 s");
	cell.off = true;
	check(run(30, NULL, true) == LTE_UE_ERR_NO_TOWER, "no cell: said so");
	restart();
	there_at = 0;
	(void)run(60, full_plan, false);
	printf("  (there %d ms after it was sent)\n", (int)(there_at - asked_at));
	check(app.texts == 1 && !boxes[0].size && there_at - asked_at < 13000, "no room for a text: the cell keeps it, hears after 10 s that there is room, and sends it again");
	for (int k = 0; k < 4; k++) {	/* warming up and cooling down, both ways */
		char line[120];
		restart(), swing = k % 2 ? -6000 : 6000, warm_from = real / 240e6, had = accesses;
		(void)run(600, k < 2 ? NULL : rests_plan, k < 2);
		sprintf(line, "%s, 6 ppm %s and back: %d of %d, %d accesses, sent within %.0f ppb, %.2f us", k < 2 ? "a ping a second" : "at rest", k % 2 ? "down" : "up", app.answers, app.pings, accesses - had, worst_ppb, worst_us);
		check(app.ups == 1 && app.answers >= app.pings - 1 && app.answers >= 3 && accesses - had <= 4 && worst_ppb < 100 && worst_us < 0.39, line);
	}
	swing = 0, hot = 8000;
	bool all = run(60, NULL, true) == LTE_UE_OK && app.ups == 1;
	where = &any, kept = band_scans = 0, all &= run(60, NULL, true) == LTE_UE_OK && app.ups == 1 && band_scans == 1;
	where = &tower, hot = band_scans = 0;
	check(all && run(60, NULL, true) == LTE_UE_OK && app.ups == 1, "the crystal 8 ppm from what is stored: the cell is found, then in its band, too, and again when all is cold");
	new_sim('2');
	had = accesses;
	check(run(30, NULL, false) == LTE_UE_ERR_NETWORK_REJECTED && accesses == had + 1 && bar.cause == 11 && run(30, NULL, false) == LTE_UE_ERR_NO_TOWER && accesses == had + 1, "a card the cell does not know: refused, and not tried again");
	now += 240000ull * 61 * 60000;
	check(run(30, NULL, false) == LTE_UE_ERR_NETWORK_REJECTED && accesses == had + 2, "nobody signed that refusal: tried once more after an hour");
	restart(), new_sim('1');
	had = accesses, card.classes = 1 << 3;
	check(run(30, NULL, false) == LTE_UE_ERR_NO_TOWER && accesses == had, "a cell reserved for its operator, an ordinary card: left alone");
	card.classes = 1 << 11, barred_cell = true;
	check(run(30, NULL, false) == LTE_UE_ERR_NO_TOWER && accesses == had, "a barred cell: left alone");
	barred_cell = false, where = &any, kept = 0;
	const bool first = run(30, NULL, true) == LTE_UE_OK && app.ups == 1 && band_scans == 1 && kept == (int32_t)tower.dl_khz;
	check(first && run(30, NULL, true) == LTE_UE_OK && app.ups == 1 && band_scans == 1, "no cell named: found in the band, the next time at once where it was");
	where = &tower;
	new_sim('1');
	subs[0].card.key[0] ^= 1;	/* the cell has another key */
	check(run(30, NULL, false) == LTE_UE_ERR_SIM_AUTH_FAILED && !app.ups, "a cell without the card's key: not trusted");
	return bad != 0;
}
