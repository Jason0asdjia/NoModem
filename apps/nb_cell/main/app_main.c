/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nb_cell: the ESP32-S3 as a small NB-IoT test cell (components/tower/nb): band 1, 2140.0 / 1950.0 MHz, a carrier of 200 kHz of its own. Devices
 * with test cards sign in, four connected at the same time; each gets an address and answers to pings and DNS from the cell itself, and the internet through scripts/lab/internet.py on the
 * PC, all of it over the control plane. It transmits only in a build with NB_CELL_ALLOW_TX, only after the start line
 *   s <seconds> <step> <barred> <gain> [<cell's number, 0 to 503>] [<IMSI> <K> <OPc>] ...
 * step: transmit power, 0 (weakest) to 17. barred 1: no device may use it. gain: the receiver's, 0 to 90. Up to eight cards of one test network (001,
 * 999), never printed; without one the network is 001-01 and nobody can sign in. While it runs: t <number> <text>, a text (99910001: the first card's device);
 * p <seconds>, the cell pings each connected device so often (0: no more). It ends when the time is over or at any other key; then the board restarts, silent.
 * Core 1 sends, or listens in the silences of the timetable (nb_site.h). Core 0 makes the subframes ahead of their time, and beside that reads what was heard. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_phy_init.h"
#include "esp_random.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "board_xtal.h"
#include "esp_sdr_pll.h"
#include "nb_site.h"
#include "s3_lte_sec.h"		/* wipe() */
#include "sms.h"
#include "tower_attach.h"
#include "sdr_os.h"

#define P sdr_console_printf
#ifdef CONFIG_NB_CELL_ALLOW_TX
enum { may_send = 1 };
#else
enum { may_send = 0 };	/* then sending() is not in the image */
#endif
enum { seconds_most = 7200, step_most = 17, gain_most = 90, cards = NB_CARDS, pci = 2, ahead = 12 /* subframes */,
       back_us = 900 /* from the ear's last sample to the cell's next one: a turn of the radio, two banks */ };
#define SUBFRAME (240U * 1000U)	/* cycles */

static struct nb_cell cell;
static struct tower_sub subs[cards];
static struct { struct nb_wave w; volatile uint32_t next; int32_t ppb; uint8_t quiet; } ring[ahead];	/* next: the subframe in it, and one; ppb: the crystal's correction it is made for; quiet: ms of a silence that begins with it */
static volatile int32_t wanted;	/* the correction by now */
static void warmer(int32_t ppb) { wanted = ppb; }
static struct {
	uint32_t *bank[NB_WAVE_BANKS];
	uint32_t end;				/* the time limit, in subframes */
	volatile uint32_t n;			/* the subframe that plays */
	volatile bool begin, on, stop;		/* for core 0: a run begins; it makes subframes; a key */
	uint32_t base, silence;			/* this stream's first subframe; the one it ended for */
	uint64_t t0;				/* the cycle subframe 0 began at */
	int64_t step;				/* the crystal's error, in 1e-9 cycles a subframe */
	double tune;				/* ... and 1 us of true time in the clock's; Hz: the devices' carrier over the receiver's */
	double hz;
	uint32_t missed, most;			/* subframes not made in time; the most cycles a bank took */
	int32_t ready, spare, lead;			/* the fewest subframes that were ready, the one that plays among them, in the last 5 s; the least left before the driver's deadline; before a stream's start */
	float level;				/* the loudest silence, */
	uint16_t top;				/* its largest sample */
	uint32_t late, deaf;			/* banks; silences not listened to */
	struct esp_sdr_tx_stream_stats st;
} g;
static int16_t heard[2 * 250 * NB_SILENCE_MOST];
static struct { struct nb_ear e; volatile uint32_t turn, read; uint32_t n; uint64_t t0, end, from; double tune, hz; } ear;	/* turn, read: silences listened to, and dealt with; from: the cycle subframe n began at */

static uint64_t cycle(uint32_t n) { return g.t0 + (uint64_t)n * SUBFRAME + (uint64_t)nb_wave_drift(NB_WAVE_BANKS * n, g.step); }

static void fill(uint32_t n, uint32_t b)
{
	if (ring[n % ahead].next == n + 1U) nb_wave_bank(&ring[n % ahead].w, (int)b, g.bank[b]);
	else memset(g.bank[b], 0, 4U * (uint32_t)NB_WAVE_COUNT(b)), g.missed += b == 0;
}

/* Called by the driver on core 1 when bank k has begun to play: builds bank k + 2. */
static IRAM_ATTR enum esp_sdr_tx_slot next_bank(void *user, uint32_t k, uint32_t deadline)
{
	const uint32_t t0 = sdr_cycles32(), all = NB_WAVE_BANKS * g.base + k, next = g.base + (k + 1U) / NB_WAVE_BANKS, then = g.base + (k + 2U) / NB_WAVE_BANKS;
	(void)user;
	g.n = g.base + k / NB_WAVE_BANKS;
	if (g.stop || next >= g.end) return ESP_SDR_TX_SLOT_STOP;
	if (next != g.n && ring[next % ahead].quiet && ring[next % ahead].next == next + 1U) return g.silence = next, ESP_SDR_TX_SLOT_STOP;
	fill(then, (k + 2U) % NB_WAVE_BANKS);
	const int32_t trim = (int32_t)(nb_wave_drift(all + 1U, g.step) - nb_wave_drift(all, g.step));	/* the hole after this bank makes up for the crystal */
	esp_sdr_tx_stream_extra = (uint32_t)(6 * NB_WAVE_SEAM - (int32_t)ESP_SDR_SEAM_CYCLES + trim);
	const uint32_t now = sdr_cycles32();
	if (now - t0 > g.most) g.most = now - t0;
	if ((int32_t)(deadline - now) < g.spare) g.spare = (int32_t)(deadline - now);
	return ESP_SDR_TX_SLOT_PLAY;
}

static IRAM_ATTR bool more(void *user, const uint32_t *w, uint32_t n, const uint32_t *w2, uint32_t n2, uint32_t until)
{
	(void)user, (void)until;
	nb_ear_put(&ear.e, w, n), nb_ear_put(&ear.e, w2, n2);
	return g.stop || (int64_t)(ear.end - sdr_cycles64()) < (int64_t)sdr_us_to_cycles(ESP_SDR_RX_STREAM_RUN / 16);
}

/* The crystal's correction as it is now, from subframe n on, whose time stays. The carrier is in its place: what the synthesizer leaves, the signal makes up
 * for (core_task()), so a device sees no steps. */
static void follow(uint32_t n)
{
	const int64_t step = (int64_t)SUBFRAME * esp_sdr_get_freq_corr_ppb();
	g.t0 += (uint64_t)(nb_wave_drift(NB_WAVE_BANKS * n, g.step) - nb_wave_drift(NB_WAVE_BANKS * n, step)), g.step = step;
	g.tune = 1.0 / (1.0 + (double)step / (1e9 * SUBFRAME));
	g.hz = -esp_sdr_lo_residual_at_hz(NB_UL_MHZ);
}

/* Listens from subframe g.silence on, whose time has just come, and is back in time for the first one after the silence. */
static int listen(void)
{
	const uint32_t quiet = ring[g.silence % ahead].quiet;
	int rc = esp_sdr_tx_loop_end_on(NB_UL_MHZ);
	const uint32_t n = g.silence;
	g.base = n + quiet, ear.end = cycle(g.base) - sdr_us_to_cycles(back_us);
	if (ear.read != ear.turn) {	/* the last one is still being read: this one is for a knock only, which will come again */
		g.deaf++;
		while (!g.stop && sdr_cycles64() < ear.end) {}
	} else if (rc == 0) {
		ear.e = (struct nb_ear){.iq = heard, .most = sizeof(heard) / sizeof(heard[0]) / 2}, ear.n = n, ear.from = cycle(n), ear.tune = g.tune, ear.hz = g.hz;
		rc = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, &ear.t0, more, NULL);
		if (rc == -EIO) g.deaf++, rc = 0;	/* samples were lost: it will be asked again */
		else ear.turn = ear.turn + 1U;
	}
	if (rc || g.stop) return rc;
	for (uint32_t t = 0; ring[g.base % ahead].next != g.base + 1U && t < 20; t++) sdr_busy_wait_us(10);
	const int32_t ppb = ring[g.base % ahead].ppb;
	if (ring[g.base % ahead].next == g.base + 1U && ppb != esp_sdr_get_freq_corr_ppb()) esp_sdr_follow_ppb(ppb), follow(g.base);
	return esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, NB_DL_MHZ);
}

static int sending(int step, int gain, int32_t ppb)
{
	const size_t counts[NB_WAVE_BANKS] = {NB_WAVE_COUNT(0), NB_WAVE_COUNT(1), NB_WAVE_COUNT(2)};
	size_t words;
	int rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_tx_set_lpf(0, 0);
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	board_xtal_watch(ppb, warmer);
	if (rc == 0) rc = esp_sdr_tx_set_gain(step);
	if (rc == 0) rc = esp_sdr_rx_set_gain(gain);
	if (rc) return rc;
	esp_sdr_fastlock_enable(1);
	rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, NB_DL_MHZ);
	if (rc) return rc;
	for (int b = 0; b < NB_WAVE_BANKS && rc == 0; b++) {
		g.bank[b] = esp_sdr_tx_loop_buf(b, &words);
		if (!g.bank[b] || ((uintptr_t)g.bank[b] & 15U) || words < counts[b] + 15U) rc = -EFAULT;
	}
	follow(0);
	if (g.step > 15000000000LL || g.step < -15000000000LL) rc = -ERANGE;	/* the hole would be shorter than the driver's */
	P("nb: %d.0 MHz, cell %d, step %d (%d quarters of a dBm, a pilot %d dBm), gain %d, crystal %ld ppb, heap %u: sending\n", NB_DL_MHZ, cell.pci, step, esp_sdr_tx_power(step), cell.nrs_dbm,
	  gain, (long)ppb, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
	g.t0 = sdr_cycles64() + sdr_us_to_cycles(20000);
	while (rc == 0) {		/* a stream from each silence to the next */
		esp_sdr_tx_cpu_own();
		fill(g.base, 0), fill(g.base, 1);
		g.silence = 0, g.st = (struct esp_sdr_tx_stream_stats){0};
		const int32_t lead = (int32_t)(int64_t)(cycle(g.base) - sdr_cycles64());
		if (lead < g.lead) g.lead = lead;
		rc = esp_sdr_tx_fire_stream(counts, (uint32_t)cycle(g.base), next_bank, NULL, &g.st);
		g.late += g.st.late + g.st.skipped;
		if (rc == -ETIME) {	/* too late for it: from the next subframe that does not lie in a silence */
			g.late++, rc = 0;
			for (g.base++; ring[g.base % ahead].quiet; g.base += ring[g.base % ahead].quiet) {}
			continue;
		}
		if (rc || !g.silence) break;
		rc = listen();
		if (rc || g.stop) return rc;	/* the radio is in receive already */
	}
	esp_sdr_tx_loop_end();
	return rc;
}

/* Core 0, behind the subframes: what the last silence brought. */
static struct nb_heard result;
static volatile bool told;
static void ear_task(void *arg)
{
	(void)arg;
	for (;; vTaskDelay(1)) {
		if (ear.read == ear.turn || told) continue;
		const float level = nb_ear_level(&ear.e);
		struct nb_air a = {.iq = heard, .n = (int)ear.e.n, .first = ((double)(int64_t)(ear.t0 - ear.from) / 240.0 + 31.5 / 16) * ear.tune, .step = 4 * ear.tune, .hz = ear.hz};
		nb_site_listen(ear.n, &a, &result);
		if (ear.e.top > g.top) g.top = ear.e.top;
		if (level > g.level) g.level = level;
		told = true;
	}
}

static TaskHandle_t core, hearing;
static char typed[64 + 82 * NB_CARDS];		/* a start line */
static volatile bool start;		/* a start line, for core 1 */

static int have;		/* cards */
static void random_fill(void *to, size_t n) { esp_fill_random(to, n); }

/* The start line's cards. Their number, or -1. */
static int read_cards(const char *p)
{
	int n = 0, rc;
	while ((rc = tower_card(&p, n < cards ? &subs[n] : NULL, n ? subs[0].imsi : NULL)) > 0) n++;
	return rc ? -1 : n;
}

/* What is typed, and what the PC sends beside the internet's packets: lines. */
static void type(uint8_t ch)
{
	static char first;	/* the line's */
	static uint32_t number;
	static size_t len;
	const bool end = ch == '\r' || ch == '\n';
	if (start) return;
	if (!g.on) {
		if (!end) { if (len < sizeof(typed) - 1) typed[len++] = (char)ch; }
		else typed[len] = 0, len = 0, start = typed[0] == 's';
		return;
	}
	char *to, *const text = nr_post_typed(ch, &to);
	if (!first) first = end ? 0 : (char)ch, number = 0;
	else if (ch >= '0' && ch <= '9') number = 10 * number + ch - '0';
	if (first && first != 't' && first != 'p') g.stop = true;
	if (!end) return;
	if (text) P("text: to %s: %d\n", to, nb_site_text(to, text));
	else if (first == 'p') nb_site_ping(number);
	first = 0;
}

static void core_task(void *arg)
{
	int64_t said = 0;
	uint32_t next = 0, resumes = 0;		/* the first subframe after the last silence: from there on a new correction counts */
	int32_t ppb = 0;
	double phase = 0, turns = 0;		/* of the carrier, by what the synthesizer leaves (at most half a step, 190 Hz) */
	(void)arg;
	tower_host_console = type;
	for (;; vTaskDelay(1)) {
		if (g.begin) nb_site_begin(&cell, subs, (unsigned)have, random_fill), next = resumes = 0, g.on = true, g.begin = false;
		if (told) nb_site_heard(&result), told = false, ear.read = ear.turn;
		const uint32_t now_at = g.silence ? g.base : g.n;	/* a silence is no reason to wait: what follows it can be made */
		for (; g.on && next < now_at + ahead; next++) {
			static struct nb_tone s[NB_SYMBOLS][NB_TONES];
			if (next == resumes) {
				uint32_t pll;
				int32_t khz;
				ppb = wanted, turns = -1e-3 * esp_sdr_pll_plan(NB_DL_MHZ, 0, ppb, &pll, &khz);
			}
			const uint8_t quiet = (uint8_t)nb_site_subframe(next, s);
			if (quiet) resumes = next + quiet;
			ring[next % ahead].quiet = quiet, ring[next % ahead].ppb = ppb;
			nb_wave_make(&ring[next % ahead].w, s, phase, turns), phase += turns, phase -= floor(phase);
			if (next >= ahead && !g.silence && (int32_t)(next - g.n) < g.ready) g.ready = (int32_t)(next - g.n);	/* (in a silence there is more time than that) */
			ring[next % ahead].next = next + 1U;
		}
		(void)tower_host_down((const uint8_t[4]){0}, NULL, 0);	/* reads the port */
		const int64_t now = sdr_uptime_ms();
		if (now - said < 5000 || start) continue;
		said = now;
		if (g.on) {
			P("nb: %lu s, crystal %ld ppb, not in time %lu, banks late %lu, %ld cycles spare, back %ld us early; silences %lu (%lu deaf), noise and signal %.0f, top %u of 512; knocks %lu, answers %lu, up %lu (%lu bad), down %lu (%lu bad), pages %lu; pings %lu, answered %lu, lost %lu, the last in %lu ms; heap %u at the lowest, now a piece of %u at the most; at least %ld of %d subframes ready\n",
				    (unsigned long)(g.n / 1000U), (long)esp_sdr_get_freq_corr_ppb(), (unsigned long)g.missed, (unsigned long)g.late, (long)g.spare, (long)(g.lead / 240), (unsigned long)ear.turn, (unsigned long)g.deaf, (double)g.level, (unsigned)g.top,
				    (unsigned long)nb_site_count.knocks, (unsigned long)nb_site_count.answers, (unsigned long)nb_site_count.up, (unsigned long)nb_site_count.up_bad, (unsigned long)nb_site_count.down,
				    (unsigned long)nb_site_count.down_bad, (unsigned long)nb_site_count.pages, (unsigned long)nb_site_count.pings, (unsigned long)nb_site_count.pongs, (unsigned long)nb_site_count.lost,
				    (unsigned long)nb_site_count.round, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), (long)g.ready, ahead), g.ready = ahead, g.level = 0, g.top = 0;
			P("nb: packets: %lu from the devices (the last with %u hops left), dropped %lu odd, %lu with a wrong sum, %lu of a wrong address; %lu to the PC, %lu from it, the PC %s\n", (unsigned long)tower_ip_count.all,
			  tower_ip_count.hops, (unsigned long)tower_ip_count.odd, (unsigned long)tower_ip_count.sum, (unsigned long)tower_ip_count.address, (unsigned long)tower_host_count.up, (unsigned long)tower_host_count.down,
			  tower_host_on() ? "answers" : "is SILENT");
		} else P("nb_cell: silent (reset %d). Start: s <seconds> <step 0..%d> <barred 1 or 0> <gain 0..%d> [<cell 0..503>] [<IMSI> <K> <OPc>] ...\n", (int)esp_reset_reason(), step_most, gain_most);
	}
}

static void cell_task(void *arg)
{
	(void)arg;
	for (;; start = false) {
		while (!start) vTaskDelay(pdMS_TO_TICKS(50));
		long v[4] = {0};
		int32_t ppb = 0, starts = 0;
		char *p = typed + 1;
		bool right = true;
		for (int i = 0; i < 4; i++) { char *end; v[i] = strtol(p, &end, 10), right &= end != p, p = end; }
		char *rest;
		const long third = strtol(p, &rest, 10);
		const bool named = rest != p && rest - p < 5;	/* " 503": the cell's number; a card's is longer */
		const uint16_t number = named ? (uint16_t)third : pci;
		if (named) p = rest, right &= third >= 0 && third <= 503;
		have = right ? read_cards(p) : -1;
		wipe(typed, sizeof(typed));
		if (have < 0 || v[0] < 1 || v[0] > seconds_most || v[1] < 0 || v[1] > step_most || (v[2] | 1) != 1 || v[3] < 0 || v[3] > gain_most) { P("nb_cell: REFUSED: a number, or a card that is malformed, not of a test network (001, 999) or not of the first one's. Nothing is sent.\n"); continue; }
		if (board_xtal_load(&ppb)) { P("nb_cell: REFUSED: no crystal correction is stored on this board (cell_scan measures it). Nothing is sent.\n"); continue; }
		if (!may_send) { P("nb_cell: REFUSED: transmit not allowed in this build (menuconfig: nb_cell). Nothing is sent.\n"); continue; }
		(void)board_value_load("nb_starts", &starts), (void)board_value_store("nb_starts", ++starts);
		const char *const of = have ? subs[0].imsi : "00101";
		cell = (struct nb_cell){.pci = number, .mcc = (uint16_t)((of[0] & 15) * 100 + (of[1] & 15) * 10 + (of[2] & 15)), .mnc = (uint16_t)((of[3] & 15) * 10 + (of[4] & 15)), .tac = (uint16_t)(1 + (uint32_t)starts % 65000) /* another area each time: a device that was here reports, and learns that it is forgotten */, .id = 1, .barred = v[2], .starts = (uint32_t)starts,
					.nrs_dbm = (int8_t)lrintf((float)esp_sdr_tx_power((int)v[1]) / 4.0f - 10.8f)};	/* of 12 tones, one */
		g.end = (uint32_t)v[0] * 1000U, g.spare = g.lead = INT32_MAX, g.ready = ahead, g.stop = false, wanted = ppb, g.begin = true;
		while (g.begin || ring[ahead - 1].next != ahead) vTaskDelay(1);
		start = false;		/* a key ends it */
		const int rc = sending((int)v[1], (int)v[3], ppb);
		g.on = false;
		P("nb: silent after %lu s (%d%s). Subframes not in time %lu, banks late %lu, built in at most %lu cycles, at least %ld before the deadline, stacks unused %u, %u, %u\n", (unsigned long)(g.n / 1000U), rc,
		  g.stop ? ", a key" : "", (unsigned long)g.missed, (unsigned long)g.late, (unsigned long)g.most, (long)g.spare, (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)uxTaskGetStackHighWaterMark(core), (unsigned)uxTaskGetStackHighWaterMark(hearing));
		esp_phy_disable(PHY_MODEM_WIFI);
		vTaskDelay(pdMS_TO_TICKS(200));
		esp_restart();		/* so every start is a first one (as the 3G cell) */
	}
}

void app_main(void)
{
	sdr_os_init();
	nb_wave_init();
	if (xTaskCreatePinnedToCore(core_task, "core", 10240, NULL, 5, &core, 0) != pdPASS || xTaskCreatePinnedToCore(ear_task, "ear", 6144, NULL, 4, &hearing, 0) != pdPASS ||
	    xTaskCreatePinnedToCore(cell_task, "cell", 8192, NULL, SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO, NULL, 1) != pdPASS)
		P("nb_cell: no memory for the tasks\n");
}
