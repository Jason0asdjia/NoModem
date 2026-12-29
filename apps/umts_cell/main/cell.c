/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* umts_cell: the ESP32-S3 as a small 3G (WCDMA) test cell (components/tower/umts): band 1, 2140 / 1950 MHz, scrambling code 173. Alone it is mouth and
 * ear by turns (turns.h): sign-in, texts, slow data, two phones at once. Built as the sending one of two boards it never falls silent, hears by the other
 * board (ear.c) and has calls. It transmits only in a build with UMTS_CELL_ALLOW_TX, only after the start line
 *   s <seconds> <step> <barred> <options> [<IMSI> <K> <OPc>] ...
 * step: transmit power, 0 (weakest) to 8. barred 1: no phone may use it, for a look at the signal. options: 1: data in blocks of 360 bits, too (not for our own
 * phone), 2: the cipher UEA1, with two boards also 4: packets on a dedicated channel; or their sum. Up to three cards of one test network (codes 001 and
 * 999), never printed. It ends when the time is over, at 95 C, at a bank that was not sent in time, or at any key that begins none of umts_cell.h's lines. Then the board restarts, silent.
 * Core 1 sends and listens; core 0 codes the frames ahead and has the layers above, the console and the ear's arithmetic. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "driver/temperature_sensor.h"
#include "esp_heap_caps.h"
#include "esp_phy_init.h"
#include "esp_random.h"
#include "esp_system.h"
#include "soc/rtc.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "board_xtal.h"
#include "ear.h"
#include "s3_lte_sec.h"		/* wipe() */
#include "sdr_os.h"
#include "tower_host.h"
#include "umts_cell.h"

#define P sdr_console_printf
#ifdef CONFIG_UMTS_CELL_ALLOW_TX
enum { may_send = 1 };
#else
enum { may_send = 0 };	/* then sending() is not in the image */
#endif
#define BANK(chip) (((chip) - 384) / 1536)	/* the bank of a half period that begins at this chip */
enum {
	seconds_most = 7200, step_most = 8, psc = 173, rx_gain = 70, rx_lpf = 63 /* +-6.5 MHz: 6 dB less noise than without */,
	ahead = 4 /* frames coded before their time: a block waits 30 to 40 ms, core 0 may sleep 20 */,
	hot_start = 60, hot_stop = 95 /* degrees C of the chip: no start from the first, the run ends at the second */,
	half_banks = WCDMA_FRAME_BANKS * TURNS_HALF, back_us = 2850 /* the receive stream ends so long before the cell's next bank */,
	places = 3 /* of 16 chips each, where a knock is looked for */, before = 8192 /* bytes of nothing before a message's stream: the message may begin 1.5 ms earlier */,
};

static struct wcdma_dl cell;
static temperature_sensor_handle_t sensor;
static struct {
	uint32_t *bank[3];
	struct esp_sdr_tx_stream_stats st;
	uint32_t slots;                          /* the time limit, in banks */
	int64_t acc;                             /* the crystal's error as seam lengths, */
	int32_t step;                            /* per bank, in 1e-8 cycles */
	float deg;                               /* the chip's temperature */
	volatile uint32_t k, filled;             /* the bank playing, counted from the first start; the frames before this one are coded */
	uint32_t base, t, off;                   /* this stream's bank 0 in that count, and in its frame; the cycle at which the bank playing began */
	volatile uint32_t ai;                    /* a knock was heard: this answer (wcdma_dl.aich) for the phone's next one */
	volatile bool msg, turn, begin, fill, on;    /* the answer is taken: the message's silence comes; the stream ended for a silence; for core 0: a run begins; it codes; on air */
	volatile uint8_t stop;                   /* 1: a key, 2: the heat */
	uint32_t late, missed, most;             /* banks; answers that came too late for theirs; the most cycles a bank took to build */
	int32_t spare, lead_us;                  /* the least left before the driver's deadline; before a stream's start */
} g;
static struct umts_cell_set set;
static char typed[400];                      /* a line: three cards, or a packet's or a speech frame's hex */
static volatile bool start;                  /* it is a start line, for core 1 */

static uint32_t ms(void) { return (uint32_t)sdr_uptime_ms(); }
static uint32_t us(void) { return (uint32_t)esp_timer_get_time(); }
void umts_cell_random(void *to, size_t size) { esp_fill_random(to, size); }

/* Called by the driver on core 1 when bank k has begun to play: builds bank k + 2 and says whether bank k + 1 is sent. A bank armed late was not sent
 * (the driver keeps it silent and counts it): then the cell ends. */
static IRAM_ATTR enum esp_sdr_tx_slot next_bank(void *user, uint32_t k, uint32_t deadline)
{
	const uint32_t t0 = sdr_cycles32();
	(void)user;
	g.k = g.base + k;
	const uint32_t next = g.k + 1U, h = next % half_banks;
	if (g.st.late || g.st.skipped || cell.missing || g.stop || next >= g.slots) return ESP_SDR_TX_SLOT_STOP;
	if (UMTS_TURNS) {
		if (g.ai) {                             /* in time for the bank with the answer's first chip? If not, no answer and no silence for the message */
			if ((next + 1U) % half_banks <= BANK(TURNS_KNOCK + TURNS_ANSWER + 12800)) cell.aich = g.ai, g.msg = true;
			else g.missed++;
			g.ai = 0;
		}
		/* This bank is the last before a silence: the listening one (the second half's only if umts_cell_frame() has said so), or the message's */
		if ((h == BANK(TURNS_FROM) && (next / half_banks % 2U == 0 || umts_cell_two == next / (2 * half_banks) + 1U)) || (h == BANK(TURNS_FROM2) && g.msg)) return g.turn = true, ESP_SDR_TX_SLOT_STOP;
	}
	wcdma_dl_bank(&cell, g.off + k + 2U, g.bank[(k + 2U) % 3U]);
	const int32_t trim = wcdma_dl_trim(&g.acc, 10LL * g.step);
	esp_sdr_tx_stream_extra = (uint32_t)(WCDMA_SEAM_CYCLES - (int32_t)ESP_SDR_SEAM_CYCLES + trim), g.t += (uint32_t)(WCDMA_BANK_CYCLES + trim);
	const uint32_t now = sdr_cycles32();
	if (now - t0 > g.most) g.most = now - t0;
	if ((int32_t)(deadline - now) < g.spare) g.spare = (int32_t)(deadline - now);
	return cell.missing ? ESP_SDR_TX_SLOT_STOP : ESP_SDR_TX_SLOT_PLAY;
}

/* The ear by turns. In a silence core 1 receives at the uplink frequency into a ring of 12.3 ms (the driver's third bank, free until the cell's first
 * bank plays again); core 0 looks for a knock where the timetable puts it, and reads the message slot by slot as it comes. A shop phone's knock and our
 * own phone's may lie on each other, and so their messages: both are read, the stronger one from a quarter of its chips, as two whole readings take
 * longer than a slot. */
static struct ear_rec *rec;
extern const struct ear_code umts_cell_code;	/* gen_code.py's, in the flash: read in order, 0.3 ms a silence at most; as bytes in RAM the search would lose more */
/* First for the knock, then for the messages, at last to decode them: */
static union { int32_t e[1024 * EAR_SEGS + 32 * places + 1]; struct { struct ear_sym sym[2]; struct ear_desk desk; }; uint8_t trace[EAR_TRACE] __attribute__((aligned(16))); } work;
static struct ear_msg msg[2];	/* of the knock that is answered; our own phone's under it */
static struct {
	volatile uint32_t turn, dealt;      /* silences begun, dealt with */
	volatile bool on, message;          /* the receive stream runs; which silence */
	uint64_t t0;                        /* the stream's first sample, cycle count */
	uint32_t knock, end, frame;         /* cycles: the knock's first chip by the timetable, the stream's end; the frame in which the silence began */
	double step;                        /* bytes a chip. The phone's chips are the cell's, which sends them at the true rate; the samples cannot be trimmed: a crystal 21.5 ppm off takes 2.1 chips over a message */
	uint32_t knocks, good, bad, beside, beside_good, most;      /* beside: our own phone's under a stronger one; most: the cycles the stream's callback took (a run is 122,880) */
	float db, own_at;                   /* the last message's pilot; where our own phone's knock was last heard alone with a good message, chips (0: not yet) */
	struct { volatile uint8_t size; uint8_t b[UMTS_BIG]; } block[2];    /* for the core's task; size 0: free */
} ear;

static IRAM_ATTR bool heard(void *user, const uint32_t *w, uint32_t n, const uint32_t *more, uint32_t more_n, uint32_t until)
{
	const uint32_t t0 = sdr_cycles32();
	(void)user, (void)until;
	ear_rec_put(rec, w, n);
	if (more_n) ear_rec_put(rec, more, more_n);
	if (sdr_cycles32() - t0 > ear.most) ear.most = sdr_cycles32() - t0;
	return g.stop || (int32_t)(sdr_cycles32() - ear.end) >= 0;
}

/* Waits until the ring has come to byte `to`; false: the silence was over before, or the ring has gone round. */
static bool come(double to)
{
	while (ear.on && (double)rec->count < to) vTaskDelay(1);
	return (double)rec->count >= to && (double)rec->count - to < (double)rec->total - 6000.0;
}

/* The message's place: two streams' first samples lie between the knock and this ring, so up to a chip earlier and later is tried on the fourth slot; the
 * control part's power decides. */
static double fine(double at, int sig, bool thin)
{
	void (*const slot)(const struct ear_code *, const struct ear_rec *, double, double, int, int, struct ear_sym *, struct ear_desk *) = thin ? ear_rach_thin : ear_rach_slot;
	float top = 0;
	int shift = 0;
	for (int d = -2; d <= 2; d++) {
		float pw = 0;
		slot(&umts_cell_code, rec, at + 0.5 * d * ear.step, ear.step, sig, 0, &work.sym[0], &work.desk);       /* (slot 0 sets the tables) */
		slot(&umts_cell_code, rec, at + 0.5 * d * ear.step, ear.step, sig, 3, &work.sym[0], &work.desk);
		for (int k = 30; k < 40; k++) pw += work.sym[0].zc[k][0] * work.sym[0].zc[k][0] + work.sym[0].zc[k][1] * work.sym[0].zc[k][1];
		if (pw > top) top = pw, shift = d;
	}
	return at + 0.5 * shift * ear.step;
}

static bool done(int i)
{
	const struct ear_msg *const m = &msg[i];
	if (!ear_rach_end(&msg[i], work.trace)) return false;
	while (ear.block[i].size) vTaskDelay(1);
	memcpy(ear.block[i].b, m->block, sizeof(m->block)), ear.block[i].size = (uint8_t)(m->size / 8);
	return true;
}

static void ear_task(void *arg)
{
	struct ear_hit best = {.ratio = 0}, own = {.ratio = 0};     /* the knock, kept to the message's silence; our phone's beside a stronger one */
	double at = 0, own_at = 0;                                  /* their bytes in the ring */
	uint32_t t0 = 0;                                            /* that stream's first sample */
	float late = 0;
	(void)arg;
	for (;; ear.dealt = ear.dealt + 1) {
		while (ear.dealt == ear.turn || (ear.on && rec->count <= (ear.message ? before : 0U))) vTaskDelay(1);
		const double step = ear.step;
		if (!ear.message) {
			const double zero = ((double)(int32_t)(ear.knock - (uint32_t)ear.t0) / 15.0 + 0.5) / 3.0;   /* the byte where the knock begins by the timetable */
			const double from = zero + (TURNS_LATE - 8 * places) * step;
			best.ratio = own.ratio = 0;
			if (from < 0 || !come(from + (512.0 * EAR_SEGS + 16.0 * places + 24.0) * step)) continue;
			ear_rec_front(rec, from, step, 1024 * EAR_SEGS + 32 * places + 1, work.e);      /* all places in one piece: the ring is the cell's again soon */
			for (int i = 0; i < places; i++) {
				struct ear_hit hit, mine;
				ear_prach(&umts_cell_code, work.e + 32 * i, 33, &hit, TURNS_OWN, &mine);
				if (hit.ratio > best.ratio) best = hit, at = from + (16.0 * i + 0.5 * hit.at) * step;
				if (mine.ratio > own.ratio) own = mine, own_at = from + (16.0 * i + 0.5 * mine.at) * step;
			}
			late = (float)((at - zero) / step);
			/* Ours is read beside a shop phone's only if that one is strong enough for the thin reading (120: 5 dB over ours at its step 2) and
			 * ours lies where it does when it is alone. */
			if (best.sig == TURNS_OWN || own.ratio <= EAR_KNOCK || best.ratio < 120.0f || set.big || (ear.own_at != 0 && fabsf((float)((own_at - zero) / step) - ear.own_at) >= 3.0f)) own.ratio = 0;
			if (best.ratio > EAR_KNOCK && (best.sig == WCDMA_RACH_SIGNATURE || best.sig == TURNS_OWN)) {
				ear.knocks++, umts_cell_heard = ms() | 1U, t0 = (uint32_t)ear.t0;
				if (turns_answered(ear.frame)) g.ai = 16U | (uint32_t)best.sig, ear.beside += own.ratio > 0;     /* the answer goes to the phone's next knock */
			} else best.ratio = 0;
			continue;
		}
		if (best.ratio <= 0) continue;
		const double on = (double)(int32_t)(t0 - (uint32_t)ear.t0) / 45.0 + (TURNS_ANSWER + WCDMA_MSG_AT) * step + before;     /* from the knock's byte then to the message's now */
		const bool two = own.ratio > 0;
		at += on, own_at += on;
		if (come(at + (2560.0 * 4 + 1.0) * step + 2.0)) { const double by_time = at; at = fine(at, best.sig, two), late += (float)((at - by_time) / step); }
		int s = 0;
		for (; s < EAR_SLOTS && come((two && own_at > at ? own_at : at) + 2560.0 * (s + 1) * step + 2.0); s++) {
			(two ? ear_rach_thin : ear_rach_slot)(&umts_cell_code, rec, at, step, best.sig, s, &work.sym[0], &work.desk);
			if (two) ear_rach_slot(&umts_cell_code, rec, own_at, step, TURNS_OWN, s, &work.sym[1], &work.desk);	/* (at the place its knock gave: under the other's its control part is too weak to say) */
		}
		for (int i = 0; s == EAR_SLOTS && i <= two; i++) ear_rach_soft(&work.sym[i], &msg[i]);	/* both, before the decoder's work space lies over them */
		const bool good = s == EAR_SLOTS && done(0);
		ear.good += good, ear.bad += !good, ear.db = msg[0].snr_db;
		if (good && best.sig == TURNS_OWN) ear.own_at = late;
		if (two) ear.beside_good += s == EAR_SLOTS && done(1);
	}
}

/* A silence: from bank `at` on, whose time has just come. Listens, and returns with g set for the stream after it; *target: the cycle of its first sample. */
static int silence(uint32_t *target)
{
	const uint32_t at = g.k + 1U;
	const bool message = at % half_banks == BANK(TURNS_FROM2);
	const int banks = message ? BANK(TURNS_TO2) - BANK(TURNS_FROM2) : BANK(TURNS_TO) - BANK(TURNS_FROM);
	ear.knock = g.t + (uint32_t)(TURNS_KNOCK - TURNS_FROM + 1536) * 125U / 2U, ear.frame = at / WCDMA_FRAME_BANKS;
	for (int i = 0; i <= banks; i++) g.t += (uint32_t)(WCDMA_BANK_CYCLES + wcdma_dl_trim(&g.acc, 10LL * g.step));     /* g.t: when the last bank began */
	*target = g.t, g.base = at + (uint32_t)banks, g.k = g.base;   /* (core 0 codes the frames after the silence meanwhile) */
	int rc = esp_sdr_tx_loop_end_on(WCDMA_UL_MHZ);
	rec->at = rec->count = message ? before : 0, rec->acc_i = rec->acc_q = rec->have = 0;
	for (uint32_t i = 0; message && i < before; i++) rec->seg[0][i] = i & 1U ? 0x88 : 0;      /* no level, no offset */
	g.msg = false, ear.message = message;
	ear.end = *target - sdr_us_to_cycles(back_us), ear.on = true, ear.turn = ear.turn + 1;
	if (rc == 0) rc = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, &ear.t0, heard, NULL);
	ear.on = false;
	return rc || g.stop ? rc : esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, WCDMA_DL_MHZ);
}

/* What is typed, and what the PC sends beside the internet's packets: lines. */
static void type(uint8_t ch)
{
	static size_t len;
	if (g.on && !len && ch > ' ' && !strchr(UMTS_TURNS ? "t" : "thoeruvd", ch)) g.stop = 1;	/* any other key: off at once */
	if (start) return;
	if (ch != '\r' && ch != '\n') { if (len < sizeof(typed) - 1) typed[len++] = (char)ch; return; }
	typed[len] = 0, len = 0;
	if (!g.on && typed[0] == 's') start = true;
	else if (g.on && typed[0]) (void)umts_cell_line(typed, ms());
}

/* Core 0: the system information, the frames ahead of the sender, the lines and blocks that come, and a line now and then while it sends. */
static void core_task(void *arg)
{
	int64_t said = 0, felt = -5000;
	(void)arg;
	tower_host_console = type;
	for (;; vTaskDelay(pdMS_TO_TICKS(5))) {
		if (g.begin) umts_cell_begin(&cell, &set), g.filled = 0, g.fill = true, g.begin = false;
		while (g.fill && (int32_t)(g.filled - (g.k + 2U) / WCDMA_FRAME_BANKS) < ahead) umts_cell_frame(g.filled, ms()), g.filled++;
		(void)tower_host_down((const uint8_t[4]){0}, NULL, 0);		/* reads the port */
		for (int i = 0; i < 2; i++) if (ear.block[i].size) umts_cell_up(ear.block[i].b, ear.block[i].size, ms()), ear.block[i].size = 0;
		/* The heat: a reading while the board sends may take the signal away for 2 ms (once in 200 readings), so it is read in a silence if there is one. */
		const int64_t now = sdr_uptime_ms();
		if (now - felt > (g.fill ? 5000 : 1000) && (!g.on || !UMTS_TURNS || ear.on)) {
			felt = now, temperature_sensor_get_celsius(sensor, &g.deg);
			if (g.on && g.deg >= hot_stop) g.stop = 2;
		}
		if (now - said < 5000) continue;
		said = now;
		if (!g.on) { if (!g.fill) P("umts_cell: silent (reset %d, %d C), %s. Start: s <seconds> <step> <barred> <options> [<IMSI> <K> <OPc>] ...\n", (int)esp_reset_reason(), (int)g.deg, UMTS_TURNS ? "one board" : "the sending board"); continue; }
		P("3g: %lu s, %d C, late %lu, at least %ld cycles left, heap %u; FACH %lu, up %lu, bad lines %lu; silences %lu, knocks %lu, messages %lu good (pilot %.1f dB), %lu bad, our own beside another's %lu of %lu\n",
		  (unsigned long)(g.k / 2500U), (int)g.deg, (unsigned long)g.late, (long)g.spare, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned long)umts_cell_count.fach, (unsigned long)umts_cell_count.up, (unsigned long)umts_cell_count.bad, (unsigned long)ear.turn, (unsigned long)ear.knocks,
		  (unsigned long)ear.good, (double)ear.db, (unsigned long)ear.bad, (unsigned long)ear.beside_good, (unsigned long)ear.beside);
	}
}

/* An idle cell waits quietly: the CPU at 80 MHz (240 for a run: every time in this file is in cycles of that). */
static void cpu_mhz(int mhz)
{
	rtc_cpu_freq_config_t c;
	if (rtc_clk_cpu_freq_mhz_to_config((uint32_t)mhz, &c)) rtc_clk_cpu_freq_set_config(&c);
}

/* The radio off, and a restart: idle with it on the chip stays at 75 C, and a radio switched off and on again was deaf. So every start is a first one. */
static void rest(void)
{
	esp_phy_disable(PHY_MODEM_WIFI);
	vTaskDelay(pdMS_TO_TICKS(200));
	esp_restart();
}

/* The chip's own fast RAM. (MALLOC_CAP_INTERNAL alone also gives the 8 KB of RTC RAM when the rest is short: 1.7 times slower.) */
static struct { unsigned size, largest; } lacks;	/* the first piece that was not to be had */
static void *room(size_t bytes)
{
	void *const p = heap_caps_aligned_alloc(16, bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
	if (!p && !lacks.size) lacks.size = (unsigned)bytes, lacks.largest = (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
	return p;
}

static int sending(uint32_t seconds, int step, int32_t ppb)
{
	size_t words = 0;
	if (lacks.size) return -ENOMEM;
	g.spare = g.lead_us = INT32_MAX, g.slots = seconds * 2500U, g.begin = true;
	while (g.begin || g.filled < ahead) vTaskDelay(1);
	int rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_tx_set_lpf(0, 0);
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_tx_set_gain(step);
	if (rc == 0 && UMTS_TURNS) {            /* the uplink's noise sets the ring's scale */
		struct esp_sdr_rx_burst noise;
		int dc_i = 0, dc_q = 0;
		rc = esp_sdr_rx_set_lpf(rx_lpf);
		if (rc == 0) rc = esp_sdr_rx_set_gain(rx_gain);
		if (rc == 0) rc = esp_sdr_set_freq(WCDMA_UL_MHZ);
		if (rc == 0) rc = esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, 16380, &noise, 0, 0, NULL);
		if (rc) return rc;
		const float unit = ear_rec_level(noise.words, 16380, &dc_i, &dc_q);
		if (unit < 0.12f) return P("3g: the receiver hears nothing (noise %.2f)\n", (double)unit), -ENODATA;
		rec->seg[0] = (uint8_t *)esp_sdr_rx_ring_bank(2), rec->len[0] = 4U * ESP_SDR_RX_RING, rec->len[1] = 0;
		ear_rec_init(rec, unit, dc_i, dc_q);
		ear.step = EAR_BYTE * (1.0 + 1e-9 * ppb);
		esp_sdr_fastlock_enable(1);     /* 2140 <-> 1950 MHz in 0.4 ms each way */
	}
	if (rc == 0) rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, WCDMA_DL_MHZ);
	if (rc) return rc;
	for (int b = 0; b < 3 && rc == 0; b++) {
		g.bank[b] = esp_sdr_tx_loop_buf(b, &words);
		if (!g.bank[b] || ((uintptr_t)g.bank[b] & 15U) || words < 16016) rc = -EFAULT;
	}
	const int64_t trim = wcdma_dl_trim_step(ppb, esp_sdr_get_lo_residual_hz());
	g.step = (int32_t)(trim / 10);
	if (trim > 5000000000LL || trim < -5000000000LL) rc = -ERANGE;   /* the seam would leave 84 .. 96 cycles */
	for (uint32_t target = 0; rc == 0;) {       /* a stream from each silence to the next; without silences one */
		const size_t counts[3] = {WCDMA_PLAYED, WCDMA_PLAYED, WCDMA_PLAYED};
		esp_sdr_tx_cpu_own();
		wcdma_dl_start(&cell, g.base / WCDMA_FRAME_BANKS), g.off = g.base % WCDMA_FRAME_BANKS;
		wcdma_dl_bank(&cell, g.off, g.bank[0]);
		wcdma_dl_bank(&cell, g.off + 1U, g.bank[1]);
		if (!g.on) {
			P("3g: %d MHz, step %d, %lu s, crystal %ld ppb, %d C, heap %u, largest piece %u: sending\n", WCDMA_DL_MHZ, step, (unsigned long)seconds, (long)ppb, (int)g.deg,
			  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
			target = sdr_cycles32() + sdr_us_to_cycles(20000), g.on = true;
		}
		const int32_t lead = (int32_t)(target - sdr_cycles32()) / 240;
		if (lead < g.lead_us) g.lead_us = lead;
		g.t = target, g.turn = false;
		rc = cell.missing ? -EAGAIN : esp_sdr_tx_fire_stream(counts, target, next_bank, NULL, &g.st);
		g.late += g.st.late + g.st.skipped;
		if (rc || !g.turn) break;
		rc = silence(&target);
		if (rc || g.stop) return rc;    /* the radio is in receive already */
	}
	esp_sdr_tx_loop_end();
	return rc;
}

static void cell_task(void *arg)
{
	(void)arg;
	/* A chip that comes from another image (a flash: reset by USB) may have its radio on; then it stays too hot for a start. */
	if (esp_reset_reason() != ESP_RST_SW && esp_sdr_init() == 0) rest();
	for (cpu_mhz(80);; wipe(typed, sizeof(typed)), start = false) {
		while (!start) vTaskDelay(pdMS_TO_TICKS(50));
		long v[4] = {0, 0, 1, 0};
		int32_t ppb = 0, starts = 0;
		char *p = typed + 1;
		bool right = true;
		for (int i = 0; i < 4; i++) { char *end; v[i] = strtol(p, &end, 10), right &= end != p, p = end; }
		const int cards = umts_cell_cards(p);
		if (!right || cards < 0 || v[0] < 1 || v[0] > seconds_most || v[1] < 0 || v[1] > step_most || (v[2] | 1) != 1 || (v[3] | (UMTS_TURNS ? 3 : 7)) != (UMTS_TURNS ? 3 : 7)) P("umts_cell: REFUSED: %s. Nothing is sent.\n", cards < 0 ? "a card is malformed, or not of a test network (001, 999), or not of the first one's" : "s <seconds> <step 0..8> <barred 1 or 0> <options 0..7> [<IMSI> <K> <OPc>] ...");
		else if (board_xtal_load(&ppb)) P("umts_cell: REFUSED: no crystal correction is stored on this board (cell_scan measures it). Nothing is sent.\n");
		else if (g.deg >= hot_start) P("umts_cell: REFUSED: the chip is at %d C, a run starts under %d. Nothing is sent.\n", (int)g.deg, hot_start);
		else if (!may_send) P("umts_cell: REFUSED: transmit not allowed in this build (menuconfig: umts_cell). Nothing is sent.\n");
		else {
			(void)board_value_load("umts_starts", &starts), (void)board_value_store("umts_starts", ++starts);
			set = (struct umts_cell_set){.barred = v[2], .big = v[3] & 1, .cipher = v[3] & 2, .fast = v[3] & 4, .starts = (uint16_t)starts};
			wipe(typed, sizeof(typed)), start = false;
			cpu_mhz(240);
			const uint32_t t = us();
			const int rc = sending((uint32_t)v[0], (int)v[1], ppb);
			g.on = g.fill = false;
			P("3g: silent after %lu s (%d: %s), %d C. Banks late %lu, built in at most %lu cycles, at least %ld before the deadline; back from a silence at least %ld us before the next bank, a run's samples taken in at most %lu cycles, answers too late %lu; "
			  "FACH %lu, paging %lu; heap at least %u, stack unused %u; not to be had: %u bytes (the largest free piece %u)\n", (unsigned long)((us() - t) / 1000000U), rc, g.late ? "STOPPED, a bank was late" : g.stop == 2 ? "STOPPED, TOO HOT" : g.stop ? "stopped by a key" : cell.missing ? "STOPPED, a frame was not coded in time" :
			  rc == -ENOMEM ? "STOPPED, no room for the tables" : rc ? "STOPPED, the driver's error" : "the time is over", (int)g.deg, (unsigned long)g.late, (unsigned long)g.most, (long)g.spare, (long)g.lead_us,
			  (unsigned long)ear.most, (unsigned long)g.missed, (unsigned long)umts_cell_count.fach, (unsigned long)umts_cell_count.pch,
			  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), (unsigned)uxTaskGetStackHighWaterMark(NULL), lacks.size, lacks.largest);
			rest();
		}
	}
}

void app_main(void)
{
	const temperature_sensor_config_t range = TEMPERATURE_SENSOR_CONFIG_DEFAULT(20, 100);
	size_t words;
	sdr_os_init();
	/* The tables first, before any task has its stack: the free RAM is in five pieces, and none has room for more than two of the 16 KB ones. The work
	 * space is a bank of the driver's (64 kbyte, never the heap's): nothing is in it before the first stream. */
	if (may_send) (void)wcdma_dl_init(&cell, psc, room, (double *)esp_sdr_tx_loop_buf(0, &words));
	if (may_send && UMTS_TURNS) rec = room(sizeof(*rec));
	/* (without a sensor no start: the heat could not end it) */
	g.deg = hot_stop;
	if (temperature_sensor_install(&range, &sensor) != ESP_OK || temperature_sensor_enable(sensor) != ESP_OK) P("umts_cell: no temperature sensor\n");
	else if (xTaskCreatePinnedToCore(core_task, "core", 8192, NULL, 5, NULL, 0) != pdPASS || (UMTS_TURNS && xTaskCreatePinnedToCore(ear_task, "ear", 6144, NULL, 4, NULL, 0) != pdPASS) ||
	         xTaskCreatePinnedToCore(cell_task, "cell", 8192, NULL, SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO, NULL, 1) != pdPASS)
		P("umts_cell: no memory for the tasks\n");
}
