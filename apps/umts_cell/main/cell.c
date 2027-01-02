/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* umts_cell: the ESP32-S3 as a small 3G (WCDMA) test cell (components/tower/umts): band 1, 2140 / 1950 MHz, scrambling code 173. Alone it is mouth and
 * ear by turns (turns.h): sign-in, texts, packets. Built as the sending one of two boards it never falls silent, hears by the other
 * board (ear.c) and has calls. It transmits only in a build with UMTS_CELL_ALLOW_TX, only after the start line
 *   s <seconds> <step> <barred> <options> [<IMSI> <K> <OPc>] ...
 * step: transmit power, 0 (weakest) to 8. barred 1: no phone may use it, for a look at the signal. options: 1: data in blocks of 488 bits, too,
 * 2: the cipher UEA1, 4: packets on a dedicated channel, 8: with 1: 360 bits, not 488; or their sum. Up to three cards of one test network (codes 001 and 999), never printed. It ends when the time is over, at a bank that was not sent in time, or at any key that begins none of umts_cell.h's lines. Then the board restarts, silent.
 * Core 1 sends and listens; core 0 codes the frames ahead and has the layers above, the console and the ear's arithmetic. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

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
#include "ear_dch.h"
#include "s3_lte_sec.h"		/* wipe() */
#include "sdr_os.h"
#include "tower_host.h"
#include "umts_cell.h"
#include "umts_line.h"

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
	half_banks = WCDMA_FRAME_BANKS * TURNS_HALF, back_us = 2850 /* the receive stream ends so long before the cell's next bank */,
	before_core = 6, after_core = 4,	/* the ear's priority: its bytes do not wait, the next frames do not wait for its long sums */
	channel_runs = 34 /* of the receive stream in the channel's silence, 0.23 ms each: the last one's samples are to be taken before the radio turns back */,
	places = 3 /* of 16 chips each, where a knock is looked for */, before = 8192 /* bytes of nothing before a message's stream: the message may begin 1.5 ms earlier */,
};

static struct wcdma_dl cell;
static struct {
	uint32_t *bank[3];
	struct esp_sdr_tx_stream_stats st;
	uint32_t slots;                          /* the time limit, in banks */
	int64_t acc;                             /* the crystal's error as seam lengths, */
	int32_t step;                            /* per bank, in 1e-8 cycles */
	volatile uint32_t k, filled;             /* the bank playing, counted from the first start; the frames before this one are coded */
	uint32_t base, t, off;                   /* this stream's bank 0 in that count, and in its frame; the cycle at which the bank playing began */
	volatile uint32_t ai;                    /* a knock was heard: this answer (wcdma_dl.aich) for the phone's next one */
	enum { KNOCK, MESSAGE, CHANNEL } kind;   /* of a silence: what it is for */
	uint8_t built;                           /* so many of the next stream's first banks are there already */
	volatile bool msg, turn, begin, fill, on;    /* the answer is taken: the message's silence comes; the stream ended for a silence; for core 0: a run begins; it codes; on air */
	volatile bool stop, ending;              /* a key; the phones have been told */
	uint32_t without, uncoded;               /* banks in a row, and in all, with something of a frame that was not coded in time: what the ring held is sent instead */
	uint32_t after;                          /* banks not sent because a turn took longer */
	uint32_t late, missed, most;             /* banks; answers that came too late for theirs; the most cycles a bank took to build */
	int32_t spare, lead_us;                  /* the least left before the driver's deadline; before a stream's start */
} g;
static struct umts_cell_set set;
static char typed[400];                      /* a line: three cards, or a packet's or a speech frame's hex */
static volatile bool start;                  /* it is a start line, for core 1 */

static uint32_t ms(void) { return (uint32_t)sdr_uptime_ms(); }
static uint32_t us(void) { return (uint32_t)esp_timer_get_time(); }
void umts_cell_random(void *to, size_t size) { esp_fill_random(to, size); }

static IRAM_ATTR void uncoded(void) { if (cell.missing) cell.missing = 0, g.without++, g.uncoded++; else g.without = 0; }

/* Called by the driver on core 1 when bank k has begun to play: builds bank k + 2 and says whether bank k + 1 is sent. A bank armed late was not sent
 * (the driver keeps it silent and counts it): then the cell ends. */
static IRAM_ATTR enum esp_sdr_tx_slot next_bank(void *user, uint32_t k, uint32_t deadline)
{
	const uint32_t t0 = sdr_cycles32();
	(void)user;
	g.k = g.base + k;
	const uint32_t next = g.k + 1U;
	if (g.st.late || g.st.skipped || g.without > 2500 || g.stop || next >= g.slots) return ESP_SDR_TX_SLOT_STOP;
	if (UMTS_TURNS) {
		const unsigned turns = cell.ring[next / WCDMA_FRAME_BANKS % WCDMA_RING].turns;
		const uint32_t h = (next + half_banks - (turns ? TURNS_DCH_LATER : 0)) % half_banks;     /* by the first table */
		cell.ai_slot = turns ? (TURNS_AICH + TURNS_DCH_LATER * 1536 / 5120) % 15 : TURNS_AICH;
		if (g.ai) {                             /* in time for the bank with the answer's first chip? If not, no answer and no silence for the message */
			if ((h + 1U) % half_banks <= BANK(TURNS_KNOCK + TURNS_ANSWER + 12800)) cell.aich = g.ai, g.msg = true;
			else g.missed++;
			g.ai = 0;
		}
		/* This bank is the last before a silence: the listening one (the second half's only if umts_cell_frame() has said so), the message's, or the channel's */
		g.turn = true;
		if (h == BANK(TURNS_FROM2) && g.msg) return g.kind = MESSAGE, ESP_SDR_TX_SLOT_STOP;
		if (!turns && h == BANK(TURNS_FROM) && (next / half_banks % 2U == 0 || umts_cell_two == next / (2 * half_banks) + 1U)) return g.kind = KNOCK, ESP_SDR_TX_SLOT_STOP;
		if (turns == 2 && next % WCDMA_FRAME_BANKS == TURNS_DCH_BANK && !g.msg) return g.kind = CHANNEL, ESP_SDR_TX_SLOT_STOP;
		g.turn = false;
	}
	wcdma_dl_bank(&cell, g.off + k + 2U, g.bank[(k + 2U) % 3U]);
	const int32_t trim = wcdma_dl_trim(&g.acc, 10LL * g.step);
	esp_sdr_tx_stream_extra = (uint32_t)(WCDMA_SEAM_CYCLES - (int32_t)ESP_SDR_SEAM_CYCLES + trim), g.t += (uint32_t)(WCDMA_BANK_CYCLES + trim);
	const uint32_t now = sdr_cycles32();
	if (now - t0 > g.most) g.most = now - t0;
	if ((int32_t)(deadline - now) < g.spare) g.spare = (int32_t)(deadline - now);
	uncoded();
	return ESP_SDR_TX_SLOT_PLAY;
}

/* The ear by turns. In a silence core 1 receives at the uplink frequency into a ring of 12.3 ms (the driver's third bank, free until the cell's first
 * bank plays again); core 0 looks for a knock where the timetable puts it, and reads the message slot by slot as it comes. */
static struct ear_rec *rec;
extern const struct ear_code umts_cell_code;	/* gen_code.py's, in the flash: read in order, 0.3 ms a silence at most; as bytes in RAM the search would lose more */
/* First for the knock, then for the message, at last to decode it: */
static union { int32_t e[1024 * EAR_SEGS + 32 * places + 1]; struct { struct ear_sym sym; struct ear_desk desk; }; uint8_t trace[EAR_TRACE] __attribute__((aligned(16))); union ear_dch_work channel; } work;
static struct ear_msg msg;
static struct {
	volatile uint32_t turn, dealt;      /* silences begun, dealt with */
	volatile bool on;                   /* the receive stream runs */
	volatile uint8_t kind;              /* g.kind of this silence */
	uint8_t runs;                       /* the channel's: taken */
	uint64_t t0;                        /* the stream's first sample, cycle count */
	uint32_t until;                     /* us: the ring is written over then (a core cannot use the other one's cycle count) */
	uint32_t knock, end, frame;         /* cycles: the first chip of the knock, or of the channel's first slot, by the timetable; the stream's end; the frame in which the silence began */
	double step;                        /* bytes a chip. The phone's chips are the cell's, which sends them at the true rate; the samples cannot be trimmed: a crystal 21.5 ppm off takes 2.1 chips over a message */
	uint32_t knocks, good, bad, most;      /* most: the cycles the stream's callback took (a run is 122,880) */
	float db, late;                     /* the last message's pilot; the last knock with a good message came so many chips after its place */
	struct { volatile uint8_t size; uint8_t b[UMTS_BIG]; } block;    /* for the core's task; size 0: free */
	char line[4][2 * DCH_UP + 8];       /* the same for what the channel brings (umts_line.h) */
	volatile uint8_t in, out;
	uint32_t late_turns;                /* silences that came while the ear was still at work */
	uint32_t lost, slow, skipped;       /* lines without room; silences whose bytes were not all read before the cell wanted its bank back; slots that were not in the ring */
} ear;

/* The first two banks of the stream after a silence, in this order. */
static IRAM_ATTR void first_bank(void)
{
	wcdma_dl_start(&cell, g.base / WCDMA_FRAME_BANKS), g.off = g.base % WCDMA_FRAME_BANKS;
	wcdma_dl_bank(&cell, g.off, g.bank[0]), g.built = 1;
}
static IRAM_ATTR void next_first(void)
{
	if (g.built == 0) first_bank();
	else if (g.built == 1) wcdma_dl_bank(&cell, g.off + 1U, g.bank[1]), g.built = 2;
}
static void settling(void) { if (g.kind == CHANNEL && !g.built) esp_sdr_tx_cpu_own(), next_first(); }        /* while the radio settles there is time for one */

static IRAM_ATTR bool heard(void *user, const uint32_t *w, uint32_t n, const uint32_t *more, uint32_t more_n, uint32_t until)
{
	const uint32_t t0 = sdr_cycles32();
	(void)user, (void)until;
	ear_rec_put(rec, w, n);
	if (more_n) ear_rec_put(rec, more, more_n);
	if (sdr_cycles32() - t0 > ear.most) ear.most = sdr_cycles32() - t0;
	if (ear.kind == CHANNEL) return g.stop || ++ear.runs == channel_runs;
	return g.stop || (int32_t)(sdr_cycles32() - ear.end) >= 0;
}

/* Waits until the ring has come to byte `to`; false: the silence was over before, or the ring has gone round. */
static bool come(double to)
{
	while (ear.on && (double)rec->count < to) {		/* (a tick is 1 ms: the channel's last slot may not wait so long) */
		if (ear.kind == CHANNEL && ear.runs + 4 > channel_runs) sdr_busy_wait_us(20);
		else vTaskDelay(1);
	}
	return (double)rec->count >= to && (double)rec->count - to < (double)rec->total - 6000.0;
}

/* The message's place: two streams' first samples lie between the knock and this ring, so up to a chip earlier and later is tried on the fourth slot; the
 * control part's power decides. */
static double fine(double at, int sig)
{
	float top = 0;
	int shift = 0;
	for (int d = -2; d <= 2; d++) {
		float pw = 0;
		ear_rach_slot(&umts_cell_code, rec, at + 0.5 * d * ear.step, ear.step, sig, 0, &work.sym, &work.desk);       /* (slot 0 sets the tables) */
		ear_rach_slot(&umts_cell_code, rec, at + 0.5 * d * ear.step, ear.step, sig, 3, &work.sym, &work.desk);
		for (int k = 30; k < 40; k++) pw += work.sym.zc[k][0] * work.sym.zc[k][0] + work.sym.zc[k][1] * work.sym.zc[k][1];
		if (pw > top) top = pw, shift = d;
	}
	return at + 0.5 * shift * ear.step;
}

static bool done(void)
{
	if (!ear_rach_end(&msg, work.trace)) return false;
	while (ear.block.size) vTaskDelay(1);
	memcpy(ear.block.b, msg.block, sizeof(msg.block)), ear.block.size = (uint8_t)(msg.size / 8);
	return true;
}

/* The phone on the dedicated channel (ear_dch.h), in the channel's silences. late: its chips after the timetable. */
static struct { struct ear_dch d; bool found; float late, snr; uint32_t last, now, frames, good, bad; unsigned tries; bool heard; } ch;	/* now: the frame just heard; last: the one before it */

static void say(char kind, const uint8_t *data, unsigned size)
{
	if ((uint8_t)(ear.in - ear.out) >= 4) { ear.lost++; return; }
	(void)umts_line_hex(ear.line[ear.in % 4U], kind, data, size), ear.in = (uint8_t)(ear.in + 1);
}

/* The phone's slots in this silence, and nothing else: the ring is the cell's again soon. zero: the byte where the first begins by the timetable, perhaps before
 * the ring's first. Or, as long as it is not found: is it there? */
static void slots(double zero, double step)
{
	struct ear_dch *const d = &ch.d;
	const uint32_t f = ear.frame;
	ch.heard = false;
	if (umts_cell_look == 2) umts_cell_look = 1, ch.found = false;
	if (!umts_cell_look) return;
	ear_dch_values(&work.channel);
	if (!ch.found) {      /* where its last knock was, or up to 6 chips beside? Three places in each silence, in the second slot; then the best in the third */
		float best = 0;
		double at = 0;
		ch.frames += d->frames, ch.good += d->blocks, ch.bad += d->lost;
		ear_dch_init(d, &dch_up[DCH_PACKETS]), d->w = &work.channel, d->step = step, d->sure = true;
		if (!come(zero + (2560.0 + 1536.0 + 24.0) * step)) return;
		for (int i = 0; i < 3; i++, ch.tries++) {
			const unsigned n = ch.tries % 13U;
			const double off = ear.late + (n & 1U ? 1.0 : -1.0) * ((n + 1U) / 2U);
			const float q = ear_dch_find(&umts_cell_code, rec, d, zero + (2560.0 + off) * step, TURNS_DCH_SLOT + 1);
			if (q > best) best = q, at = off;
		}
		if (best > 0.6f && come(zero + (2.0 * 2560.0 + 1536.0 + 24.0) * step)) best = ear_dch_find(&umts_cell_code, rec, d, zero + (2.0 * 2560.0 + at) * step, TURNS_DCH_SLOT + 2);
		if (best > 0.6f) ch.found = true, ch.late = (float)at, ch.last = f, ch.snr = 0;
		return;
	}
	if ((int32_t)(f - ch.last) <= 0) return;        /* this one was done already: the ear had come so late for the last silence that it took this one for it */
	d->step = step, d->slot = 15U * (f % 256U) + TURNS_DCH_SLOT, d->at = zero + (double)ch.late * step;
	for (int s = TURNS_DCH_SLOT; s <= TURNS_DCH_LAST; s++) {
		if (d->at >= 1.0 && come(d->at + 2562.0 * step + 4.0)) ch.heard |= ear_dch_slot(&umts_cell_code, rec, d);
		else ear_dch_skip(d), ear.skipped++;
	}
	ch.late = (float)((d->at - zero) / step) - (TURNS_DCH_LAST - TURNS_DCH_SLOT + 1) * 2560.0f, ch.now = f;
	ear.slow += (int32_t)(us() - ear.until) > 0;
}

static void blocks(void) { ear_dch_end(&ch.d), ear_dch_say(&ch.d, say); }

/* What they bring: later, for the cell's next frames go before it. */
static void brought(void)
{
	struct ear_dch *const d = &ch.d;
	if (!ch.heard) return;
	if (ch.now - ch.last > 64) ch.last = ch.now - 1;
	while (++ch.last != ch.now) if (dch_ul_miss(&d->rx, d->cfn = ch.last % 256U), ch.last % 4U == 3) blocks();      /* (the frames that were sent whole, or not heard) */
	ear_dch_soft(d), ch.snr += d->snr_db / 25.0f;
	if (d->bad >= 8 || (d->frames < 4 && d->bad)) ch.found = false;        /* (at the start: it was noise) */
	if (d->frames == 3) ch.snr = d->snr_db;		/* at once, so that the cell knows of it */
	if ((d->frames == 3 || d->frames % 25 == 24) && (uint8_t)(ear.in - ear.out) < 4) (void)umts_line_end(ear.line[ear.in % 4U], sprintf(ear.line[ear.in % 4U], "v %d", (int)lroundf(ch.snr))), ear.in = (uint8_t)(ear.in + 1), ear.db = ch.snr, ch.snr = 0;
	blocks();
}

static void ear_task(void *arg)
{
	struct ear_hit best = {.ratio = 0};                         /* the knock, kept to the message's silence */
	double at = 0;                                              /* its byte in the ring */
	float late = TURNS_LATE;                                    /* so many chips after its place */
	uint32_t t0 = 0;                                            /* that stream's first sample */
	(void)arg;
	for (uint32_t turn = 0;; ear.late_turns += ear.turn - turn > 1, ear.dealt = turn) {	/* (silences that it came too late for are left out) */
		vTaskPrioritySet(NULL, before_core);
		while (ear.dealt == ear.turn || (ear.on && rec->count <= (ear.kind == MESSAGE ? before : 0U))) vTaskDelay(1);
		turn = ear.turn;
		const double step = ear.step;
		const bool channel = ear.kind == CHANNEL;
		const bool knock = ear.kind == KNOCK || (channel && ear.frame % TURNS_HALF == 7);
		if (channel) slots(((double)(int32_t)(ear.knock - (uint32_t)ear.t0) / 15.0 + 0.5) / 3.0, step);
		if (channel && !knock) { vTaskPrioritySet(NULL, after_core), brought(); continue; }
		if (knock) {
			const double zero = ((double)(int32_t)(ear.knock - (uint32_t)ear.t0) / 15.0 + 0.5) / 3.0;   /* the byte where the knock begins by the timetable */
			const double from = zero + ((channel ? TURNS_KNOCK + TURNS_DCH_LATER * 1536 - 7 * WCDMA_FRAME - 1024 - TURNS_DCH_SLOT * WCDMA_SLOT : 0) + TURNS_LATE - 8 * places) * step;
			best.ratio = 0;
			if (from < 0 || !come(from + (512.0 * EAR_SEGS + 16.0 * places + 24.0) * step)) { if (channel) brought(); continue; }
			const int only = channel ? places / 2 : -1;     /* (beside the channel the middle place alone, 8 chips to both sides: a third of 7.7 ms) */
			ear_rec_front(rec, from + (channel ? 16.0 * only : 0.0) * step, step, 1024 * EAR_SEGS + 32 * (channel ? 1 : places) + 1, work.e);      /* all places in one piece: the ring is the cell's again soon */
			vTaskPrioritySet(NULL, after_core);
			for (int i = channel ? only : 0; i < (channel ? only + 1 : places); i++) {
				struct ear_hit hit;
				ear_prach(&umts_cell_code, work.e + 32 * (channel ? 0 : i), 33, &hit);
				if (hit.ratio > best.ratio) best = hit, at = from + (16.0 * i + 0.5 * hit.at) * step;
			}
			if (best.ratio > (channel ? EAR_SURE : EAR_KNOCK) && best.sig == WCDMA_RACH_SIGNATURE) {
				late = (float)((at - from) / step) + TURNS_LATE - 8 * places;
				ear.knocks++, umts_cell_heard = ms() | 1U, t0 = (uint32_t)ear.t0;
				if (channel || turns_answered(ear.frame)) g.ai = 16U | (uint32_t)best.sig;     /* the answer goes to the phone's next knock */
			} else best.ratio = 0;
			if (channel) brought();
			continue;
		}
		if (best.ratio <= 0) continue;
		const double on = (double)(int32_t)(t0 - (uint32_t)ear.t0) / 45.0 + (TURNS_ANSWER + WCDMA_MSG_AT) * step + before;     /* from the knock's byte then to the message's now */
		at += on;
		if (come(at + (2560.0 * 4 + 1.0) * step + 2.0)) at = fine(at, best.sig);
		int s = 0;
		for (; s < EAR_SLOTS && come(at + 2560.0 * (s + 1) * step + 2.0); s++) ear_rach_slot(&umts_cell_code, rec, at, step, best.sig, s, &work.sym, &work.desk);
		vTaskPrioritySet(NULL, after_core);
		if (s == EAR_SLOTS) ear_rach_soft(&work.sym, &msg);	/* before the decoder's work space lies over it */
		const bool good = s == EAR_SLOTS && done();
		if (good) ear.late = late;
		ear.good += good, ear.bad += !good, ear.db = msg.snr_db;
	}
}

/* A silence: from bank `at` on, whose time has just come. Listens, and returns with g set for the stream after it; *target: the cycle of its first sample. */
static int silence(uint32_t *target)
{
	const uint32_t at = g.k + 1U;
	const bool message = g.kind == MESSAGE, channel = g.kind == CHANNEL;
	const int banks = message ? BANK(TURNS_TO2) - BANK(TURNS_FROM2) : channel ? TURNS_DCH_BANKS : BANK(TURNS_TO) - BANK(TURNS_FROM);
	ear.knock = g.t + (uint32_t)(channel ? 1024 + TURNS_DCH_SLOT * WCDMA_SLOT - 384 - TURNS_DCH_BANK * 1536 + 1536 : TURNS_KNOCK - TURNS_FROM + 1536) * 125U / 2U, ear.frame = at / WCDMA_FRAME_BANKS;
	for (int i = 0; i <= banks; i++) g.t += (uint32_t)(WCDMA_BANK_CYCLES + wcdma_dl_trim(&g.acc, 10LL * g.step));     /* g.t: when the last bank began */
	*target = g.t, g.base = at + (uint32_t)banks, g.k = g.base;   /* (core 0 codes the frames after the silence meanwhile) */
	int rc = esp_sdr_tx_loop_end_on(WCDMA_UL_MHZ);
	const int32_t ppb = esp_sdr_get_freq_corr_ppb();	/* follows the temperature: the carrier of the banks to come, and their time */
	g.step = (int32_t)(wcdma_dl_trim_step(ppb, esp_sdr_lo_residual_at_hz(WCDMA_DL_MHZ)) / 10), ear.step = EAR_BYTE * (1.0 + 1e-9 * ppb);
	rec->at = rec->count = message ? before : 0, rec->acc_i = rec->acc_q = rec->have = 0;
	for (uint32_t i = 0; message && i < before; i++) rec->seg[0][i] = i & 1U ? 0x88 : 0;      /* no level, no offset */
	if (message) g.msg = false;
	ear.kind = (uint8_t)g.kind, ear.runs = 0, esp_sdr_rx_stream_run = ESP_SDR_RX_STREAM_RUN;
	if (channel) esp_sdr_rx_stream_run = (ear.knock + ((TURNS_DCH_LAST - TURNS_DCH_SLOT + 1U) * WCDMA_SLOT + 80U) * 125U / 2U - sdr_cycles32()) / (15U * channel_runs) / 16U * 16U + 16U;     /* until 0.02 ms after the last slot */
	ear.until = us() + (uint32_t)((int32_t)(*target - sdr_cycles32()) / 240), ear.end = *target - sdr_us_to_cycles(back_us), ear.on = true, ear.turn = ear.turn + 1;
	if (rc == 0) rc = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, &ear.t0, heard, NULL);
	ear.on = false;
	if (rc || g.stop) return rc;
	esp_sdr_tx_settle_work = settling;
	return esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, WCDMA_DL_MHZ);
}

/* What is typed, and what the PC sends beside the internet's packets: lines. */
static void type(uint8_t ch)
{
	static size_t len;
	if (g.on && !len && ch > ' ' && !strchr(UMTS_TURNS ? "t" : "thoeruvd", ch)) { if (!g.ending && (g.ending = umts_cell_end())) g.slots = g.k + 5000; else g.stop = 1; }	/* any other key: off at once; or 2 s later, when there is a phone to be told */
	if (start) return;
	if (ch != '\r' && ch != '\n') { if (len < sizeof(typed) - 1) typed[len++] = (char)ch; return; }
	typed[len] = 0, len = 0;
	if (!g.on && typed[0] == 's') start = true;
	else if (g.on && typed[0]) (void)umts_cell_line(typed, ms());
}

static struct { unsigned size, largest; } lacks;	/* the first piece that was not to be had */

/* Core 0: the system information, the frames ahead of the sender, the lines and blocks that come, and a line now and then while it sends. */
static void core_task(void *arg)
{
	int64_t said = 0;
	(void)arg;
	tower_host_console = type;
	for (;; vTaskDelay(pdMS_TO_TICKS(5))) {
		if (g.begin) umts_cell_begin(&cell, &set), g.filled = 0, g.fill = true, g.begin = false;
		if (g.on && !g.ending && g.filled * WCDMA_FRAME_BANKS + 4000U > g.slots) g.ending = true, (void)umts_cell_end();
		while (g.fill && (int32_t)(g.filled - (g.k + 2U) / WCDMA_FRAME_BANKS) < ahead) umts_cell_frame(g.filled, ms()), g.filled++;
		(void)tower_host_down((const uint8_t[4]){0}, NULL, 0);		/* reads the port */
		if (ear.block.size) umts_cell_up(ear.block.b, ear.block.size, ms()), ear.block.size = 0;
		for (; ear.out != ear.in; ear.out = (uint8_t)(ear.out + 1)) (void)umts_cell_line(ear.line[ear.out % 4U], ms());
		const int64_t now = sdr_uptime_ms();
		if (now - said < 5000) continue;
		said = now;
		if (!g.on && !g.fill && lacks.size) { P("umts_cell: NO MEMORY: %u bytes wanted, the largest free piece has %u. It cannot start.\n", lacks.size, lacks.largest); continue; }
		if (!g.on) { if (!g.fill) P("umts_cell: silent (reset %d), %s. Start: s <seconds> <step> <barred> <options> [<IMSI> <K> <OPc>] ...\n", (int)esp_reset_reason(), UMTS_TURNS ? "one board" : "the sending board"); continue; }
		P("3g: %lu s, late %lu, at least %ld cycles left, heap %u; FACH %lu, up %lu, bad lines %lu; silences %lu, knocks %lu, messages %lu good (pilot %.1f dB), %lu bad; channel: %lu frames, %lu blocks good, %lu bad, %lu lines lost, slow %lu, silences left out %lu, slots missed %lu, banks after a turn %lu, without their frame %lu\n",
		  (unsigned long)(g.k / 2500U), (unsigned long)g.late, (long)g.spare, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
		  (unsigned long)umts_cell_count.fach, (unsigned long)umts_cell_count.up, (unsigned long)umts_cell_count.bad, (unsigned long)ear.turn, (unsigned long)ear.knocks,
		  (unsigned long)ear.good, (double)ear.db, (unsigned long)ear.bad, (unsigned long)(ch.frames + ch.d.frames), (unsigned long)(ch.good + ch.d.blocks), (unsigned long)(ch.bad + ch.d.lost), (unsigned long)ear.lost, (unsigned long)ear.slow, (unsigned long)ear.late_turns, (unsigned long)ear.skipped, (unsigned long)g.after, (unsigned long)g.uncoded);
	}
}

/* An idle cell waits quietly: the CPU at 80 MHz (240 for a run: every time in this file is in cycles of that). */
static void cpu_mhz(int mhz)
{
	rtc_cpu_freq_config_t c;
	if (rtc_clk_cpu_freq_mhz_to_config((uint32_t)mhz, &c)) rtc_clk_cpu_freq_set_config(&c);
}

/* The radio off, and a restart: a radio switched off and on again was deaf. So every start is a first one. */
static void rest(void)
{
	esp_phy_disable(PHY_MODEM_WIFI);
	vTaskDelay(pdMS_TO_TICKS(200));
	esp_restart();
}

/* The chip's own fast RAM. (MALLOC_CAP_INTERNAL alone also gives the 8 KB of RTC RAM when the rest is short: 1.7 times slower.) */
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
	if (UMTS_TURNS) board_xtal_watch(ppb, esp_sdr_follow_ppb);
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
		ear.step = EAR_BYTE * (1.0 + 1e-9 * ppb), ear.late = TURNS_LATE;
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
		/* A turn that took 1.2 ms more (the chip is warmer, the driver has searched its setting anew): the stream begins some banks later. */
		for (; g.on && (int32_t)(target - sdr_cycles32()) < (int32_t)sdr_us_to_cycles(50U + (2U - g.built) * 260U); target = g.t, g.built = 0, g.after++) g.t += (uint32_t)(WCDMA_BANK_CYCLES + wcdma_dl_trim(&g.acc, 10LL * g.step)), g.k = ++g.base;
		esp_sdr_tx_cpu_own();
		while (g.built < 2) next_first();
		g.built = 0;
		if (!g.on) {
			P("3g: %d MHz, step %d, %lu s, crystal %ld ppb, heap %u, largest piece %u: sending\n", WCDMA_DL_MHZ, step, (unsigned long)seconds, (long)ppb,
			  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
			target = sdr_cycles32() + sdr_us_to_cycles(20000), g.on = true;
		}
		const int32_t lead = (int32_t)(target - sdr_cycles32()) / 240;
		if (lead < g.lead_us) g.lead_us = lead;
		g.t = target, g.turn = false;
		uncoded();
		rc = g.without > 2500 ? -EAGAIN : esp_sdr_tx_fire_stream(counts, target, next_bank, NULL, &g.st);
		const uint32_t missed = g.st.late + g.st.skipped + (rc == -ETIME);
		g.late += missed;
		if (UMTS_TURNS && missed && (rc == 0 || rc == -ETIME) && !g.stop && g.late < 2500) {	/* an interrupt came between: that bank was silent, or the stream's first. A new stream, as after a silence: 1 ms, not the cell's end */
			g.t += (uint32_t)(WCDMA_BANK_CYCLES + wcdma_dl_trim(&g.acc, 10LL * g.step)), target = g.t;
			g.base = g.k + 1U, g.k = g.base, g.kind = KNOCK;
			rc = esp_sdr_tx_loop_end_on(WCDMA_UL_MHZ);
			if (rc == 0) rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, WCDMA_DL_MHZ);
			continue;
		}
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
	/* A chip that comes from another image (a flash: reset by USB) may have its radio on. */
	if (esp_reset_reason() != ESP_RST_SW && esp_sdr_init() == 0) rest();
	for (cpu_mhz(80);; wipe(typed, sizeof(typed)), start = false) {
		while (!start) vTaskDelay(pdMS_TO_TICKS(50));
		long v[4] = {0, 0, 1, 0};
		int32_t ppb = 0, starts = 0;
		char *p = typed + 1;
		bool right = true;
		for (int i = 0; i < 4; i++) { char *end; v[i] = strtol(p, &end, 10), right &= end != p, p = end; }
		const int cards = umts_cell_cards(p);
		if (!right || cards < 0 || v[0] < 1 || v[0] > seconds_most || v[1] < 0 || v[1] > step_most || (v[2] | 1) != 1 || (v[3] | 15) != 15) P("umts_cell: REFUSED: %s. Nothing is sent.\n", cards < 0 ? "a card is malformed, or not of a test network (001, 999), or not of the first one's" : "s <seconds> <step 0..8> <barred 1 or 0> <options 0..15> [<IMSI> <K> <OPc>] ...");
		else if (board_xtal_load(&ppb)) P("umts_cell: REFUSED: no crystal correction is stored on this board (cell_scan measures it). Nothing is sent.\n");
		else if (!may_send) P("umts_cell: REFUSED: transmit not allowed in this build (menuconfig: umts_cell). Nothing is sent.\n");
		else {
			(void)board_value_load("umts_starts", &starts), (void)board_value_store("umts_starts", ++starts);
			set = (struct umts_cell_set){.barred = v[2], .big = v[3] & 1 ? v[3] & 8 ? 1 : 2 : 0, .cipher = v[3] & 2, .fast = v[3] & 4, .step = (int8_t)v[1], .starts = (uint16_t)starts};
			wipe(typed, sizeof(typed)), start = false;
			cpu_mhz(240);
			const uint32_t t = us();
			const int rc = sending((uint32_t)v[0], (int)v[1], ppb);
			g.on = g.fill = false;
			P("3g: silent after %lu s (%d: %s). Banks late %lu, built in at most %lu cycles, at least %ld before the deadline; back from a silence at least %ld us before the next bank, a run's samples taken in at most %lu cycles, answers too late %lu; "
			  "FACH %lu, paging %lu; heap at least %u, stack unused %u; not to be had: %u bytes (the largest free piece %u)\n", (unsigned long)((us() - t) / 1000000U), rc, g.late && (!UMTS_TURNS || g.late >= 2500) ? "STOPPED, a bank was late" : g.stop ? "stopped by a key" : g.without > 2500 ? "STOPPED, for a second no frame was coded in time" :
			  rc == -ENOMEM ? "STOPPED, no room for the tables" : rc ? "STOPPED, the driver's error" : "the time is over", (unsigned long)g.late, (unsigned long)g.most, (long)g.spare, (long)g.lead_us,
			  (unsigned long)ear.most, (unsigned long)g.missed, (unsigned long)umts_cell_count.fach, (unsigned long)umts_cell_count.pch,
			  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), (unsigned)uxTaskGetStackHighWaterMark(NULL), lacks.size, lacks.largest);
			rest();
		}
	}
}

void app_main(void)
{
	size_t words;
	sdr_os_init();
	/* The tables first, before any task has its stack: the free RAM is in five pieces, and none has room for more than two of the 16 KB ones. The work
	 * space is a bank of the driver's (64 kbyte, never the heap's): nothing is in it before the first stream. */
	if (may_send) (void)wcdma_dl_init(&cell, psc, room, (double *)esp_sdr_tx_loop_buf(0, &words));
	if (may_send && UMTS_TURNS) rec = room(sizeof(*rec));
	if (xTaskCreatePinnedToCore(core_task, "core", 8192, NULL, before_core - 1, NULL, 0) != pdPASS || (UMTS_TURNS && xTaskCreatePinnedToCore(ear_task, "ear", 6144, NULL, before_core, NULL, 0) != pdPASS) ||
	         xTaskCreatePinnedToCore(cell_task, "cell", 5120 /* (it uses 2,100) */, NULL, SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO, NULL, 1) != pdPASS)
		lacks.size = 8192, lacks.largest = (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);      /* said by the task that is there */
}
