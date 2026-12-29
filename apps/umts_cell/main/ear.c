/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The hearing one of two boards of a 3G test cell (cell.c is the other), receive only. It starts by itself: finds the cell's slots in a stored capture at
 * 2140 MHz, then hears at 1950 MHz without a hole: each random access message is read while it comes and printed as a line of umts_line.h. While nothing
 * is received the ear sleeps: a run of the stream (0.512 ms) is only looked at, and core 1 halts between two runs. At the key S or D it looks for a phone on the
 * dedicated channel of a call or of packets, follows it and prints its blocks, until the phone is gone for 160 ms.
 * Core 1 has the stream, core 0 the arithmetic. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "board_xtal.h"
#include "ear_dch.h"
#include "sdr_os.h"
#include "umts_line.h"
#include "umts_rrc.h"		/* UMTS_PSC */
#include "wcdma_rx.h"

#define P sdr_console_printf
enum { SPAN = 46080, BANK = 16380, GAIN = 70, LPF = 63 /* +-6.5 MHz: the 16 MS/s capture has no filter of its own */, SLEEP_US = 48 /* core 1 wakes so long before the next run */,
       STREAM = 8 * 16000000 / ESP_SDR_RX_STREAM_RUN /* the runs of a stream: 8 s; then the cell is looked at again, if no message has kept the time */,
       HOLD = 12 /* quiet runs until the ear sleeps: a message comes 4.3 ms after its knock's end */, FIRST = 8 /* runs kept at a stream's start, for the floor */, RUN = 2731 /* a run's bytes */ };
#define RISE 2.2f			/* times the floor: a run over it wakes the ear */
static const double SLOT = 160000.0, CHIP = 62.5;       /* in cycles of the 240 MHz counter; a sample is 15, a byte of the ring 45 */

/* One after the other: the slot search's state, the work space; the recorder's second piece of ring and the decoder's work space. */
static union {
	struct wcdma_rx rx;
	struct ear_work wk;
	struct {
		uint8_t rec[41000];         /* with the driver's third bank a ring of 20 ms */
		union { int32_t e[1024 * EAR_SEGS + 40]; struct { struct ear_sym sym; struct ear_desk desk; }; uint8_t trace[EAR_TRACE] __attribute__((aligned(16))); struct ear_dch dch; };
	} live;
} u;
static struct ear_msg msg;
static struct ear_code *code;
static struct ear_rec *rec;
static uint32_t *zi, *zq;               /* a frame of the cell's scrambling code */
static int32_t ppb;                     /* our crystal's correction, trimmed to the cell */

/* The cell as followed: a slot's start (cycle count) and number, its clock against ours. */
static struct { uint64_t t; int slot, have; double rho; } cell;
static float chips;                     /* the last good message's knock: chips after the slot's start as counted */
static struct {
	volatile bool on, call;         /* the stream runs; a dedicated channel is looked for or followed */
	volatile uint32_t put, got, trig[4];    /* messages begun (stream), dealt with (decoder); where each began */
	uint64_t t0;                    /* the stream's first sample */
	uint32_t runs, hold, wakes, awake, from;        /* runs still to stay awake; the byte at which the ear woke last */
	int64_t heard;                  /* when the last good message came */
	uint32_t good, bad;
} ear;

static int tune(uint32_t mhz)
{
	const int rc = esp_sdr_set_freq(mhz);
	sdr_busy_wait_us(3000);         /* the PLL settles */
	return rc == -ERANGE ? 0 : rc;
}

static void copy(const void *capture, uint32_t from, uint32_t count, uint32_t *out) { esp_sdr_rx_span_copy(capture, from, count, out); }

/* One stored capture of the cell. true: its place, clock and carrier are known: go and listen. */
static bool find_cell(void)
{
	static struct esp_sdr_rx_span span;
	struct ear_cell c;
	int rc = tune(WCDMA_DL_MHZ);
	if (rc == 0) rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 0, NULL, NULL, &span);
	if (rc) return P("ear: capture %d\n", rc), false;
	memset(&u.rx, 0, sizeof(u.rx));
	u.rx.carrier_hz = 1e6f * WCDMA_DL_MHZ;
	wcdma_rx_reset(&u.rx);
	for (unsigned s = 0; s < span.segs; s++) wcdma_rx_feed(&u.rx, span.seg[s].words, (int)span.seg[s].count);
	const int64_t t_slot = u.rx.t_slot;
	const float coarse = u.rx.freq_hz;
	if (u.rx.stage == WCDMA_SEARCH || !ear_sync_find(zi, zq, copy, &span, span.count, t_slot, coarse, &u.wk, &c) || c.ratio < 3.0f) return P("ear: no cell\n"), false;
	const uint64_t t = span.t0 + (uint64_t)llround(15.0 * c.t);
	if (cell.have) {                /* the clock: from the capture before */
		const double d = (double)(int64_t)(t - cell.t);
		const long long n = llround(d / (SLOT * (1.0 + cell.rho)));
		const double r = d / (SLOT * (double)n) - 1.0;
		if ((int)((cell.slot + n) % 15) != c.slot || fabs(r) > 100e-6) cell.have = 0, cell.rho = 0;      /* another start of the cell */
		else cell.rho = r;
	}
	cell.t = t, cell.slot = c.slot;
	const float off = c.hz + (float)esp_sdr_get_lo_residual_hz();       /* the cell's carrier minus the frequency our LO was asked for */
	if (fabsf(off) > 150.0f) ppb -= (int32_t)lroundf(off / (1e-3f * WCDMA_DL_MHZ)), (void)esp_sdr_set_freq_corr_ppb(ppb);
	return cell.have++ > 0;
}

/* The recorder in the receive stream, on core 1. */
static IRAM_ATTR bool on_run(void *user, const uint32_t *w, uint32_t n, const uint32_t *more, uint32_t more_n, uint32_t until)
{
	(void)user, (void)until;
	if (!ear.hold && !ear.call) {           /* asleep: the cheap look */
		uint32_t sum = 0;
		const uint32_t k = ear_rec_look(rec, w, n, &sum) + ear_rec_look(rec, more, more_n, &sum);
		if ((float)sum > RISE * rec->floor * (float)k) {        /* a knock may have begun in the run before and then lacks its first 0.26 ms at most */
			ear.from = rec->count, ear.wakes++, ear.hold = HOLD;
			ear_rec_blank(rec, rec->count < RUN ? rec->count : RUN);
		} else {
			ear_rec_skip(rec, w, n);
			if (more_n) ear_rec_skip(rec, more, more_n);
			rec->sum += sum, rec->n += k;
		}
	}
	if (ear.hold || ear.call) {
		ear_rec_put(rec, w, n);
		if (more_n) ear_rec_put(rec, more, more_n);
	}
	const bool begun = ear_rec_run(rec);
	if (ear.call) rec->rose = false, rec->loud = 0, ear.hold = HOLD;         /* a dedicated channel is loud all the time: no message begins */
	else if (begun) ear.trig[ear.put & 3U] = rec->trig, ear.put = ear.put + 1;
	if (rec->rose || rec->loud || rec->last > RISE * rec->floor) ear.hold = HOLD;
	else if (ear.hold) ear.hold--;
	ear.awake += ear.hold != 0;
	/* nothing that has begun is cut off, unless it never ends */
	return ++ear.runs >= STREAM && !ear.call && ((!rec->rose && !rec->loud && ear.put == ear.got) || ear.runs >= 2 * STREAM);
}

/* Waits until the ring has come to byte `to`; false: the stream was over before, or the ring has gone round. */
static bool come(double to)
{
	while (ear.on && (double)rec->count < to) vTaskDelay(1);
	return (double)rec->count >= to && (double)rec->count - to < (double)rec->total - 6600.0;
}

static double step(void) { return EAR_BYTE * (1.0 + cell.rho); }         /* bytes a chip */
static double slot_at(long long k) { return ((double)(int64_t)(cell.t - ear.t0) / 15.0 + 0.5) / 3.0 + (double)k * SLOT * (1.0 + cell.rho) / 45.0; }        /* the byte where slot k after cell.slot begins */

static void say(char kind, const uint8_t *data, unsigned size)
{
	char line[2 * DCH_UP + 8];
	(void)sdr_console_write(line, (size_t)umts_line_hex(line, kind, data, size));
}

/* A message has begun at about byte trig (the stream said so 2.6 to 3.1 ms into it): its knock is looked for at the slot starts, as the cell counts,
 * WCDMA_MSG_AT chips before (-8 .. +8 chips); then the message slot by slot as the ring fills, and the line. */
static void message(void)
{
	const double chip = step(), rose = (double)ear.trig[ear.got & 3U] - WCDMA_MSG_AT * chip;        /* the knock began 0.35 ms before this, or up to 0.52 ms after */
	const double kept = (double)ear.from - RUN;        /* the ring holds the stream from here on */
	struct ear_hit hit, best = {.ratio = 0};
	double at = 0;
	long long found = 0;
	for (long long k = (long long)ceil((rose - 1900.0 - slot_at(0)) / (WCDMA_SLOT * chip)); slot_at(k) - 8.0 * chip <= rose + 2800.0; k++) {
		const double p = slot_at(k) - 8.0 * chip;
		if (p < 0 || p < kept || (double)rec->count - p > (double)rec->total - 3000.0) continue;
		ear_rec_front(rec, p, chip, 1024 * EAR_SEGS + 33, u.live.e);
		ear_prach(code, u.live.e, 33, &hit, 0, NULL);
		if (hit.ratio > best.ratio) best = hit, at = p + 0.5 * hit.at * chip, found = k;
	}
	int s = 0;
	if (best.ratio > EAR_KNOCK) for (; s < EAR_SLOTS && come(at + (WCDMA_MSG_AT + 2560.0 * (s + 1)) * chip + 2.0); s++) ear_rach_slot(code, rec, at + WCDMA_MSG_AT * chip, chip, best.sig, s, &u.live.sym, &u.live.desk);
	if (s == EAR_SLOTS && (ear_rach_soft(&u.live.sym, &msg), ear_rach_end(&msg, u.live.trace))) {
		say('r', msg.block, (unsigned)msg.size / 8U);
		/* the phone's time is the cell's: the slots are set by it (half of what it says, less the phone's own 0.25 chips) */
		const float late = (float)((at - slot_at(found)) / chip);
		cell.t += (uint64_t)(int64_t)lround(0.5 * ((double)late - 0.25) * CHIP), chips = 0.5f * late + 0.125f;
		ear.heard = sdr_uptime_ms(), ear.good++;
	} else ear.bad++;
	ear.got = ear.got + 1;
}

/* The dedicated channel in the newest three whole slots of the ring, as the cell counts them, 1024 chips later (25.211 7.6.3) and as late as the last knock
 * was: the first 6 chips to both sides, the other two where it was best. */
static bool find_channel(struct ear_dch *d)
{
	const double chip = step(), later = 1024.0 + (double)chips;
	const long long k = (long long)floor(((double)rec->count - slot_at(0) - (later + 2560.0 + 16.0) * chip) / (WCDMA_SLOT * chip)) - 2;
	const double p = slot_at(k) + later * chip;
	const int slot = (int)(((cell.slot + k) % 15 + 15) % 15);
	float best = 0, per = 0;
	int at = 0;
	if (p < 16.0 * chip) return false;
	d->step = chip;
	for (int off = -12; off <= 12; off++) {
		const float q = ear_dch_find(code, rec, d, p + 0.5 * off * chip, slot);
		if (q > best) best = q, at = off, per = d->per;
	}
	for (int more = 1; more < 3; more++) {   /* (noise: 5 of 100 slots look like one, with any carrier) */
		if (best <= 0.6f) return false;
		best = ear_dch_find(code, rec, d, p + (0.5 * at + 2560.0 * more) * chip, (slot + more) % 15);
		if (fabsf(d->per - per) > 0.004f) return false;
	}
	d->at = p + (0.5 * at + 3.0 * 2560.0) * chip, d->per = per, d->slot = (uint32_t)slot + 3U;      /* (the frame's number: ear_dch.c finds it) */
	d->bad = d->seen = d->slots = 0, d->frames = 0;
	return best > 0.6f;
}

/* What a frame of it brought. */
static void blocks(const struct ear_dch *d)
{
	if (d->came[DCH_SIGNALLING] > 0) say('u', d->block[DCH_SIGNALLING], (148 + 7) / 8);
	if (d->came[0] < 0) return;
	if (d->rx.c != &dch_up[DCH_CALL]) {
		if (d->came[DCH_DATA] > 0) say('d', d->block[DCH_DATA], DCH_UP);
		return;
	}
	const bool speech = d->rx.tf[0] == 2;   /* else a silence descriptor, class A alone */
	uint8_t frame[32] = {(uint8_t)((speech ? 7 : 8) << 3 | (d->came[0] ? 4 : 0))};
	unsigned at = 8;
	for (int i = 0; i < (speech ? 3 : 1); i++)
		for (int b = 0; b < d->rx.c->t[i].bits[d->rx.tf[i]]; b++, at++) frame[at >> 3] |= (uint8_t)((d->block[i][b >> 3] >> (7 - (b & 7)) & 1) << (7 - (at & 7)));
	say('h', frame, speech ? 32 : 6);
}

static void call(const struct dch_cfg *up)
{
	struct ear_dch *const d = &u.live.dch;
	const int64_t began = sdr_uptime_ms();
	float snr = 0;
	ear_dch_init(d, up);
	while (ear.on && sdr_uptime_ms() - began < 5000) {
		if (!find_channel(d)) { vTaskDelay(1); continue; }
		while (d->bad < 16) {
			if (!come(d->at + 2562.0 * d->step + 4.0)) { P("ear: the channel: too slow, or the stream ended\n"); return; }
			if (!ear_dch_slot(code, rec, d)) continue;
			if (d->frames < 3 && d->bad) break;             /* it was noise */
			blocks(d), snr += d->snr_db / 50.0f;
			if (d->frames % 50 != 49) continue;
			char line[16];
			(void)sdr_console_write(line, (size_t)umts_line_end(line, sprintf(line, "v %d", (int)lroundf(snr)))), snr = 0;
		}
		if (d->frames >= 3) { P("ear: the channel is over: %lu frames, blocks %lu good, %lu bad\n", (unsigned long)d->frames, (unsigned long)d->blocks, (unsigned long)d->lost); return; }
	}
	P("ear: nobody on the channel\n");
}

static void core0_task(void *arg)
{
	(void)arg;
	for (;;) {
		const int key = ear.on ? sdr_console_getc() : -1;
		if (key == 'S' || key == 'D') {
			ear.call = true;
			call(&dch_up[key == 'S' ? DCH_CALL : DCH_PACKETS]);
			while (sdr_console_getc() >= 0) { }
			ear.call = false;
		} else if (ear.got != ear.put) message();
		else vTaskDelay(1);
	}
}

static void ear_task(void *arg)
{
	struct esp_sdr_rx_burst burst;
	int64_t synced = 0;
	int dc_i = 0, dc_q = 0;
	float unit = 1;
	(void)arg;
	/* What the stream reads must not lie in the RTC RAM (MALLOC_CAP_INTERNAL alone may give that): 1.7 times slower, samples are lost. */
	rec = heap_caps_malloc(sizeof(*rec), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA), code = heap_caps_malloc(sizeof(*code), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
	zi = heap_caps_calloc(2 * WCDMA_FRAME / 32, 4, MALLOC_CAP_INTERNAL), zq = zi + WCDMA_FRAME / 32;
	int rc = rec && code && zi ? 0 : -ENOMEM;
	if (rc == 0) ear_code_init(code, UMTS_UL_CODE), wcdma_scramble(zi, zq, 16 * UMTS_PSC, 0, WCDMA_FRAME);
	(void)board_xtal_load(&ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	if (rc == 0) rc = esp_sdr_rx_set_lpf(LPF);
	if (rc == 0) rc = esp_sdr_rx_stream_sleep(SLEEP_US);
	if (rc == 0) rc = esp_sdr_rx_set_gain(GAIN);
	if (rc) P("ear: no start: %d\n", rc);
	while (rc == 0) {
		/* The cell again every 8 s (its clock is known to 0.1 ppm), but when a message has kept the count in step. */
		const int64_t now = sdr_uptime_ms();
		if (cell.have < 2 || now - (ear.heard > synced ? ear.heard : synced) > 8000) {
			const bool found = find_cell();
			vTaskDelay(pdMS_TO_TICKS(found ? 1 : cell.have ? 200 : 1000));
			if (!found) continue;
			synced = sdr_uptime_ms();
			if ((rc = tune(WCDMA_UL_MHZ)) != 0) break;
			for (int k = 0; k < 2; k++) {    /* the noise's level and offset: the quieter of two banks 3 ms apart */
				int di, dq;
				if (k) vTaskDelay(pdMS_TO_TICKS(3));
				if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, BANK, &burst, 0, 0, NULL) != 0) continue;
				const float v = ear_rec_level(burst.words, BANK, &di, &dq);
				if (k == 0 || v < unit) unit = v, dc_i = di, dc_q = dq;
			}
		}
		rec->seg[0] = (uint8_t *)esp_sdr_rx_ring_bank(2), rec->len[0] = 4U * ESP_SDR_RX_RING, rec->seg[1] = u.live.rec, rec->len[1] = sizeof(u.live.rec);
		ear_rec_init(rec, unit < 0.25f ? 0.25f : unit, dc_i, dc_q);
		ear.runs = ear.awake = ear.wakes = 0, ear.hold = FIRST, ear.from = 0;
		ear.on = true;
		const int end = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, &ear.t0, on_run, NULL);
		ear.on = false;
		while (ear.got != ear.put || ear.call) vTaskDelay(1);         /* the decoder ends what it has */
		P("ear: stream %d, %lu runs, awake %lu %%, %lu wakes, floor %.0f; messages %lu good, %lu bad; clock %+.2f ppm, crystal %ld ppb, heap %u\n", end, (unsigned long)ear.runs,
		  (unsigned long)(100U * ear.awake / (ear.runs + 1U)), (unsigned long)ear.wakes, (double)rec->floor, (unsigned long)ear.good, (unsigned long)ear.bad, cell.rho * 1e6, (long)ppb,
		  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	}
	vTaskDelete(NULL);
}

void app_main(void)
{
	sdr_os_init();
	P("umts_cell: the hearing board, receive only\n");
	if (xTaskCreatePinnedToCore(core0_task, "msg", 12288, NULL, 5, NULL, 0) != pdPASS || xTaskCreatePinnedToCore(ear_task, "ear", 16384, NULL, 5, NULL, 1) != pdPASS) P("ear: no memory\n");
}
