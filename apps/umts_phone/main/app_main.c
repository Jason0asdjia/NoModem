/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* umts_phone: our own 3G (WCDMA) phone, for our own boards only: it signs in to a cell of apps/umts_cell on one board, with a made-up card, and to no other.
 * It finds the cell at 2140 MHz and is told of the cell's silences by the cell's master block (turns.h; a cell without that mark is only listened to);
 * where they are it sends random access bursts at 1950 MHz (umts_tx.h), with the 3G layers above the radio (umts_ue.h).
 * Core 1 (task "phone", the console): the receive stream with this core's interrupts off, and the burst. Core 0: task "slot" does every slot's rest and
 * says when to send; task "layers" decodes the blocks and is the one task of the layers above.
 *   s <seconds>            receive only: find the cell and read it
 *   a <seconds> <step>     only in a build with UMTS_PHONE_ALLOW_TX: sign in, open a data session, ping the cell. Power step 0 (weakest) to 3
 * Silent after every boot, after each command's time, and on any key. */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_system.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "board_xtal.h"
#include "sdr_os.h"
#include "umts_sec.h"
#include "umts_tx.h"
#include "umts_ue.h"
#include "wcdma_rx.h"

#define P sdr_console_printf
enum { SPAN = 46080, GAIN = 70, POOL = 4, EARLY = 94 /* cycles, 1.5 chips: the knock so much earlier, to lie on a shop phone's chip at the cell's ear */, TICK = 99 /* a job: this turn's block is chosen now */ };

/* The card, keys of TS 35.208 test set 1: the cell is told the same. */
static const struct s3_softsim_profile card = {.imsi = "999700000000001",
	.key = {0x46, 0x5b, 0x5c, 0xe8, 0xb1, 0x99, 0xb4, 0x9f, 0xaa, 0x5f, 0x0a, 0x2e, 0xe2, 0x38, 0xa6, 0xbc}, .opc = {0xcd, 0x63, 0xcb, 0x71, 0x95, 0x4a, 0x9f, 0x4e, 0x48, 0xa5, 0x99, 0x4e, 0x37, 0xa0, 0x2b, 0xaf}};

struct job { int8_t soft[WCDMA_S_BITS]; int odd, frame; };   /* two frames of the P-CCPCH (frame: the receiver's count at their end), or (odd < 0) one of the S-CCPCH with TFCI -odd */

static struct wcdma_rx rx;
static struct wcdma_lean lean;
static struct wcdma_lean_slot *pool;    /* POOL slots on their way from the sample side to the slot side */
static QueueHandle_t jobs;
static volatile uint32_t put, got, stop;        /* stop: 1 the stream ends, 2 it ends for a burst */
static volatile bool known;                     /* rx.sfn0: two blocks have said the same */
static uint64_t stream_t0, origin;              /* cycle counts: the stream's start, and the stored capture's */
static int64_t began;
static struct { uint32_t runs, limit, dropped, blocks, fach, pch, lost; int32_t margin; int sfn0, job_frame; } st;
static struct {
	bool wanted;
	volatile bool armed;                /* a burst is made */
	uint32_t at;                        /* the cycle of the knock's first chip */
	uint32_t sent, wrong, late, refused;
	int32_t lead_us;                    /* the least left between the loaded burst and its start */
} tx;
static struct umts_burst burst;
static struct wcdma_prach *code;        /* 10.6 KB */
static struct umts_ue ue;
static struct s3_softsim_sequence sequence;
static struct { int part; uint32_t asked, since, pings, came; } up;

static uint32_t ms(void) { return (uint32_t)sdr_uptime_ms(); }
static unsigned long so_far(void) { return (unsigned long)(sdr_uptime_ms() - began); }

static IRAM_ATTR struct wcdma_lean_slot *next_slot(struct wcdma_lean *l, struct wcdma_lean_slot *done)
{
	(void)l;
	if (done) put = put + 1;
	if (put - got < POOL) return &pool[put % POOL];
	st.dropped++;
	return NULL;
}

static IRAM_ATTR bool on_run(void *user, const uint32_t *words, uint32_t count, const uint32_t *more, uint32_t more_count, uint32_t until)
{
	(void)user;
	if (!lean.rx) wcdma_lean_start(&lean, &rx, (int64_t)((stream_t0 - origin) / 15U));     /* the stream's first sample in the capture's count: a sample is 15 cycles */
	wcdma_lean_feed(&lean, words, (int)count);
	if (more_count) wcdma_lean_feed(&lean, more, (int)more_count);
	if ((int32_t)(until - sdr_cycles32()) < st.margin) st.margin = (int32_t)(until - sdr_cycles32());
	return stop || ++st.runs >= st.limit;
}

/* A BCH block with a good CRC (one in 65,536 wrong ones has that too: two must agree on the frame count). The master block names the cell's silences. */
static void block(struct wcdma_rx *r, const uint8_t bits[WCDMA_BCH_BITS])
{
	int prime = 0;

	for (int i = 0; i < 11; i++) prime = prime << 1 | bits[i];
	const int sfn0 = (2 * prime + 1 - st.job_frame) & 4095;

	st.blocks++;
	known = sfn0 == st.sfn0;
	st.sfn0 = sfn0;
	if (!known) return;
	r->sfn0 = sfn0;
	if (prime % 4 == 0 && turns_period(bits) != r->turns) r->turns = (uint16_t)turns_period(bits), P("%lu ms: SFN known, the cell is silent by turns of %u frames\n", so_far(), r->turns);
}

static void later(struct wcdma_rx *r, const int8_t *f0, const int8_t *f1, int odd)
{
	struct job j = {.odd = odd, .frame = r->frame};

	memcpy(j.soft, f0, WCDMA_FRAME_BITS), memcpy(j.soft + WCDMA_FRAME_BITS, f1, WCDMA_FRAME_BITS);
	if (uxQueueSpacesAvailable(jobs) < 2 || xQueueSend(jobs, &j, 0) != pdTRUE) st.lost++;
}

static void sccpch(struct wcdma_rx *r, const int8_t *f)
{
	struct job j = {.odd = -wcdma_sccpch_tfci(f)};

	(void)r;
	if (!j.odd) return;
	memcpy(j.soft, f, sizeof(j.soft));
	if (xQueueSend(jobs, &j, 0) != pdTRUE) st.lost++;
}

/* The layers above: a ping of the cell and its answer (as strict as a real one: address, length, both checksums). */
static unsigned added(const uint8_t *p, size_t n) { unsigned s = 0; for (size_t i = 0; i < n; i++) s += i % 2 ? p[i] : (unsigned)p[i] << 8; while (s >> 16) s = (s & 0xffff) + (s >> 16); return s; }
static void ip_in(void *context, const uint8_t *ip, size_t size)
{
	(void)context;
	if (size < 28 || ip[0] != 0x45 || (unsigned)(ip[2] << 8 | ip[3]) != size || memcmp(ip + 16, ue.ip, 4) || added(ip, 20) != 0xffff || ip[9] != 1 || added(ip + 20, size - 20) != 0xffff) return;
	up.came = (uint32_t)size;
}
static int ping(void)
{
	static uint8_t ip[84];
	unsigned s;

	memset(ip, 0, sizeof(ip));
	memcpy(ip, (const uint8_t[]){0x45, 0, 0, sizeof(ip), 0, 1, 0, 0, 64, 1}, 10);
	memcpy(ip + 12, ue.ip, 4), memcpy(ip + 16, (const uint8_t[]){10, 45, 0, 1}, 4);
	s = ~added(ip, 20), ip[10] = (uint8_t)(s >> 8), ip[11] = (uint8_t)s;
	ip[20] = 8, ip[27] = (uint8_t)up.pings;
	s = ~added(ip + 20, sizeof(ip) - 20), ip[22] = (uint8_t)(s >> 8), ip[23] = (uint8_t)s;
	return umts_ue_send_ip(&ue, ip, sizeof(ip));
}
/* Before each turn's choice: sign in, then a data session, then pings one after the other. */
static void above(uint32_t now)
{
	const bool in = ue.side[0].registered && ue.side[1].registered;

	if (!in) {
		if (ue.state == UMTS_UE_IDLE && (!up.asked || now - up.asked > 1000)) up.asked = now, umts_ue_start(&ue, (ue.side[0].registered ? 0 : UMTS_WANT_CS) | (ue.side[1].registered ? 0 : UMTS_WANT_PS), now);
		up.part = 0;
	} else if (up.part == 0) P("%lu ms: SIGNED IN, circuits and packets, %lu bursts so far\n", so_far(), (unsigned long)tx.sent), umts_ue_start(&ue, UMTS_WANT_DATA, now), up.part = 1, up.since = now;
	else if (up.part == 1 && ue.online) P("%lu ms: DATA SESSION, address %d.%d.%d.%d\n", so_far(), ue.ip[0], ue.ip[1], ue.ip[2], ue.ip[3]), up.part = 2;
	else if (up.part == 2 && !ping()) up.part = 3, up.since = now, up.came = 0;
	else if (up.part == 3 && up.came) P("%lu ms: PING %lu ANSWERED after %lu ms\n", so_far(), (unsigned long)++up.pings, (unsigned long)(now - up.since)), up.part = 2;
	else if (up.part == 3 && now - up.since > 20000) P("%lu ms: ping %lu: no answer in 20 s\n", so_far(), (unsigned long)up.pings + 1), up.part = 2;
}

static void layers_task(void *arg)
{
	static struct job j;

	(void)arg;
	for (;;) {
		xQueueReceive(jobs, &j, portMAX_DELAY);
		uint8_t b[UMTS_BLOCK] = {0};

		if (j.odd == TICK) {                /* this turn's block: what the cell sent up to now is known */
			if (tx.armed) continue;     /* the last turn's burst was made too late for its silence: it goes now */
			above(ms());
			if (!umts_ue_tx(&ue, ms(), b) || umts_block_size(b) != UMTS_SMALL) continue;
			/* the uplink 190 MHz under what is tracked of the cell: the carrier's offset here is the radio's there too, 1950 / 2140 of it */
			umts_burst_init(&burst, code, TURNS_OWN, b, (int)(1e9f * rx.rate / (float)WCDMA_SLOT_UNITS), (int)lroundf(rx.freq_hz * ((float)WCDMA_UL_MHZ / WCDMA_DL_MHZ)));
			tx.armed = true;
		} else if (j.odd < 0) {
			uint8_t pch[30];
			const int good = wcdma_sccpch_decode(j.soft, -j.odd, pch, b, rx.trace);

			st.pch += good & 1, st.fach += good >> 1 & 1;
			if (tx.wanted && (good & 1)) (void)umts_ue_paged(&ue, pch, ms());
			if (tx.wanted && (good & 2)) b[UMTS_BIG] = UMTS_SMALL, umts_ue_rx(&ue, b, ms());
		} else st.job_frame = j.frame, wcdma_rx_bch(&rx, j.soft, j.soft + WCDMA_FRAME_BITS, j.odd);
	}
}

static void slot_task(void *arg)
{
	(void)arg;
	for (;;) {
		if (got == put) {
			vTaskDelay(1);
			continue;
		}
		const enum wcdma_stage was = rx.stage;

		wcdma_rx_slot(&rx, &lean, &pool[got % POOL]);
		got = got + 1;
		const unsigned sfn = (unsigned)(rx.frame + rx.sfn0), f = sfn % TURNS_PERIOD;

		if (rx.slot == 0 && sdr_console_getc() >= 0) tx.wanted = false, stop = 1, st.limit = 0;      /* any key: over, and silent */
		if (tx.wanted && known && rx.turns == TURNS_PERIOD && rx.stage == WCDMA_TRACK) {
			if (f == 1 && rx.slot == 5 && turns_answered(sfn)) {     /* a frame and a half before the knock: the layers above and the burst's making take up to 5 ms */
				static const struct job tick = {.odd = TICK};

				if (xQueueSend(jobs, &tick, 0) != pdTRUE) st.lost++;
			} else if (f == 2 && rx.slot >= 2 && rx.slot <= 7 && tx.armed && !stop) {     /* the knock: 11 to 6 slots after this one's start */
				const double knock = ((double)rx.t_slot + (double)rx.frac + (TURNS_KNOCK % WCDMA_FRAME / WCDMA_SLOT - rx.slot) * ((double)WCDMA_SLOT_UNITS + (double)rx.rate)) / 12.0;   /* in samples */

				tx.at = (uint32_t)(origin + (uint64_t)llround(15.0 * knock)) - EARLY, tx.armed = false, stop = 2;
			}
		}
		if (rx.stage == was) continue;
		if (rx.stage == WCDMA_TRACK) P("%lu ms: code %d, %.1f times the second, offset %+.0f Hz\n", so_far(), rx.code, (double)rx.code_ratio, (double)rx.freq_hz);
		if (rx.stage == WCDMA_SEARCH) P("%lu ms: lost\n", so_far()), stop = 1;
	}
}

/* The receive stream has ended; the transmitter is on from here to the close, 43 ms: a knock, 16 ms, the second knock and the message. */
static int send(int step)
{
#ifdef CONFIG_UMTS_PHONE_ALLOW_TX
	int rc = umts_fire_open(step, &burst);
	const int32_t lead = (int32_t)(tx.at - sdr_cycles32()) / 240;

	if (rc == 0 && lead < 100) rc = -ETIME;
	if (rc == 0) rc = umts_fire(tx.at);
	umts_fire_close();
	if (rc == 0 && ++tx.sent && lead < tx.lead_us) tx.lead_us = lead;
	if (rc == -ETIME) tx.late++, tx.armed = true;   /* it goes in the next silence */
	tx.wrong += rc == -EIO, tx.refused += rc == -EPERM;    /* the run's 60 s are over, or too soon after the last */
	return rc == -ETIME || rc == -EPERM || rc == -EIO ? 0 : rc;
#else
	return (void)step, -EPERM;
#endif
}

/* The cell found and read until `seconds` are over; step: with bursts in its silences; -1: without. */
static void run(int seconds, int step)
{
	static struct esp_sdr_rx_span span;
	const int fast = esp_sdr_fastlock_is_on();
	int rc = 0;

	memset(&st, 0, sizeof(st)), memset(&tx, 0, sizeof(tx)), memset(&up, 0, sizeof(up)), memset(&sequence, 0, sizeof(sequence));
	st.margin = tx.lead_us = INT32_MAX;
	began = sdr_uptime_ms();
	const int64_t until = began + 1000LL * seconds;
	ue.uia = umts_f9, ue.uea = umts_f8, ue.ip_in = ip_in;
	umts_ue_init(&ue, &card, &sequence), umts_ue_cell(&ue, 999, 70, 2, 1);
	rx.carrier_hz = 1e6f * WCDMA_DL_MHZ, rx.block = block, rx.later = later, rx.sccpch = sccpch;
	rx.rate0 = WCDMA_SLOT_UNITS * (1e-9f * (float)esp_sdr_get_freq_corr_ppb() - (float)esp_sdr_get_lo_residual_hz() / rx.carrier_hz);
	esp_sdr_fastlock_enable(1);
	st.limit = (uint32_t)seconds * (16000000U / ESP_SDR_RX_STREAM_RUN);
	while (rc == 0 && sdr_uptime_ms() < until && st.runs < st.limit) {
		tx.wanted = false, known = false, st.sfn0 = -1;
		if ((rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 0, NULL, NULL, &span)) != 0) break;
		wcdma_rx_reset(&rx);
		for (unsigned s = 0; s < span.segs; s++) wcdma_rx_feed(&rx, span.seg[s].words, (int)span.seg[s].count);
		if (rx.stage == WCDMA_SEARCH) continue;
		put = got = 0, origin = span.t0, lean.next = next_slot, tx.wanted = step >= 0;
		do {                                /* a stream from each burst to the next */
			lean.rx = NULL, stop = 0;
			rc = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, &stream_t0, on_run, NULL);
			if (rc || stop != 2 || sdr_uptime_ms() >= until) break;
			rc = send(step);
			while (got != put) vTaskDelay(1);       /* the slot side is done with the last stream's slots */
		} while (rc == 0);
		tx.wanted = false;
		while (got != put || uxQueueMessagesWaiting(jobs)) vTaskDelay(1);
		vTaskDelay(20);                     /* the last block's work */
	}
	esp_sdr_fastlock_enable(fast);
	P("umts_phone: over after %lu ms (%d), code %d, offset %+.0f Hz; BCH blocks %lu, %lu bad, FACH %lu, paging %lu; not done for want of time %lu, slots without room %lu, least time left %ld us; heap at least %u\n", so_far(), rc, rx.code,
	  (double)rx.freq_hz, (unsigned long)st.blocks, (unsigned long)rx.blocks_bad, (unsigned long)st.fach, (unsigned long)st.pch, (unsigned long)st.lost, (unsigned long)st.dropped, (long)(st.margin / 240),
	  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	if (step >= 0) P("umts_phone: bursts sent %lu, broken %lu, too late %lu, refused %lu, at least %ld us before the knock; signed in: circuits %d, packets %d; pings answered %lu; the transmitter is off\n", (unsigned long)tx.sent, (unsigned long)tx.wrong,
	                 (unsigned long)tx.late, (unsigned long)tx.refused, (long)tx.lead_us, ue.side[0].registered, ue.side[1].registered, (unsigned long)up.pings);
}

static void phone_task(void *arg)
{
	char line[40];
	size_t len = 0;
	int32_t ppb = 0;
	const bool stored = board_xtal_load(&ppb) == 0;
	int rc = esp_sdr_set_freq_corr_ppb(ppb);

	(void)arg;
	code = heap_caps_malloc(sizeof(*code), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);            /* the largest first. DMA: not the 8 KB of RTC RAM, which are 1.7 times slower */
	pool = heap_caps_malloc(POOL * sizeof(*pool), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
	jobs = xQueueCreate(4, sizeof(struct job));
	if (!pool || !code || !jobs || xTaskCreatePinnedToCore(slot_task, "slot", 8192, NULL, 6, NULL, 0) != pdPASS ||
	    xTaskCreatePinnedToCore(layers_task, "layers", 8192, NULL, 4, NULL, 0) != pdPASS)
		rc = -ENOMEM;
	else wcdma_prach_code(code, UMTS_UL_CODE);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(GAIN);
	if (rc == 0) rc = esp_sdr_set_freq(WCDMA_DL_MHZ);
	for (unsigned idle = 0;;) {
		const int ch = sdr_console_getc();

		if (ch < 0) {
			if (idle++ % 100U == 0) P("umts_phone: %s, start %d, crystal %ld ppb (%s), fast RAM free %u. s <seconds>, a <seconds> <step>\n",
#ifdef CONFIG_UMTS_PHONE_ALLOW_TX
			                          "silent, may transmit (a)",
#else
			                          "receive only",
#endif
			                          rc, (long)ppb, stored ? "stored" : "not stored", (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA));
			vTaskDelay(pdMS_TO_TICKS(50));
			continue;
		}
		if (ch != '\r' && ch != '\n') {
			if (len < sizeof(line) - 1) line[len++] = (char)ch;
			continue;
		}
		line[len] = 0, len = 0, idle = 1;
		char *end;
		const long seconds = strtol(line + 1, &end, 10), step = strtol(end, NULL, 10);

		if (rc || seconds < 1 || seconds > 300) continue;
		if (line[0] == 's') run((int)seconds, -1);
#ifdef CONFIG_UMTS_PHONE_ALLOW_TX
		else if (line[0] == 'a' && step >= 0 && step <= TX_STEP_MAX) run((int)seconds, (int)step);
#endif
		else P("umts_phone: not understood, nothing is sent\n"), (void)step;
	}
}

void app_main(void)
{
	sdr_os_init();
	if (xTaskCreatePinnedToCore(phone_task, "phone", 16384, NULL, 5, NULL, 1) != pdPASS) P("umts_phone: no memory for the task\n");
}
