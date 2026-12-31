/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* dect: the ESP32-S3 as either side of a DECT NR+ link, 1.7 MHz wide in 1880 to 1900 MHz. Nothing is sent before ft or pt.
 *   ft <step> [channel] [gain] [MCS]   the fixed side: beacon, random access, one link. Step: 0, the weakest, to 17; channel: odd, 1657 to 1677;
 *                                gain: the receiver's, 60; MCS: of the data it sends, 0 to 4 at most, 4 unless given; the other side's answers say which
 *   pt <step> [channel] [gain] [MCS]   the portable side: finds a fixed one, joins it and stays, again after a lost link
 *   send <text>                  a text to the other side
 *   load [0]                     a numbered piece in every packet, checked by the other side for errors and gaps; 0: no more
 *   off                          ends it, with a RESULT line
 *   raw                          after off: the last capture, 5 hex digits a word */
#include <stdlib.h>
#include <string.h>

#include <esp_sdr/esp_sdr_rx.h>

#include "board_xtal.h"
#include "dect_link.h"
#include "lab_shell.h"
#include "sdr_os.h"

#define P sdr_console_printf
static struct dect_link link;
static char text[240];
static volatile bool runs, load, waits;
static uint32_t next, due, right, wrong, gaps;	/* gaps: a piece was not the one due */
static int64_t since;

/* A piece begins with 0 and its number, a text does not. */
static void in(void *user, const uint8_t *data, int size)
{
	(void)user;
	if (data[0]) {
		P("dect: text: %.*s\n", size, (const char *)data);
		return;
	}
	bool good = size > 5;
	for (int i = 5; good && i < size; i++) good = data[i] == (uint8_t)(data[4] * 7 + i);
	good ? right++ : wrong++;
	if (!good) return;
	const uint32_t n = (uint32_t)data[1] << 24 | (uint32_t)data[2] << 16 | (uint32_t)data[3] << 8 | data[4];
	gaps += n != due, due = n + 1;
}
static void poll(struct dect_link *l)
{
	struct dect_mac *const m = &l->mac;
	l->load = load;
	if (!m->linked || m->waiting) return;
	const int room = dect_mac_room(m);
	if (waits) {
		m->waiting = (uint16_t)strlen(text);
		memcpy(m->out, text, m->waiting), waits = false;
	} else if (load) {
		const uint32_t n = next++;
		for (int i = 0; i < room; i++) m->out[i] = i == 0 ? 0 : i < 5 ? (uint8_t)(n >> (8 * (4 - i))) : (uint8_t)(n * 7 + (uint32_t)i);
		m->waiting = (uint16_t)room;
	}
}
static void told(const char *what)
{
	const struct dect_link *const l = &link;
	const struct dect_mac *const m = &l->mac;
	const unsigned long n[] = {m->n.sent, m->n.again, m->n.done, m->n.heard, m->n.twice, m->n.unread, right, wrong, gaps, m->n.beacons, l->n.missed, l->n.links, l->n.drops, l->n.tries, l->n.busy, l->n.tunes, l->n.sent, l->n.late};
	P("%s %s %lu s: %s; packets with data %lu, repeated %lu; pieces confirmed %lu, in %lu, twice %lu, not read %lu; checked: right %lu, wrong %lu, GAPS %lu\n", what, m->fixed ? "ft" : "pt", (unsigned long)((sdr_uptime_ms() - since) / 1000), m->linked ? "linked" : "no link", n[0], n[1], n[2], n[3], n[4],
	  n[5], n[6], n[7], n[8]);
	P("  beacons %s %lu, missed %lu; links %lu, lost %lu; requests %lu, channel busy %lu; retunes %lu; packets sent %lu, too late %lu, %ld us to spare\n", m->fixed ? "sent" : "heard", n[9], n[10], n[11], n[12], n[13], n[14], n[15], n[16], n[17], (long)dect_air_spare_us);
	P("  MCS now %d; level %.0f, quiet %.1f, SNR %.1f dB (usual %.1f, doubt %.1f), carrier %.0f Hz, start %.2f us off\n", m->now, (double)l->level, (double)l->quiet, (double)l->snr, (double)l->usual, (double)l->doubt, (double)l->hz, (double)l->late_us);
}

static int gain, step;
static void warmer(int32_t ppb) { link.wanted = ppb; }
static void radio(void *arg)
{
	struct dect_link *const l = &link;
	(void)arg;
	const int rc = dect_air_start(l->khz, l->ppb, gain, step, &l->residual_hz);
	P("dect: %ld kHz, crystal %ld ppb, LO off by %.0f Hz, gain %d, step %d: %d\n", (long)l->khz, (long)l->ppb, (double)l->residual_hz, gain, step, rc);
	if (rc == 0 && l->mac.fixed) dect_link_fixed(l);
	while (rc == 0 && !l->stop)
		if (!dect_link_portable(l, 10) && !l->stop) P("dect: no fixed side heard\n");
	told("RESULT");
	runs = false;
	vTaskDelete(NULL);
}

static void raw(void)
{
	static const char hex[] = "0123456789abcdef";
	const uint32_t *const w = esp_sdr_rx_burst_words();
	char line[64 * 5 + 1];
	line[64 * 5] = '\n';
	for (int n = 0; n + 64 <= 16380; n += 64) {
		for (int k = 0; k < 64 * 5; k++) line[k] = hex[w[n + k / 5] >> (16 - k % 5 * 4) & 15];
		(void)sdr_console_write(line, sizeof(line));
	}
}

static int number(char **w, int n, int i, int otherwise, int least, int most)
{
	const int v = n > i ? atoi(w[i]) : otherwise;
	return v < least ? least : v > most ? most : v;
}
static bool run(char **w, int n)
{
	struct dect_link *const l = &link;
	const bool fixed = !strcmp(w[0], "ft");
	if (fixed || !strcmp(w[0], "pt")) {
		if (n < 2 || runs) return P(runs ? "it runs: off first\n" : "it sends: say the step (0, the weakest, to 17)\n"), true;
		static const int8_t powers[] = {-40, -30, -20, -16, -12, -8, -4, 0, 4, 7, 10, 13, 16, 19, 21, 23};	/* dBm, part 4, table 6.2.1-3a */
		void *const work = l->work ? l->work : heap_caps_aligned_alloc(16, DECT_WORK, MALLOC_CAP_INTERNAL), *const room = l->room ? l->room : heap_caps_aligned_alloc(16, 4 * DECT_ROOM, MALLOC_CAP_INTERNAL);
		const int channel = number(w, n, 2, 1667, 1657, 1677) | 1;
		int32_t ppb = 0;
		if (board_xtal_load(&ppb)) P("no crystal value stored: run the scanner once on this board\n");
		memset(l, 0, sizeof(*l));
		l->work = work, l->room = room, l->khz = 450144 + 864 * channel, l->ppb = l->wanted = ppb, l->poll = poll;
		board_xtal_watch(ppb, warmer);
		step = number(w, n, 1, 0, 0, 17), gain = number(w, n, 3, 60, 1, 80);
		while (l->mac.power < 15 && 4 * powers[l->mac.power + 1] <= esp_sdr_tx_power(step)) l->mac.power++;
		/* A made-up network; the device's numbers by chance. */
		l->mac.fixed = fixed, l->mac.network = fixed ? 0x12345678 : 0, l->mac.device = 0x01000000 | (esp_random() & 0xffffff), l->mac.id = (uint16_t)(1 + esp_random() % 0xfffe);
		l->mac.mcs = (uint8_t)number(w, n, 4, 4, 0, 4), l->mac.in = in;
		dect_air_spare_us = 999, next = due = right = wrong = gaps = 0, since = sdr_uptime_ms(), runs = true, waits = false;
		if (!work || !room || xTaskCreatePinnedToCore(radio, "radio", 8192, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) runs = false, P("no memory\n");
	} else if (!strcmp(w[0], "off")) {
		l->stop = true;
		while (runs) vTaskDelay(10);
	} else if (!strcmp(w[0], "load")) load = n < 2 || atoi(w[1]);
	else if (!strcmp(w[0], "send") && n > 1) {
		size_t at = 0;
		for (int i = 1; i < n && at < sizeof(text) - 1; i++) at += strlcpy(text + at, w[i], sizeof(text) - at), at += at < sizeof(text) - 1 && i + 1 < n ? strlcpy(text + at, " ", 2) : 0;
		waits = true;
	} else if (!strcmp(w[0], "raw") && !runs) raw();
	else return false;
	return true;
}

static int no_sim(const char *hex, size_t len) { return (void)hex, (void)len, -1; }
static bool none(void) { return false; }
static const char *nothing(void) { return "no SIM here"; }
static void reports(void *arg)
{
	for ((void)arg;; vTaskDelay(pdMS_TO_TICKS(10000)))
		if (runs) told("dect:");
}
void app_main(void)
{
	static const struct lab_shell shell = {"dect " __DATE__ " " __TIME__, no_sim, none, nothing, run};
	sdr_os_init();
	dect_init();
	xTaskCreatePinnedToCore(reports, "reports", 4096, NULL, 2, NULL, 0);
	lab_shell_run(&shell);
}
