/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_cell: the ESP32-S3 as a small 5G standalone test cell (components/tower/nr): band n1, 2140 / 1950 MHz, 10 MHz (announced: up to 30), 15 kHz.
 * It transmits only in a build with NR_CELL_ALLOW_TX, only after the start line with a test card, and for 30 minutes at most:
 *   r[<ppb>] <IMSI> <K> <OPc> [<IMSI> <K> <OPc>] ...  the crystal's correction for this run; up to three cards of one test network
 * On the air, with NR_CELL_TEXTS:  t <number> <text>  sends a text to a card (99910001: the first one). */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_tx.h>

#include "board_xtal.h"
#include "nr_core.h"
#include "nr_gnb.h"
#include "s3_lte_sec.h"
#include "sdr_os.h"
#include "tower_host.h"

#define P sdr_console_printf
enum { seconds = 1800, gain = 11 /* 1.5 dBm, 5.5 dB over what our phone needs on the cable; 17: 12 dBm */, rx_gain = 50 /* 20 lost 14 dB, 80 overloads */, cards = 3 };

static struct nr_gnb gnb;
static struct nr_sub subs[cards];

/* The start line's cards into subs, never printed; plmn: the first one's network. Their number, or -1. */
static int read_cards(const char *p, char plmn[6])
{
	int n = 0, rc;
	while ((rc = tower_card(&p, n < cards ? &subs[n].card : NULL, n ? subs[0].card.imsi : NULL)) > 0) if (!n++) memcpy(plmn, subs[0].card.imsi, 5);
	return rc ? -1 : n;
}

#ifdef CONFIG_NR_CELL_ALLOW_TX
static struct nr_core cores[nr_gnb_phones];

static void text_in(void *context, unsigned who, const char *to, const char *text)
{
	(void)context;
	P("text: from phone %u to %s: %s\n", who, to, text);
}

#ifdef CONFIG_NR_CELL_TEXTS
static const char console[] = "15550100";
static struct nr_box boxes[cards] = {{.number = "99910001"}, {.number = "99910002"}, {.number = "99910003"}};
static void typed(uint8_t ch)
{
	char *to, *const text = nr_post_typed(ch, &to);
	if (text) P("text: to %s: %d\n", to, nr_core_text(cores, to, console, text));
}
/* A text is on its way until its box is empty. */
static void poll(void)
{
	static bool full[cards];
	bool connected = false;
	for (int i = 0; i < cards; i++) {
		if (full[i] && !boxes[i].size) P("text: phone %d has it\n", i);
		full[i] = boxes[i].size != 0;
	}
#ifdef TOWER_HOST	/* it reads the port itself while a phone is connected */
	for (int i = 0; i < nr_gnb_phones; i++) connected |= nr_core_live(&cores[i]);
	tower_host_console = typed;
#endif
	const int ch = connected ? -1 : sdr_console_getc();
	if (ch >= 0) typed((uint8_t)ch);
}
#else
#define poll NULL
#endif
#endif

static void cell(char *line)
{
	char plmn[6] = "", *p = line + 1;
	int32_t ppb = 0;
	const bool stored = board_xtal_load(&ppb) == 0, given = *p == '-' || (*p >= '0' && *p <= '9');
	if (given) ppb = (int32_t)strtol(p, &p, 10);
	const int n = read_cards(p, plmn), prbs = CONFIG_NR_CELL_BLOCKS;
	if (n <= 0 || nr_gnb_init(&gnb, NR_GNB_PCI, prbs, plmn)) {
		P("nr_cell: REFUSED: %s. Nothing is transmitted.\n", n <= 0 ? "no card, or a malformed one" : "not a card of a test network (MCC 001 or 999)");
		return;
	}
#ifndef CONFIG_NR_CELL_ALLOW_TX
	(void)stored;
	P("nr_cell: REFUSED: transmit not allowed in this build (menuconfig: nr_cell)\n");
#else
	static struct tower_net net;
	int rc = nr_net_init(&net, gnb.sib.mcc, gnb.sib.mnc);
	for (int i = 0; i < nr_gnb_phones; i++) {
		nr_core_init(&cores[i], &net, subs, (unsigned)n);
		cores[i].text_in = text_in;
#ifdef CONFIG_NR_CELL_TEXTS
		cores[i].boxes = boxes, cores[i].console = console;
#endif
#ifdef CONFIG_NR_CELL_CALLS
		static const uint8_t server[4] = {10, 45, 1, 1};
		_Static_assert(NR_RX_BYTES >= NR_RX_TWO, "no room for a second data bearer: every session for calls would be refused");
		cores[i].call_server = server;
#endif
#ifdef CONFIG_NR_CELL_RELAY
		cores[i].relay = true;
#endif
	}
	if (rc == 0) rc = sdr_phy_worker_start();
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_tx_set_lpf(0, 0);
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(ppb);
	board_xtal_watch(ppb, esp_sdr_follow_ppb);
	P("nr_cell: idf %s, network %03d-%0*d, %d cards, PCI %d, %d blocks, %d MHz down, %d up, crystal %ld ppb%s, SIB1 %d bytes, heap %u: start %d\n", IDF_VER, gnb.sib.mcc, gnb.sib.mnc_digits,
	  gnb.sib.mnc, n, gnb.pci, gnb.prbs, NR_GNB_DL_MHZ, NR_GNB_UL_MHZ, (long)ppb, given || stored ? "" : " (NONE STORED)", gnb.sib1_bytes, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), rc);
	if (rc == 0) rc = nr_gnb_run(&gnb, cores, gain, rx_gain, seconds, poll);
	if (rc == -ECONNREFUSED) P("nr_cell: STOPPED: a device without one of our cards was here. Silent until started by hand.\n");
	P("nr_cell: silent (%d), heap %u, least %u, stack unused %u\n", rc, (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
	  (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL), (unsigned)uxTaskGetStackHighWaterMark(NULL));
#endif
}

static void cell_task(void *arg)
{
	char line[300];
	size_t len = 0;
	(void)arg;
	for (unsigned idle = 0;;) {
		const int ch = sdr_console_getc();
		if (ch < 0) {
			if (idle++ % 100U == 0) P("nr_cell: silent (reset %d). Start: r[<ppb>] <IMSI> <K> <OPc>\n", (int)esp_reset_reason());
			vTaskDelay(pdMS_TO_TICKS(50));
			continue;
		}
		if (ch != '\r' && ch != '\n') {
			if (len < sizeof(line) - 1) line[len++] = (char)ch;
			continue;
		}
		line[len] = 0;
		if (line[0] == 'r') cell(line);
		wipe(line, sizeof(line));
		len = 0, idle = 1;
	}
}

void app_main(void)
{
	sdr_os_init();
	if (xTaskCreatePinnedToCore(cell_task, "cell", 20480, NULL, SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO, NULL, 1) != pdPASS)
		P("nr_cell: no memory for the task\n");
}
