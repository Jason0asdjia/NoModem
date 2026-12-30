/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 3G phone (components/modem/umts_ue/umts_phone.c) as a board on the made-up cable (board.h), with this in lte_netif's place: signs in and stays, pings
 * the cell with packets of PING bytes (84), or, with ALONE set, with a message that it never answers; FULL: no room for the first text. Typed:
 *   s <seconds>            listens
 *   a <seconds>            signs in, again and again
 *   t <number> <text>      a text message */
#include "board.h"
#include "lte_ue.h"
#include "umts_phone.h"

#define P sdr_console_printf
static lte_ue_t *ue;
static struct { bool up, waits; uint8_t ip[4]; unsigned sent, came; int64_t at, until; } net;
static char line[1000];
static volatile bool typed;

static unsigned added(const uint8_t *p, size_t n) { unsigned s = 0; for (size_t i = 0; i < n; i++) s += i % 2 ? p[i] : (unsigned)p[i] << 8; while (s >> 16) s = (s & 0xffff) + (s >> 16); return s; }
static void up(void *arg, const uint8_t ip[4], const uint8_t dns[4]) { (void)arg, (void)dns, memcpy(net.ip, ip, 4), net.up = true, net.waits = false, net.at = 0, P("ONLINE, address %d.%d.%d.%d\n", ip[0], ip[1], ip[2], ip[3]); }
static size_t next_ul(void *arg, uint8_t *ip, size_t room)
{
	const char *const want = getenv("PING"), *const pause = getenv("PAUSE");
	const size_t size = want ? (size_t)atoi(want) : 84;
	unsigned s;
	(void)arg;
	if (!net.up || size > room || (net.waits ? sdr_uptime_ms() - net.at < 5000 : sdr_uptime_ms() - net.at < (pause ? atoi(pause) : 0))) return 0;
	if (net.waits) P("ping %u: no answer in 5 s\n", net.sent);
	memset(ip, 0, size);
	memcpy(ip, (const uint8_t[]){0x45, 0, (uint8_t)(size >> 8), (uint8_t)size, 0, 1, 0, 0, 64, 1}, 10);
	memcpy(ip + 12, net.ip, 4), memcpy(ip + 16, (const uint8_t[]){10, 45, 0, 1}, 4);
	s = ~added(ip, 20), ip[10] = (uint8_t)(s >> 8), ip[11] = (uint8_t)s;
	ip[20] = getenv("ALONE") ? 13 : 8, ip[27] = (uint8_t)++net.sent;
	s = ~added(ip + 20, size - 20), ip[22] = (uint8_t)(s >> 8), ip[23] = (uint8_t)s;
	net.waits = true, net.at = sdr_uptime_ms();
	return size;
}
/* As strict as a real one: address, length, both checksums. */
static void dl(void *arg, const uint8_t *ip, size_t size)
{
	(void)arg;
	if (size < 28 || ip[0] != 0x45 || (unsigned)(ip[2] << 8 | ip[3]) != size || memcmp(ip + 16, net.ip, 4) || added(ip, 20) != 0xffff || ip[9] != 1 || added(ip + 20, size - 20) != 0xffff || ip[27] != (uint8_t)net.sent) return;
	if (net.waits) P("PING %u ANSWERED after %d ms\n", ++net.came, (int)(sdr_uptime_ms() - net.at)), net.at = sdr_uptime_ms();
	net.waits = false;
}
static bool keep(void *arg)
{
	struct lte_ue_status s;
	return (void)arg, lte_ue_status(ue, &s), sdr_uptime_ms() < net.until && s.silent_s < 15;	/* as lte_netif has it */
}
static bool text_in(void *arg, const char *from, const char *text)
{
	static bool full;
	if (!full && (full = getenv("FULL"))) return P("TEXT from %s: no room\n", from), false;	/* the first one */
	return (void)arg, P("TEXT from %s: %s\n", from, text), true;
}
static void text_done(void *arg, bool good) { (void)arg; P("TEXT %s\n", good ? "SENT" : "FAILED"); }

static void radio(void *arg)
{
	struct lte_ue_config config = {.tx_gain = 2, .allow_tx = true};
	const struct lte_ue_hold hold = {.up = up, .next_ul = next_ul, .dl = dl, .keep = keep, .text_in = text_in, .text_done = text_done};
	const struct lte_ue_sim sim = {.imsi = "999700000000001", .k = {0x46, 0x5b, 0x5c, 0xe8, 0xb1, 0x99, 0xb4, 0x9f, 0xaa, 0x5f, 0x0a, 0x2e, 0xe2, 0x38, 0xa6, 0xbc},
		.opc = {0xcd, 0x63, 0xcb, 0x71, 0x95, 0x4a, 0x9f, 0x4e, 0x48, 0xa5, 0x99, 0x4e, 0x37, 0xa0, 0x2b, 0xaf}};	/* TS 35.208 test set 1 */
	(void)arg;
	if (lte_ue_start(&config, &ue) || lte_ue_load_sim(ue, &sim)) exit(1);
	for (;; typed = false) {
		while (!typed) vTaskDelay(20);
		const int seconds = atoi(line + 1);
		if (line[0] == 's') { umts_phone_listen((unsigned)seconds); continue; }
		net.until = sdr_uptime_ms() + 1000LL * seconds;
		while (sdr_uptime_ms() < net.until) {
			const lte_ue_err_t rc = lte_ue_hold(ue, &(struct lte_ue_tower){0}, &hold);
			P("the hold is over: %s%s\n", lte_ue_err_text(rc), net.up ? ", it had an address" : ""), net.up = false;
			vTaskDelay(200);
		}
	}
}

static void console(void *arg)
{
	size_t len = 0;
	(void)arg;
	for (;; vTaskDelay(10)) for (int ch; (ch = sdr_console_getc()) >= 0;) {
		if (ch != '\n') { if (len < sizeof(line) - 1) line[len++] = (char)ch; continue; }
		line[len] = 0, len = 0;
		char *const text = line[0] == 't' ? strchr(line + 2, ' ') : NULL;
		if (text) *text = 0, P("text: %s\n", lte_ue_err_text(lte_ue_send_text(line + 2, text + 1)));
		else typed = true;
	}
}

void app_main(void)
{
	xTaskCreatePinnedToCore(radio, "radio", 0, NULL, 23, NULL, 1);
	xTaskCreatePinnedToCore(console, "console", 0, NULL, 2, NULL, 0);
}
