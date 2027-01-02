/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* dect: the ESP32-S3 as either side of a DECT NR+ link, 1.7 MHz wide in 1880 to 1900 MHz. Nothing is sent before ft, pt, net or join.
 * Encrypted if both sides have the network's keys: 64 hex characters in a file (openssl rand -hex 32), loaded with scripts/load_sim.py after every reset, as other
 * phones' SIM. A side with keys and one without do not hear each other.
 *   ft <step> [channel] [gain] [MCS]   the fixed side: beacon, random access, one link. Step: 0, the weakest, to 17; channel: odd, 1657 to 1677;
 *                                gain: the receiver's, 60; MCS: of the data it sends, 0 to 4 at most, 4 unless given; the other side's answers say which
 *   pt <step> [channel] [gain] [MCS]   the portable side: finds a fixed one, joins it and stays, again after a lost link
 *   load [0]                     a numbered piece in every packet, checked by the other side for errors and gaps; 0: no more
 *   off                          ends it, with a RESULT line
 *   net <step> [channel] [gain]  the fixed side with the internet of a PC (scripts/lab/internet.py) for the portable one, until a key is typed
 *   join <step> [channel] [gain] the portable side as a network interface with IPv6; then phone_shell.h's ping, name, get and off
 *   wire <step> [channel] [gain] the portable side for a PC on this port, which gets the address and the packets (scripts/lab/dect_pc.py), until a key is typed */
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"

#include "board_xtal.h"
#include "dect_ip.h"
#include "dect_phone.h"
#include "phone_shell.h"
#include "s3_lte_sec.h"
#include "sdr_os.h"
#include "tower_host.h"

#define P sdr_console_printf
static struct dect_link link;
static volatile bool runs, load, online, joined;
static uint32_t next, due, right, wrong, gaps;	/* gaps: a piece was not the one due */
static int64_t since;

/* net, wire: packets between the radio's core and the console's, which has the PC. One waits on the way down, some on the way up. */
static struct dect_ip ip;
static uint8_t down[DECT_IP_MOST];
static size_t down_size;
static uint32_t down_to;	/* the partner then */
static MessageBufferHandle_t up;
static int take(void *user, uint8_t *to)
{
	const size_t size = __atomic_load_n(&down_size, __ATOMIC_ACQUIRE);
	(void)user;
	if (size) memcpy(to, down, size), __atomic_store_n(&down_size, 0, __ATOMIC_RELEASE);
	return (int)size;
}
/* On the radio's core, as take(): without the link it was for a packet must not wait, or the port is never read again. */
static void drop(const struct dect_mac *m)
{
	if (!m->linked || !m->sink || m->peer != down_to) __atomic_store_n(&down_size, 0, __ATOMIC_RELEASE);
}
static void got(void *user, const uint8_t *packet, int size) { (void)user, (void)xMessageBufferSend(up, packet, (size_t)size, 0); }
static void key(uint8_t c) { link.stop |= c > ' '; }
static void serve(bool fixed)
{
	static uint8_t packet[DECT_IP_MOST];
	for (tower_host_console = key; runs;) {
		const uint32_t to = link.mac.peer;
		if (!fixed && ip.fresh) {	/* our address and the name server for the PC */
			ip.fresh = false, P("ip6 ");
			for (int i = 0; i < 32; i++) P("%02x%s", i < 16 ? ip.address[i] : ip.dns[i - 16], i < 31 ? "" : "\n");
		}
		const uint8_t whose[4] = {(uint8_t)(to >> 24), (uint8_t)(to >> 16), (uint8_t)(to >> 8), (uint8_t)to};
		const size_t n = xMessageBufferReceive(up, packet, sizeof(packet), 0);
		if (n) tower_host_up(packet, n);
		/* While one waits the port is not read: the PC waits, too. */
		if (!__atomic_load_n(&down_size, __ATOMIC_ACQUIRE)) down_to = to, __atomic_store_n(&down_size, tower_host_down(fixed ? whose : NULL, down, link.mac.linked && (fixed || ip.known) ? sizeof(down) : 0), __ATOMIC_RELEASE);
		if (!n) vTaskDelay(1);
	}
}

/* A piece of load: its number, then a pattern. */
static void in(void *user, const uint8_t *data, int size, bool routed)
{
	int endpoint;
	(void)user;
	if (routed) return online ? dect_ip_in(&ip, &link.mac, data, size) : (void)0;
	data = dect_cvg_get(data, &size, &endpoint);
	bool good = data && !endpoint && size > 4;
	for (int i = 4; good && i < size; i++) good = data[i] == (uint8_t)(data[3] * 7 + i);
	good ? right++ : wrong++;
	if (!good) return;
	const uint32_t n = (uint32_t)data[0] << 24 | (uint32_t)data[1] << 16 | (uint32_t)data[2] << 8 | data[3];
	gaps += n != due, due = n + 1;
}
static void poll(struct dect_link *l)
{
	struct dect_mac *const m = &l->mac;
	l->load = load;
	if (online) drop(m), dect_ip_out(&ip, m, l->frame);
	if (!load || !m->linked || m->waiting) return;
	uint8_t *const to = m->out + dect_cvg_put(m->out, 0, NULL);
	const int room = dect_mac_room(m) - 1;
	const uint32_t n = next++;
	for (int i = 0; i < room; i++) to[i] = i < 4 ? (uint8_t)(n >> (8 * (3 - i))) : (uint8_t)(n * 7 + (uint32_t)i);
	m->waiting = (uint16_t)(1 + room), m->routed = false;
}
static void told(const char *what, const struct dect_link *l)
{
	const struct dect_mac *const m = &l->mac;
	const unsigned long n[] = {m->n.sent, m->n.again, m->n.done, m->n.heard, m->n.twice, m->n.unread, m->n.foreign, right, wrong, gaps, m->n.beacons, l->n.missed, l->n.links, l->n.drops, l->n.tries, l->n.busy, l->n.tunes, l->n.sent, l->n.late};
	P("%s %s %lu s: %s; packets with data %lu, repeated %lu; pieces confirmed %lu, in %lu, twice %lu, not read %lu, not genuine %lu; checked: right %lu, wrong %lu, GAPS %lu\n", what, m->fixed ? "ft" : "pt", (unsigned long)((sdr_uptime_ms() - since) / 1000), m->linked ? "linked" : "no link", n[0], n[1], n[2], n[3], n[4],
	  n[5], n[6], n[7], n[8], n[9]);
	P("  beacons %s %lu, missed %lu; links %lu, lost %lu; requests %lu, channel busy %lu; retunes %lu; packets sent %lu, too late %lu, %ld us to spare\n", m->fixed ? "sent" : "heard", n[10], n[11], n[12], n[13], n[14], n[15], n[16], n[17], n[18], (long)dect_air_spare_us);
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
	told("RESULT", l);
	wipe(l->mac.keys, sizeof(l->mac.keys));
	runs = false;
	vTaskDelete(NULL);
}

static int number(char **w, int n, int i, int otherwise, int least, int most)
{
	const int v = n > i ? atoi(w[i]) : otherwise;
	return v < least ? least : v > most ? most : v;
}
static bool run(char **w, int n)
{
	struct dect_link *const l = &link;
	const bool net = !strcmp(w[0], "net"), wire = !strcmp(w[0], "wire"), fixed = net || !strcmp(w[0], "ft"), join = !strcmp(w[0], "join");
	if (fixed || join || wire || !strcmp(w[0], "pt")) {
		if (n < 2 || runs || joined) return P(n >= 2 ? "it runs: off first\n" : "it sends: say the step (0, the weakest, to 17)\n"), true;
		const int khz = 450144 + 864 * (number(w, n, 2, 1667, 1657, 1677) | 1);
		int32_t ppb = 0;
		if (board_xtal_load(&ppb)) P("no crystal value stored: run the scanner once on this board\n");
		step = number(w, n, 1, 0, 0, 17), gain = number(w, n, 3, 60, 1, 80), dect_air_spare_us = 999, since = sdr_uptime_ms();
		if (join) {
			struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
			config.tower.dl_khz = (uint32_t)khz, config.tower.pci = (uint16_t)gain, config.tx_gain = (int8_t)step, config.xtal_ppb = ppb;
#ifdef CONFIG_DECT_ALLOW_TX
			config.allow_tx = true;
#endif
			joined = true;
			phone_shell_signin(&config);
			return true;
		}
		const bool ready = dect_link_ready(l, khz, ppb, step) && (up || (up = xMessageBufferCreate(4 * DECT_IP_MOST)) != NULL);
		board_xtal_watch(ppb, warmer);
		l->poll = poll, l->mac.in = in, l->mac.fixed = fixed, l->mac.network = fixed ? 0x12345678 : 0 /* a made-up one */, l->mac.mcs = (uint8_t)number(w, n, 4, 4, 0, 4);
		next = due = right = wrong = gaps = 0, runs = true, online = net || wire, down_size = 0, ip = (struct dect_ip){.next = take, .got = got};
		if (net) {	/* a prefix of its own for local use, by chance (RFC 4193) */
			uint8_t prefix[8] = {0xfd};
			esp_fill_random(prefix + 1, 5);
			dect_ip_give(&ip, &l->mac, prefix, (uint8_t)esp_random());
		}
		if (!ready || xTaskCreatePinnedToCore(radio, "radio", 8192, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) runs = false, P("no memory\n");
		if (online) serve(fixed);
	} else if (!strcmp(w[0], "off") && !joined) {
		l->stop = true;
		while (runs) vTaskDelay(10);
	} else if (!strcmp(w[0], "load")) load = n < 2 || atoi(w[1]);
	else return joined &= strcmp(w[0], "off") != 0, false;	/* phone_shell.h's */
	return true;
}

static void reports(void *arg)
{
	for ((void)arg;; vTaskDelay(pdMS_TO_TICKS(10000)))
		if (runs || (joined && dect_phone_link())) told("dect:", joined ? dect_phone_link() : &link);
}
void app_main(void)
{
	dect_init();
	phone_shell_start("dect", run);
	xTaskCreatePinnedToCore(reports, "reports", 4096, NULL, 2, NULL, 0);
}
