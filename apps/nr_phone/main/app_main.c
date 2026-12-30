/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_phone: the 5G phone, work in progress: lte_netif with the 5G radio, and a console (core 0) that signs in and tries what an app would do with
 * plain sockets. docs/getting-started.md. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_system.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "ping/ping_sock.h"

#include "lab_shell.h"
#include "lte_netif.h"
#include "nr_hold.h"
#include "sdr_os.h"

#define P sdr_console_printf
enum { GOT_IP = 1, STOPPED = 2 };

static EventGroupHandle_t events;
static esp_netif_t *phone;
static bool on;				/* started, and not stopped yet */
static volatile unsigned losses;	/* of the address */
static struct lte_event_connected ours;	/* our address, the name server's */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg;
	if (base == IP_EVENT) {
		if (id == IP_EVENT_PPP_LOST_IP) losses++, xEventGroupClearBits(events, GOT_IP), P("phone: lost its address\n");
		return;
	}
	switch (id) {
	case LTE_EVENT_CONNECTED: ours = *(const struct lte_event_connected *)data, xEventGroupSetBits(events, GOT_IP); break;
	case LTE_EVENT_DISCONNECTED: {
		const struct lte_event_disconnected *e = data;
		P("phone: %s: %s%s\n", e->had_ip ? "link ended" : "sign-in failed", lte_ue_err_text(e->reason), e->retry ? "; again" : "");
		break;
	}
	case LTE_EVENT_TEXT: P("text: from %s: %s\n", ((const struct lte_event_text *)data)->from, ((const struct lte_event_text *)data)->text); break;
	case LTE_EVENT_TEXT_DONE: P("text: ours %s\n", *(const bool *)data ? "is with the network" : "did not go through"); break;
	case LTE_EVENT_STOPPED: xEventGroupSetBits(events, STOPPED); break;
	default: break;
	}
}

static void heap(void) { P("heap: free %u, least %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)); }
static int32_t khz_of(const char *mhz) { return (int32_t)(strtof(mhz, NULL) * 100.0f + 0.5f) * 10; }

/* Receive only, on the radio's core: nr [band | MHz], sib1 <SSB MHz> [PCI]. */
static struct look { char **w; int n; TaskHandle_t asks; } look;
static void look_task(void *arg)
{
	const struct look *l = arg;
	struct lte_ue_config config = LTE_UE_CONFIG_DEFAULT;
	lte_ue_t *ue;
	if (lte_ue_start(&config, &ue) != LTE_UE_OK) P("the radio does not start\n");
	else if (!strcmp(l->w[0], "sib1")) (void)nr_find(khz_of(l->w[1]), l->n > 2 ? atoi(l->w[2]) : -1);
	else if (l->n < 2) nr_search(0, 0);
	else atoi(l->w[1]) < 100 ? nr_search(atoi(l->w[1]), 0) : nr_search(0, khz_of(l->w[1]));
	xTaskNotifyGive(l->asks);
	vTaskDelete(NULL);
}
static void cmd_look(char **w, int n)
{
	look = (struct look){w, n, xTaskGetCurrentTaskHandle()};
	if (xTaskCreatePinnedToCore(look_task, "look", CONFIG_LTE_NETIF_STACK, &look, 5, NULL, 1) == pdPASS) (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	else P("no memory\n");
}

/* card <IMSI> <K> <OPc> [access class]: only of a test network, since its number goes out unprotected. */
static bool hex16(const char *t, uint8_t out[16])
{
	unsigned v;
	for (int i = 0; i < 16; i++) {
		if (sscanf(t + 2 * i, "%2x", &v) != 1) return false;
		out[i] = (uint8_t)v;
	}
	return strlen(t) == 32;
}
static void cmd_card(char **w, int n)
{
	struct lte_ue_sim sim = {.classes = n > 4 ? (uint16_t)(1U << (atoi(w[4]) & 15)) : 0};
	const bool test = !strncmp(w[1], "001", 3) || !strncmp(w[1], "999", 3), good = test && strlen(w[1]) == 15 && hex16(w[2], sim.k) && hex16(w[3], sim.opc);
	strlcpy(sim.imsi, w[1], sizeof(sim.imsi));
	P("card: %s\n", !test ? "refused (only test networks, MCC 001 and 999)" : !good ? "refused (malformed)" : lte_netif_set_sim(&sim) == ESP_OK ? "ready" : "refused (off first)");
	memset(&sim, 0, sizeof(sim));
}

static void cmd_off(void)
{
	if (!on) return;
	lte_netif_stop(phone);
	const bool stopped = xEventGroupWaitBits(events, STOPPED, pdFALSE, pdFALSE, pdMS_TO_TICKS(40000)) & STOPPED;
	on = !stopped;
	struct lte_netif_stats s;
	lte_netif_stats(&s);
	P("off: %s; sign-ins %u, with an address %u, given up as silent %u; packets up %u down %u, dropped up %u down %u\n", stopped ? "stopped" : "NOT stopped", s.links, s.bearers, s.silent, (unsigned)s.ul,
	  (unsigned)s.dl, (unsigned)s.ul_drop, (unsigned)s.dl_drop);
	heap();
}

/* signin [SSB MHz] [step] [PCI]: online (no MHz, or 0: the phone finds the cell itself), and it stays so by itself until `off`. */
static void cmd_signin(int32_t khz, int step, int pci)
{
	struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
	config.tower.dl_khz = (uint32_t)khz, config.tower.pci = (uint16_t)pci;
	config.tx_gain = (int8_t)step, config.texts = true;
	cmd_off();
	(void)lte_netif_create(&config);	/* the new settings */
	xEventGroupClearBits(events, GOT_IP | STOPPED);
	const int64_t t = sdr_uptime_ms();
	const esp_err_t err = lte_netif_start(phone);
	on = err == ESP_OK;
	const EventBits_t got = on ? xEventGroupWaitBits(events, GOT_IP | STOPPED, pdFALSE, pdFALSE, pdMS_TO_TICKS(60000)) : 0;
	if (got & GOT_IP) P("signin: online after %d ms: address " IPSTR ", name server " IPSTR "\n", (int)(sdr_uptime_ms() - t), IP2STR(&ours.ip), IP2STR(&ours.dns));
	else P("signin: NOT online (%s)\n", err == ESP_OK ? got & STOPPED ? "stopped" : "still trying" : esp_err_to_name(err));
	heap();
}

/* A name or an address in figures. */
static bool address(const char *name, struct sockaddr_in *to)
{
	const struct addrinfo hints = {.ai_family = AF_INET, .ai_socktype = SOCK_STREAM};
	struct addrinfo *res = NULL;
	const int64_t t = sdr_uptime_ms();
	const int err = getaddrinfo(name, NULL, &hints, &res);
	if (err || !res) return P("name: %s: no answer (%d) after %d ms\n", name, err, (int)(sdr_uptime_ms() - t)), false;
	memcpy(to, res->ai_addr, sizeof(*to));
	freeaddrinfo(res);
	P("name: %s is %s, after %d ms\n", name, inet_ntoa(to->sin_addr), (int)(sdr_uptime_ms() - t));
	return true;
}

/* ping <seconds> [host]: one a second, the cell if none is named. */
static struct { unsigned answered, worst; uint64_t sum; } pings;
static void ping_good(esp_ping_handle_t h, void *arg)
{
	uint32_t ms = 0;
	(void)arg;
	(void)esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &ms, sizeof(ms));
	pings.answered++, pings.sum += ms;
	if (ms > pings.worst) pings.worst = ms;
}
static void cmd_ping(unsigned seconds, const char *host)
{
	struct sockaddr_in to = {.sin_addr.s_addr = ours.dns.addr};
	esp_ping_config_t config = ESP_PING_DEFAULT_CONFIG();
	const esp_ping_callbacks_t calls = {.on_ping_success = ping_good};
	const unsigned lost = losses;
	esp_ping_handle_t h;
	if (host && !address(host, &to)) return;
	memset(&pings, 0, sizeof(pings));
	config.target_addr.addr = to.sin_addr.s_addr;
	config.count = ESP_PING_COUNT_INFINITE, config.timeout_ms = 5000;
	if (esp_ping_new_session(&config, &calls, &h) != ESP_OK || esp_ping_start(h) != ESP_OK) return P("ping: no memory\n"), (void)0;
	for (unsigned s = 1; s <= seconds; s++) {
		uint32_t sent = 0;
		vTaskDelay(pdMS_TO_TICKS(1000));
		if (s % 30 && s != seconds) continue;
		if (s == seconds) (void)esp_ping_stop(h), vTaskDelay(pdMS_TO_TICKS(2500));	/* the last answer */
		(void)esp_ping_get_profile(h, ESP_PING_PROF_REQUEST, &sent, sizeof(sent));
		P("ping: %u s: %u sent, %u answered, mean %u ms, worst %u; address lost %u times\n", s, (unsigned)sent, pings.answered, pings.answered ? (unsigned)(pings.sum / pings.answered) : 0U, pings.worst, losses - lost);
	}
	(void)esp_ping_delete_session(h);
	heap();
}

/* get <host>[:port][/path]: a page or a file by HTTP over TCP, what came and how fast. */
static void cmd_get(char *url)
{
	static char buffer[1024];
	char *path = strchr(url, '/'), *port;
	if (path) *path++ = 0;
	if ((port = strchr(url, ':')) != NULL) *port++ = 0;
	struct sockaddr_in to = {0};
	if (!address(url, &to)) return;
	to.sin_family = AF_INET, to.sin_port = htons((uint16_t)(port ? atoi(port) : 80));
	const int s = socket(AF_INET, SOCK_STREAM, 0);
	const struct timeval wait = {.tv_sec = 40};
	(void)setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
	const int64_t t0 = sdr_uptime_ms();
	int n = snprintf(buffer, sizeof(buffer), "GET /%s HTTP/1.0\r\nHost: %s\r\n\r\n", path ? path : "", url), rc = connect(s, (const struct sockaddr *)&to, sizeof(to));
	if (rc == 0 && n < (int)sizeof(buffer)) rc = send(s, buffer, (size_t)n, 0) == n ? 0 : -1;
	int64_t first = 0;
	size_t bytes = 0;
	while (rc == 0 && (n = recv(s, buffer, sizeof(buffer) - 1, 0)) > 0) {
		if (!first) first = sdr_uptime_ms(), buffer[strcspn(buffer, "\r\n")] = 0, buffer[n] = 0, P("get: %s\n", buffer);
		bytes += (size_t)n;
	}
	const int ms = (int)(sdr_uptime_ms() - (first ? first : t0));
	if (rc || n) P("get: BROKE OFF (errno %d)\n", errno);
	P("get: %u bytes; the first after %d ms, then %d ms: %u bytes a second\n", (unsigned)bytes, first ? (int)(first - t0) : -1, ms, ms > 0 ? (unsigned)(1000ULL * bytes / (unsigned)ms) : 0U);
	(void)close(s);
	heap();
}

/* text <number> <words> */
static void cmd_text(char **w, int n)
{
	char t[481] = "";
	for (int i = 2; i < n; i++) strlcat(t, w[i], sizeof(t)), strlcat(t, i < n - 1 ? " " : "", sizeof(t));
	P("text: %s\n", esp_err_to_name(lte_netif_send_text(w[1], t)));
}

static bool run(char **w, int n)
{
	const char *const c = w[0];
	if ((!strcmp(c, "nr") && n <= 2) || (!strcmp(c, "sib1") && n >= 2)) on ? (void)P("off first\n") : cmd_look(w, n);
	else if (!strcmp(c, "card") && n >= 4) cmd_card(w, n);
	else if (!strcmp(c, "signin")) cmd_signin(n > 1 ? khz_of(w[1]) : 0, n > 2 ? atoi(w[2]) : CONFIG_LTE_NETIF_TX_GAIN, n > 3 ? atoi(w[3]) : -1);
	else if (!strcmp(c, "off")) cmd_off();
	else if (!strcmp(c, "wait") && n == 2) vTaskDelay(pdMS_TO_TICKS(1000U * (unsigned)atoi(w[1])));	/* quiet, for scripts */
	else if (!strcmp(c, "ping") && n >= 2) cmd_ping((unsigned)atoi(w[1]), n > 2 ? w[2] : NULL);
	else if (!strcmp(c, "name") && n == 2) (void)address(w[1], &(struct sockaddr_in){0});
	else if (!strcmp(c, "get") && n == 2) cmd_get(w[1]);
	else if (!strcmp(c, "text") && n >= 3) cmd_text(w, n);
	else return false;
	return true;
}

/* The console's `softsim load`, for a card that is not of a test network: it shows nothing of it, and a reset forgets it. */
static int sim_install(const char *hex, size_t len) { return lte_netif_set_sim_profile(hex, len) == ESP_OK ? 0 : -1; }
static const char *sim_clear(void) { return lte_netif_set_sim(NULL) == ESP_OK ? "SoftSIM profile empty" : "off first"; }

static void console(void *arg)
{
	static const struct lab_shell shell = {LTE_BUILD_STAMP, sim_install, lte_netif_has_sim, sim_clear, run};
	(void)arg;
	P("nr_phone " LTE_BUILD_STAMP " reset=%d: ready\n", (int)esp_reset_reason());
	heap();
	lab_shell_run(&shell);
}

void app_main(void)
{
	const struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	events = xEventGroupCreate();
	phone = lte_netif_create(&config);
	if (!events || !phone || esp_event_handler_instance_register(LTE_EVENT, ESP_EVENT_ANY_ID, on_event, NULL, NULL) != ESP_OK ||
	    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_LOST_IP, on_event, NULL, NULL) != ESP_OK ||
	    xTaskCreatePinnedToCore(console, "console", 5120, NULL, 2, NULL, 0) != pdPASS) P("nr_phone: no memory\n");
}
