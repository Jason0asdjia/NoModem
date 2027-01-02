/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See phone_shell.h. */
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
#include "phone_shell.h"
#include "sdr_os.h"

#define P sdr_console_printf
enum { GOT_IP = 1, STOPPED = 2 };

static EventGroupHandle_t events;
static esp_netif_t *phone;
static const char *title;
static bool (*own)(char **w, int n);
static bool on;				/* started, and not stopped yet */
static volatile unsigned losses;	/* of the address */
static struct lte_event_connected ours;	/* our address, the name server's */
#ifdef CONFIG_LTE_RADIO_DECT
enum { family = AF_INET6, address_size = sizeof(struct sockaddr_in6) };
#include "dect_phone.h"
#else
enum { family = AF_INET, address_size = sizeof(struct sockaddr_in) };
#endif
/* An address in figures: of two at once. */
static const char *figures(const void *address)
{
	static char text[2][46];
	static int turn;
	return inet_ntop(family, address, text[turn ^= 1], sizeof(text[0]));
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
	(void)arg;
	if (base == IP_EVENT) {
		if (id == IP_EVENT_PPP_LOST_IP) losses++, xEventGroupClearBits(events, GOT_IP), P("phone: lost its address\n");
		return;
	}
	switch (id) {
	case LTE_EVENT_CONNECTED: ours = *(const struct lte_event_connected *)data, xEventGroupSetBits(events, GOT_IP), P("phone: online\n"); break;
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

static struct { void (*f)(void *arg); void *arg; TaskHandle_t asks; } job;
static void job_task(void *arg)
{
	struct lte_ue_config config = LTE_UE_CONFIG_DEFAULT;
	lte_ue_t *ue;
	(void)arg;
	config.tx_gain = CONFIG_LTE_NETIF_TX_GAIN;
	if (lte_ue_start(&config, &ue) != LTE_UE_OK) P("the radio does not start\n");
	else job.f(job.arg);
	xTaskNotifyGive(job.asks);
	vTaskDelete(NULL);
}
void phone_shell_radio(void (*f)(void *arg), void *arg)
{
	if (on) { P("off first\n"); return; }
	job.f = f, job.arg = arg, job.asks = xTaskGetCurrentTaskHandle();
	if (xTaskCreatePinnedToCore(job_task, "job", CONFIG_LTE_NETIF_STACK, NULL, SDR_TASK_PRIO_BASE - SDR_TASK_PRIO_RADIO, NULL, 1) == pdPASS) (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	else P("no memory\n");
}

/* Only of a test network, since its number goes out unprotected. */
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

void phone_shell_signin(const struct lte_netif_config *config)
{
	cmd_off();
	(void)lte_netif_create(config);		/* the new settings */
	xEventGroupClearBits(events, GOT_IP | STOPPED);
	const int64_t t = sdr_uptime_ms();
	const esp_err_t err = lte_netif_start(phone);
	on = err == ESP_OK;
	const EventBits_t got = on ? xEventGroupWaitBits(events, GOT_IP | STOPPED, pdFALSE, pdFALSE, pdMS_TO_TICKS(60000)) : 0;
	if (got & GOT_IP) P("signin: online after %d ms: address %s, name server %s\n", (int)(sdr_uptime_ms() - t), figures(&ours.ip), figures(&ours.dns));
	else P("signin: NOT online (%s)\n", err == ESP_OK ? got & STOPPED ? "stopped" : "still trying" : esp_err_to_name(err));
	heap();
}

/* A name or an address in figures. */
static bool address(const char *name, struct sockaddr_storage *to, ip_addr_t *bare)
{
	const struct addrinfo hints = {.ai_family = family, .ai_socktype = SOCK_STREAM};
	struct addrinfo *res = NULL;
	const int64_t t = sdr_uptime_ms();
	const int err = getaddrinfo(name, NULL, &hints, &res);
	if (err || !res) return P("name: %s: no answer (%d) after %d ms\n", name, err, (int)(sdr_uptime_ms() - t)), false;
	memcpy(to, res->ai_addr, res->ai_addrlen);
	freeaddrinfo(res);
	memset(bare, 0, sizeof(*bare));
#ifdef CONFIG_LTE_RADIO_DECT
	inet6_addr_to_ip6addr(ip_2_ip6(bare), &((const struct sockaddr_in6 *)to)->sin6_addr);
	IP_SET_TYPE(bare, IPADDR_TYPE_V6);
#else
	bare->addr = ((const struct sockaddr_in *)to)->sin_addr.s_addr;
#endif
	P("name: %s is %s, after %d ms\n", name, figures(bare), (int)(sdr_uptime_ms() - t));
	return true;
}

static struct { unsigned answered, worst; uint64_t sum; } pings;
static void ping_good(esp_ping_handle_t h, void *arg)
{
	uint32_t ms = 0;
	(void)arg;
	(void)esp_ping_get_profile(h, ESP_PING_PROF_TIMEGAP, &ms, sizeof(ms));
	pings.answered++, pings.sum += ms;
	if (ms > pings.worst) pings.worst = ms;
}
static void cmd_ping(unsigned seconds, const char *host, unsigned every)
{
	struct sockaddr_storage to;
	esp_ping_config_t config = ESP_PING_DEFAULT_CONFIG();
	const esp_ping_callbacks_t calls = {.on_ping_success = ping_good};
	const unsigned lost = losses;
	esp_ping_handle_t h;
	config.data_size = MIN(config.data_size, LTE_UE_HOLD_MTU - 48U);	/* in one packet: our cells do not put pieces together */
	memcpy(&config.target_addr, &ours.dns, sizeof(ours.dns));
#ifdef CONFIG_LTE_RADIO_DECT
	IP_SET_TYPE(&config.target_addr, IPADDR_TYPE_V6);
#endif
	if (host && !address(host, &to, &config.target_addr)) return;
	memset(&pings, 0, sizeof(pings));
	config.count = ESP_PING_COUNT_INFINITE, config.timeout_ms = 10000, config.interval_ms = 1000 * (every ? every : 1);
	if (esp_ping_new_session(&config, &calls, &h) != ESP_OK || esp_ping_start(h) != ESP_OK) return P("ping: no memory\n"), (void)0;
	for (unsigned s = 1; s <= seconds; s++) {
		uint32_t sent = 0;
		vTaskDelay(pdMS_TO_TICKS(1000));
		if (s % 30 && s != seconds) continue;
		if (s == seconds) (void)esp_ping_stop(h), vTaskDelay(pdMS_TO_TICKS(config.timeout_ms + 500));	/* the last answer */
		(void)esp_ping_get_profile(h, ESP_PING_PROF_REQUEST, &sent, sizeof(sent));
		P("ping: %u s: %u sent, %u answered, mean %u ms, worst %u; address lost %u times\n", s, (unsigned)sent, pings.answered, pings.answered ? (unsigned)(pings.sum / pings.answered) : 0U, pings.worst, losses - lost);
	}
	(void)esp_ping_delete_session(h);
	heap();
}

/* A page or a file by HTTP over TCP, what came and how fast. */
static void cmd_get(char *url)
{
	static char buffer[1024];
	char *path = strchr(url, '/'), *port;
	if (path) *path++ = 0;
	if ((port = strchr(url, ':')) != NULL) *port++ = 0;
	struct sockaddr_storage to = {0};
	if (!address(url, &to, &(ip_addr_t){0})) return;
	((struct sockaddr_in *)&to)->sin_port = htons((uint16_t)(port ? atoi(port) : 80));	/* the same place in IPv6's */
	const int s = socket(family, SOCK_STREAM, 0);
	const struct timeval wait = {.tv_sec = 40};
	(void)setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof(wait));
	const int64_t t0 = sdr_uptime_ms();
	int n = snprintf(buffer, sizeof(buffer), "GET /%s HTTP/1.0\r\nHost: %s\r\n\r\n", path ? path : "", url), rc = connect(s, (const struct sockaddr *)&to, address_size);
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

static void cmd_text(char **w, int n)
{
	static char t[640];	/* a line */
	t[0] = 0;
	for (int i = 2; i < n; i++) strlcat(t, w[i], sizeof(t)), strlcat(t, i < n - 1 ? " " : "", sizeof(t));
	P("text: %s\n", esp_err_to_name(lte_netif_send_text(w[1], t)));
}

static bool run(char **w, int n)
{
	const char *const c = w[0];
	if (own(w, n)) return true;
	if (!strcmp(c, "card") && n >= 4) cmd_card(w, n);
	else if (!strcmp(c, "off")) cmd_off();
	else if (!strcmp(c, "wait") && n == 2) vTaskDelay(pdMS_TO_TICKS(1000U * (unsigned)atoi(w[1])));
	else if (!strcmp(c, "ping") && n >= 2) cmd_ping((unsigned)atoi(w[1]), n > 2 && strcmp(w[2], "-") ? w[2] : NULL, n > 3 ? (unsigned)atoi(w[3]) : 1);
	else if (!strcmp(c, "name") && n == 2) (void)address(w[1], &(struct sockaddr_storage){0}, &(ip_addr_t){0});
	else if (!strcmp(c, "get") && n == 2) cmd_get(w[1]);
	else if (!strcmp(c, "text") && n >= 3) cmd_text(w, n);
	else return false;
	return true;
}

/* The console's `softsim load`, for a card that is not of a test network: it shows nothing of it, and a reset forgets it. */
#ifdef CONFIG_LTE_RADIO_DECT
static int sim_install(const char *hex, size_t len) { return on ? -1 : dect_link_set_keys(hex, len); }	/* no SIM: the network's keys */
static bool sim_loaded(void) { return dect_link_keys() != NULL; }
#else
static int sim_install(const char *hex, size_t len) { return lte_netif_set_sim_profile(hex, len) == ESP_OK ? 0 : -1; }
static bool sim_loaded(void) { return lte_netif_has_sim(); }
#endif
static const char *sim_clear(void) { return lte_netif_set_sim(NULL) == ESP_OK ? "SoftSIM profile empty" : "off first"; }

static void console(void *arg)
{
	static const struct lab_shell shell = {LTE_BUILD_STAMP, sim_install, sim_loaded, sim_clear, run};
	(void)arg;
	P("%s " LTE_BUILD_STAMP " reset=%d: ready\n", title, (int)esp_reset_reason());
	heap();
	lab_shell_run(&shell);
}

void phone_shell_start(const char *name, bool (*commands)(char **w, int n))
{
	const struct lte_netif_config config = LTE_NETIF_CONFIG_DEFAULT();
	title = name, own = commands;
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	events = xEventGroupCreate();
	phone = lte_netif_create(&config);
	if (!events || !phone || esp_event_handler_instance_register(LTE_EVENT, ESP_EVENT_ANY_ID, on_event, NULL, NULL) != ESP_OK ||
	    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_PPP_LOST_IP, on_event, NULL, NULL) != ESP_OK ||
	    xTaskCreatePinnedToCore(console, "console", 5120, NULL, 2, NULL, 0) != pdPASS) P("%s: no memory\n", name);
}
