/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The board's end of the USB port (tower_host.c) on a pty, and above it the part of apps/dect that `net` and `wire` have for it (app_pc.inc: cut out of
 * app_main.c by run.sh), for pc_test.py. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "dect_ip.h"
#include "sdr_os.h"
#include "tower_host.h"

static int port;
int sdr_console_getc(void) { uint8_t c; return read(port, &c, 1) == 1 ? c : -1; }
int sdr_console_write(const char *text, size_t n) { while (n) { const ssize_t k = write(port, text, n); if (k > 0) text += k, n -= (size_t)k; else usleep(100); } return 0; }
int sdr_console_printf(const char *format, ...)
{
	char text[128];
	va_list a;
	va_start(a, format);
	const int n = vsnprintf(text, sizeof(text), format, a);
	va_end(a);
	return sdr_console_write(text, (size_t)n), n;
}
int64_t sdr_uptime_ms(void) { struct timespec t; return clock_gettime(CLOCK_MONOTONIC, &t), t.tv_sec * 1000LL + t.tv_nsec / 1000000; }
void sdr_sleep_us(uint32_t us) { usleep(us); }
static char typed[256];
static void keep_typed(uint8_t c) { const size_t n = strlen(typed); if (n < sizeof(typed) - 1) typed[n] = (char)c; }
const char *board_open(int fd) { return port = fd, tower_host_console = keep_typed, typed; }

/* FreeRTOS, and the radio's core: at each tick it does what poll() does. */
typedef int MessageBufferHandle_t;
#define P sdr_console_printf
static struct { struct dect_mac mac; bool stop; } link_;
#define link link_
static volatile bool runs;
static volatile int taken;	/* bytes of the last packet the radio took; -1: it shall take one */
static size_t xMessageBufferSend(MessageBufferHandle_t b, const void *p, size_t n, int wait) { return (void)b, (void)p, (void)wait, n; }
static size_t xMessageBufferReceive(MessageBufferHandle_t b, void *p, size_t n, int wait) { return (void)b, (void)p, (void)n, (void)wait, 0; }
static void vTaskDelay(int ticks);
#include "app_pc.inc"
static void vTaskDelay(int ticks)
{
	uint8_t packet[DECT_IP_MOST];
	drop(&link.mac);
	if (taken < 0 && link.mac.linked && take(NULL, packet)) taken = packet[39];
	runs = !link.stop, usleep(1000 * (useconds_t)ticks);
}
void board_serve(bool fixed) { link.stop = false, runs = true, ip = (struct dect_ip){.next = take, .got = got, .known = true}, serve(fixed); }
void board_link(bool on, uint32_t peer) { link.mac.peer = peer, link.mac.sink = 1, link.mac.linked = on; }
int board_take(void) { taken = -1; for (int i = 0; i < 300 && taken < 0; i++) usleep(1000); return taken; }
int board_waits(void) { return (int)down_size; }
