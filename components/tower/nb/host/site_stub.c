/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What nb_site.c needs on the PC, for site_test.py: the published test card, the console. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nb_site.h"

static struct tower_sub card = {.imsi = "001010000000001", .key = {0x46, 0x5b, 0x5c, 0xe8, 0xb1, 0x99, 0xb4, 0x9f, 0xaa, 0x5f, 0x0a, 0x2e, 0xe2, 0x38, 0xa6, 0xbc},
	.opc = {0xcd, 0x63, 0xcb, 0x71, 0x95, 0x4a, 0x9f, 0x4e, 0x48, 0xa5, 0x99, 0x4e, 0x37, 0xa0, 0x2b, 0xaf}, .amf = {0x80}, .sqn = 32};
static void (*say)(const char *);
void test_say(void (*f)(const char *)) { say = f; }
static void fill(void *to, size_t n) { for (uint8_t *p = to; n; n--) *p++ = (uint8_t)rand(); }
void test_begin(unsigned area) { nb_site_begin(&(const struct nb_cell){.pci = (uint16_t)(area + 1), .mcc = 1, .mnc = 1, .tac = (uint16_t)area, .id = 1, .nrs_dbm = -15}, &card, 1, fill); }
void test_heard(uint32_t n, struct nb_air *a) { struct nb_heard h; nb_site_listen(n, a, &h), nb_site_heard(&h); }
int sdr_console_printf(const char *f, ...)
{
	char line[300];
	va_list a;
	va_start(a, f), vsnprintf(line, sizeof(line), f, a), va_end(a);
	if (say) say(line);
	return 0;
}
/* The PC's end of the port (tower_host.h). */
static uint8_t port[2048];
static size_t in, out;
int64_t test_ms;
void test_port(const uint8_t *p, size_t n) { while (n--) port[in++ % sizeof(port)] = *p++; }
int64_t sdr_uptime_ms(void) { return test_ms; }
void sdr_sleep_us(uint32_t us) { (void)us; }
int sdr_console_getc(void) { return in == out ? -1 : port[out++ % sizeof(port)]; }
int sdr_console_write(const char *s, size_t n) { return sdr_console_printf("%.*s", (int)n, s); }
void *pusch_arena_alloc(unsigned n) { (void)n; return NULL; }
void pusch_arena_mark(void) {}
