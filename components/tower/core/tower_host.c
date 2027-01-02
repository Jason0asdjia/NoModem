/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See tower_host.h. */
#ifdef TOWER_HOST
#include "tower_host.h"

#include <stdio.h>
#include <string.h>

#include "sdr_os.h"

void (*tower_host_console)(uint8_t c);
struct tower_host_count tower_host_count;
uint32_t tower_host_uplink;
enum { gone = 30, wait = TOWER_HOST_HEAD > 2 ? 10000 : 1000 };	/* ms, for a packet: in NB-IoT the one before it takes a second */
static unsigned unanswered = gone;	/* Our questions, one a second, since the PC's last answer; gone: the path is off */

static uint32_t now(void) { return (uint32_t)sdr_uptime_ms(); }

bool tower_host_on(void) { return unanswered < gone; }

void tower_host_up(const uint8_t *ip, size_t size)
{
	static const char hex[] = "0123456789abcdef";	/* (the cell stands still meanwhile: snprintf() is too slow) */
	tower_host_count.up++;
	for (size_t at = 0; at < size; at += 24) {
		char line[56];
		int n = snprintf(line, sizeof(line), at ? "ip-" : "ip+");
		for (size_t i = at; i < size && i < at + 24; i++) line[n++] = hex[ip[i] >> 4], line[n++] = hex[ip[i] & 15];
		line[n++] = '\n';
		(void)sdr_console_write(line, (size_t)n);
	}
}

static uint8_t in[2 + TOWER_HOST_MTU];
/* Its length by itself, and where the last four bytes of its receiver are: IPv4's address, or an IPv6 device's number (DECT NR+). */
static size_t length(void) { return in[2] >> 4 == 6 ? 40 + ((size_t)in[6] << 8 | in[7]) : in[2] == 0x45 ? (size_t)in[4] << 8 | in[5] : 0; }
static const uint8_t *whose(void) { return in + 2 + (in[2] >> 4 == 6 ? 36 : 16); }
static size_t got;		/* bytes of an answer that are here */
static uint32_t since, asked;	/* ms: the last one came; the last question, 0: it is answered */

size_t tower_host_down(const uint8_t ue[4], uint8_t *ip, size_t capacity)
{
	size_t size = 0;
	/* The port holds 64 bytes, the rest of a packet follows within microseconds. */
	for (int c, idle = 0; got < 2 || got < (size = 2 + ((size_t)in[0] << 8 | in[1]));) {
		if ((c = sdr_console_getc()) < 0) {
			if (!got || ++idle > 50) break;
			sdr_sleep_us(10);
			continue;
		}
		since = now();
		idle = 0;
		if (!got && c > TOWER_HOST_MTU >> 8) {	/* No size begins like this */
			if (tower_host_console) tower_host_console((uint8_t)c);
		} else if (got < sizeof(in)) in[got++] = (uint8_t)c;
	}
	bool whole = got >= 2 && got == size;
	if (whole && size > 2 && length() != size - 2) {	/* Out of step: a new start */
		while (sdr_console_getc() >= 0) sdr_sleep_us(10);
		whole = false;
		got = 0;
	}
	const bool ours = whole && size > 2 && size - 2 <= capacity && (!ue || !memcmp(whose(), ue, 4));
	if (ours) memcpy(ip, in + 2, size - 2), tower_host_count.down++;
	if (whole) unanswered = 0;
	/* A packet for another phone waits for it; the rest of a broken one a second. */
	const bool late = got && now() - since > (whole ? wait : 1000);
	tower_host_count.late += late && whole && size > 2 && !ours;
	if (ours || (whole && size == 2) || late) got = asked = 0;
	if (!got && capacity && (!asked || now() - asked > 1000)) {
		(void)sdr_console_printf("ip? %u %lu\n", (unsigned)(capacity < TOWER_HOST_MTU ? capacity : TOWER_HOST_MTU), (unsigned long)tower_host_uplink);
		asked = now();
		unanswered += unanswered < gone;
	}
	return ours ? size - 2 : 0;
}

static bool complete(void) { return got > 2 + 20 && got == 2 + ((size_t)in[0] << 8 | in[1]); }
static void drop(void) { got = asked = 0, tower_host_count.late++; }

bool tower_host_waits(const uint8_t ue[4], bool keep)
{
	(void)tower_host_down((const uint8_t[4]){0}, NULL, tower_host_on() ? TOWER_HOST_MTU : 0);
	const bool here = complete() && !memcmp(whose(), ue, 4);
	if (here && keep) since = now();
	else if (here) drop();
	return here && keep;
}

uint8_t *tower_host_stranger(const uint8_t first[4], uint32_t here, size_t *size)
{
	const unsigned who = (uint8_t)(whose()[3] - first[3]);
	if (!complete() || in[2] != 0x45 || (who < 32 && here >> who & 1U && !memcmp(whose(), first, 2))) return NULL;
	*size = got - 2;
	drop();
	return in + 2;
}
#endif
