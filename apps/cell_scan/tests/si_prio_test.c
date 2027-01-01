/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* si_prio.c against made-up cells: what it reads, how long it takes, and when it stops. Build with tests/si_prio_test.sh. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

void sdr_sleep_ms(uint32_t ms);	/* not in the stand-in sdr_os.h */
int sdr_console_getc(void);
#include "../main/si_prio.c"

/* Messages from an independent encoder (pycrate, TS 36.331 release 18), random but for the priorities of SIB3, 5, 6 and 7. */
static const struct {
	const char *name, *prio, *hex;
} messages[] = {
	{"SIB2 with SRS and MBSFN, SIB3", "4---",
	 "0081ace43c022cbaf93a2fff537c388eea280c7e3a5a7590822751440680159721c6a160b00cfff3c003f6f4"},
	{"the same of a newer release", "2---",
	 "00830b8010afd01da2800bc03c01eb98bfff0762c040247603c1f48004ce8b8038023710018002a474a01a60900c0600003f"
	 "c6a914051f600300050b0002c004c0001b60fa0b0a16920043f00075db18003400"},
	{"SIB3, SIB4, SIB5", "06--",
	 "01059803efff0a03f540bd000dbee27df2fbd800b04006fb8240507dc3337274b80af82761f761feeb0016214fb99ad6dc07"
	 "b626f290eec4b88a0845e501482054a000061e81f810"},
	{"SIB5 of a newer release", "-7--",
	 "000e2edf19e003ff8fd00a30301fff8800909819961b9f3c3e00b68a1cb198ffffe8b0a7fffeb80000706c00001b5c9bf688"
	 "26000001fbb1007000028001feeb003c00b001be19805487d9049ec0c5a3ef00103e3f7f400110008080c000"},
	{"SIB19, SIB6, SIB7", "--31",
	 "0143808011c80003ff00000e7abe002981ec9dffe000c01fff940053e257c89ae2bbfab42511f5d817be1a3f8b913d2001ff"
	 "81821fffff1b8b4163575fca3001f0"},
	{"SIB7 with lists, SIB6 of a newer release", "--25",
	 "0095ad122f03ff9d568340032a224000b37c9779ed9ffd25a200010467007ffe0fde71d69c7fe9804000400594dfffd7c179"
	 "64c050c116ca18f82f9ce708dffdf4c0"},
	{"SIB5 and SIB6 without a priority", "----",
	 "008c117fffa260f8263fbabee300f001622800007ff78003f0"},
};
/* SIB1s of the same encoder: their messages' periods and SIBs, and the window. */
static const char own_cell[] = "60400403000100000015c18000081fc0";		/* 160 ms: SIB2 only, as apps/cell_tower */
static const char two[] = "60400403000100000015c180004040c227f0";	/* 80 ms: SIB3; 640 ms: SIB5; window 10 ms */
static const char four[] = "60400403000100000015c1800040c01111c00c97e0";	/* 80 ms: SIB3, 4, 5; 160 ms: SIB19, 6, 7; window 20 ms */
static const char slow[] = "60400403000100000015c180004041822df0";	/* 80 ms: SIB3; 5120 ms: SIB5; window 40 ms */

static size_t bytes(const char *hex, uint8_t *out)
{
	size_t n = 0;
	for (unsigned v; sscanf(hex + 2 * n, "%2x", &v) == 1; n++) out[n] = (uint8_t)v;
	return n;
}

int scan_diag;
int sdr_console_printf(const char *fmt, ...) { (void)fmt; return 0; }

/* The cell: message k is messages[sends[k]], from subframe `late` of its window on; -1: it is never readable. */
static uint64_t cycles;
static unsigned key_ms, tries, late, window_ms, period_ms[2], sfn;
static int sends[2];
uint64_t sdr_cycles64(void) { return cycles; }
void sdr_sleep_ms(uint32_t ms) { cycles += ms * 240000ULL; }
int sdr_console_getc(void) { return key_ms && cycles / 240000U >= key_ms ? 'x' : -1; }
int scan_si(const struct scan_clock *clock, uint32_t ms, uint8_t *out, size_t size)
{
	assert(clock->frame_start + ms * 240000ULL >= cycles + 3U * 240000U && size >= 300);	/* in time for the radio */
	cycles = clock->frame_start + (ms + 65U) * 240000ULL;	/* captured and decoded */
	tries++;
	for (unsigned k = 0; k < 2; k++) {
		const unsigned in = (sfn * 10U + ms) % period_ms[k] - k * window_ms;
		if (in < window_ms) return in < late || sends[k] < 0 ? -1 : (int)bytes(messages[sends[k]].hex, out);
	}
	return -1;
}

/* Reads a cell; its priorities as text. *ms: the time it took. */
static const char *reads(const char *sib1_hex, unsigned window, unsigned p0, unsigned p1, int m0, int m1, unsigned *ms)
{
	static char text[5];
	static struct cell c;
	uint8_t sib1[64];
	const int n = (int)bytes(sib1_hex, sib1);
	c = (struct cell){.sfn = (int)(sfn = 1021)};
	assert(sib1_cell(sib1, n, &c.si) == 0);
	window_ms = window, period_ms[0] = p0, period_ms[1] = p1, sends[0] = m0, sends[1] = m1, tries = 0;
	cycles = 123456789;
	const struct scan_clock clock = {.frame_start = cycles - 30U * 240000U};
	const uint64_t t = cycles;
	assert(si_prio_read(&c, sib1, n, &clock) == (key_ms != 0));
	*ms = (unsigned)((cycles - t) / 240000U);
	for (int i = 0; i < 4; i++) text[i] = (char)(c.prio[i] ? '0' + c.prio[i] - 1 : '-');
	return text;
}

int main(void)
{
	uint8_t b[320];
	for (size_t i = 0; i < sizeof(messages) / sizeof(messages[0]); i++) {
		uint8_t prio[4] = {0};
		const size_t n = bytes(messages[i].hex, b);
		assert(si_message(b, n, prio) > 0);
		for (int k = 0; k < 4; k++) assert((prio[k] ? '0' + prio[k] - 1 : '-') == messages[i].prio[k]);
		for (size_t cut = 1; cut < n; cut++) (void)si_message(b, cut, prio);	/* under the address sanitizer */
	}
	unsigned ms;
	assert(!strcmp(reads(own_cell, 10, 160, 160, 0, -1, &ms), "----") && tries == 0 && ms == 0);
	assert(!strcmp(reads(two, 10, 80, 640, 0, 3, &ms), "47--") && tries == 2 && ms < 800);
	assert(!strcmp(reads(four, 20, 80, 160, 2, 4, &ms), "0631") && tries == 2 && ms < 400);
	late = 7;	/* sent late in its window */
	assert(!strcmp(reads(two, 10, 80, 640, 0, 3, &ms), "47--") && ms < 7000);
	late = 0;
	assert(!strcmp(reads(two, 10, 80, 640, -1, 3, &ms), "-7--") && ms < 5000);	/* one unreadable message: the other is read */
	assert(!strcmp(reads(two, 10, 80, 640, 0, -1, &ms), "4---") && ms <= 10100);	/* nothing left from the cell before */
	assert(!strcmp(reads(slow, 40, 80, 5120, 0, -1, &ms), "4---") && ms <= 10100);
	key_ms = 123456789 / 240000U + 1000U;
	assert(!strcmp(reads(slow, 40, 80, 5120, 0, -1, &ms), "4---") && ms <= 1020);
	printf("si_prio: %zu messages, 8 cells\n", sizeof(messages) / sizeof(messages[0]));
	return 0;
}
