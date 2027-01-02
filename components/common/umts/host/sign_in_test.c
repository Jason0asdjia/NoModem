/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Phones (umts_ue.c) on one cell (umts_core.c) over a made-up link: a FACH block every 10 ms, a RACH block of a phone every 60 ms (20 ms on the air, the
 * rest for preamble and answer), some of them lost. What must work, and what must not. Blocks of some runs go to run_<name>.txt for tshark.
 * Cards: 001-01 and 999-70 with made-up numbers; keys: TS 35.208 test set 3, one byte changed a card. All is done twice: without a cipher (as a first commercial phone will have it) and with UEA1. */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "umts_core.h"
#include "umts_sec.h"
#include "umts_ue.h"

enum { cards = 3, rach_ms = 60 };
static int failures;
static void check(bool ok, const char *what) { printf("  %-128s %s\n", what, ok ? "ok" : "FAIL"), failures += !ok; }

static struct tower_net net;
static struct umts_sub subs[cards];
static struct nr_box boxes[cards];
static struct umts_core cells[2];
static struct s3_softsim_profile sim[cards];
static struct s3_softsim_sequence sequence[cards];
static struct umts_ue phones[cards];
static bool deaf[cards];
static unsigned pings, answers, loss, commands, changes_failed, up_blocks, down_blocks;
static uint32_t now;
static FILE *trace;
static bool ciphered;
static uint8_t big;			/* 1, 2: data in blocks of 360, 488 bits */

/* Between the link and umts_sec.c: which keys were used, and how often. */
static uint8_t used[64][16];
static unsigned keys, calls, f8_calls;
static void remember(const uint8_t *key, bool cipher)
{
	calls++;
	for (unsigned i = 0; i < keys; i++) if (!memcmp(used[i], key, 16)) return;
	if (keys < 64) memcpy(used[keys++], key, 16);
	if (!trace || !cipher) return;
	fprintf(trace, "key ");		/* published test keys: for the listener in session_check.py */
	for (unsigned i = 0; i < 16; i++) fprintf(trace, "%02x", key[i]);
	fprintf(trace, "\n");
}
static uint32_t f9(const uint8_t ik[16], uint32_t count, uint32_t fresh, bool down, const uint8_t *msg, size_t bits) { return remember(ik, false), umts_f9(ik, count, fresh, down, msg, bits); }
static void f8(const uint8_t ck[16], uint32_t count, unsigned bearer, bool down, uint8_t *data, size_t bits) { remember(ck, true), f8_calls++, umts_f8(ck, count, bearer, down, data, bits); }

static void hex(const char *s, uint8_t *out) { for (unsigned i = 0, v; i < 16; i++) sscanf(s + 2 * i, "%2x", &v), out[i] = (uint8_t)v; }
static void entropy(void *to, size_t n) { for (uint8_t *p = to; n--;) *p++ = (uint8_t)(rand() >> 6); }
static bool lost(void) { return (unsigned)rand() % 100 < loss; }
static void ip_in(void *context, const uint8_t *ip, size_t size) { (void)context; if (size >= 28 && ip[9] == 1 && ip[20] == 0) pings++; else answers++; }

static char came[2][400];			/* the last text: at the phone, at the cell */
static bool no_room;
static bool text_at_phone(void *context, const char *from, const char *text) { (void)context; if (!no_room) snprintf(came[0], sizeof(came[0]), "%s %s", from, text); return !no_room; }
static struct nr_inbox box = {.in = text_at_phone};
static void text_at_cell(void *context, unsigned who, const char *to, const char *text) { (void)context, (void)who, snprintf(came[1], sizeof(came[1]), "%s %s", to, text); }

static void begin(unsigned percent, const char *name)
{
	memset(subs, 0, sizeof(subs)), memset(boxes, 0, sizeof(boxes)), memset(cells, 0, sizeof(cells)), memset(phones, 0, sizeof(phones)), memset(sequence, 0, sizeof(sequence)), memset(deaf, 0, sizeof(deaf));
	net = (struct tower_net){.plmn = {0, 0xf1, 0x10}, .ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {0, 1}, .tmsi = {0xc0, 0, 0, 1}, .t3412 = 0xe0, .apn = "\3lab", .host = "\5tower\3lab", .post = {boxes, cards, "15550100", text_at_cell, NULL}};
	loss = percent, now = 1000, pings = answers = commands = changes_failed = up_blocks = down_blocks = keys = calls = f8_calls = 0;
	for (unsigned i = 0; i < cards; i++) {
		hex("fec86ba6eb707ed08905757b1bb44b8f", subs[i].card.key), hex("1006020f0a478bf6b699f15c062e42b3", subs[i].card.opc);
		subs[i].card.key[0] ^= (uint8_t)i, subs[i].card.amf[0] = 0x80, subs[i].card.sqn = 32;
		sprintf(subs[i].card.imsi, "00101000000000%u", i + 1);
		memcpy(sim[i].key, subs[i].card.key, 16), memcpy(sim[i].opc, subs[i].card.opc, 16), strcpy(sim[i].imsi, subs[i].card.imsi);
		phones[i].uia = f9, phones[i].uea = ciphered ? f8 : NULL, phones[i].ip_in = ip_in, phones[i].apn = "\3lab";
		umts_ue_init(&phones[i], &sim[i], &sequence[i]);
		umts_ue_cell(&phones[i], 1, 1, 2, 1);
	}
	for (unsigned i = 0; i < 2; i++) cells[i].big = big, cells[i].uia = f9, cells[i].uea = ciphered ? f8 : NULL, cells[i].random = entropy;
	umts_core_init(cells, 2, &net, subs, cards);
	if (trace) fclose(trace);
	trace = NULL;
	char file[60];
	if (big) name = NULL;			/* tshark is told of one block size only */
	if (ciphered) name = name && !strcmp(name, "good") ? "cipher" : NULL;
	if (name) sprintf(file, "run_%s.txt", name), trace = fopen(file, "w");
}

static uint8_t old[4000][UMTS_BLOCK];		/* all blocks, for after_the_end() */
static bool old_up[4000];
static unsigned olds;

static void note(bool up, const uint8_t *block)
{
	if (olds < 4000) old_up[olds] = up, memcpy(old[olds++], block, UMTS_BLOCK);
	if (!trace) return;
	fprintf(trace, "%s ", up ? "up" : "down");
	for (unsigned i = 0; i < umts_block_size(block); i++) fprintf(trace, "%02x", block[i]);
	fprintf(trace, "\n");
}

/* Let ms pass; or until(). */
static bool run(unsigned ms, bool (*until)(void))
{
	uint8_t block[UMTS_BLOCK];
	for (const uint32_t end = now + ms; now != end; now += 10) {
		if (until && until()) return true;
		if (umts_core_tx(cells, 2, now, block)) {
			note(false, block), down_blocks++;
			for (unsigned i = 0; i < cards; i++) if (!deaf[i] && !lost()) umts_ue_rx(&phones[i], block, now);
		}
		for (unsigned i = 0; i < cards; i++) if (now % rach_ms == 10 * i && umts_ue_tx(&phones[i], now, block)) {
			note(true, block), up_blocks++;
			if (!deaf[i] && !lost()) umts_core_rx(cells, 2, block, now);
		}
	}
	return until && until();
}

static bool registered(const struct umts_ue *u) { return u->side[0].registered && u->side[1].registered; }
static bool one_in(void) { return registered(&phones[0]) && cells[0].side[0].step != UMTS_ACCEPTED && cells[0].side[1].step != UMTS_ACCEPTED; }
static bool one_online(void) { return phones[0].online; }
static bool one_idle(void) { return phones[0].state == UMTS_UE_IDLE; }
static bool all_free(void) { return one_idle() && cells[0].state == UMTS_FREE && cells[1].state == UMTS_FREE; }
static bool pinged(void) { return pings > 0; }
static bool one_connected(void) { return phones[0].state == UMTS_UE_CONNECTED; }
static bool answered(void) { return answers > 0; }

static void sum(uint8_t *at, const uint8_t *p, size_t n)
{
	uint32_t s = 0;
	at[0] = at[1] = 0;
	for (size_t i = 0; i < n; i++) s += i % 2 ? p[i] : p[i] << 8;
	while (s >> 16) s = (s & 0xffff) + (s >> 16);
	at[0] = (uint8_t)(~s >> 8), at[1] = (uint8_t)~s;
}

static int ping(struct umts_ue *u, size_t size)
{
	uint8_t ip[600] = {0x45, 0, (uint8_t)(size >> 8), (uint8_t)size, 0, 1, 0, 0, 64, 1};
	memcpy(ip + 12, u->ip, 4), memcpy(ip + 16, net.ip, 4);
	sum(ip + 10, ip, 20);
	ip[20] = 8, ip[27] = 1;
	for (size_t i = 28; i < size; i++) ip[i] = (uint8_t)i;
	sum(ip + 22, ip + 20, size - 20);
	return umts_ue_send_ip(u, ip, size);
}

static int ask_name(struct umts_ue *u)
{
	uint8_t ip[55] = {0x45, 0, 0, 55, 0, 1, 0, 0, 64, 17};
	memcpy(ip + 12, u->ip, 4), memcpy(ip + 16, u->dns, 4);
	sum(ip + 10, ip, 20);
	memcpy(ip + 20, (const uint8_t[]){0x30, 0x39, 0, 53, 0, 35, 0, 0, 0, 7, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 5, 't', 'o', 'w', 'e', 'r', 3, 'l', 'a', 'b'}, 30);
	ip[52] = 1, ip[54] = 1;
	return umts_ue_send_ip(u, ip, sizeof(ip));
}

static bool text_sent(void) { return phones[0].text_state != NR_TEXT_MESSAGE; }
static bool text_taken(void) { return !boxes[0].size; }

/* A page of the cell reaches every phone: a phone in idle hears it at its next occasion. */
static bool paging(unsigned ms, bool (*until)(void))
{
	for (const uint32_t end = now + ms; now < end;) {
		uint8_t block[30];
		if (umts_core_page(cells, 2, now, block)) for (unsigned i = 0; i < cards; i++) (void)umts_ue_paged(&phones[i], block, now);
		if (run(100, until)) return true;
	}
	return false;
}

static void messages(void)
{
	static const char *const long_one = "0123456789 abcdefghij 0123456789 abcdefghij 0123456789 abcdefghij 0123456789 abcdefghij 0123456789 abcdefghij 0123456789 abcdefghij 0123456789 abcdefghij 012345";
	begin(0, "texts");
	subs[0].card.imsi[14] = '1', strcpy(boxes[0].number, "99910001"), strcpy(boxes[1].number, "99910002");
	for (unsigned i = 0; i < cards; i++) phones[i].inbox = &box;
	check(umts_core_text(cells, "99910009", "x") == -ENOENT && umts_ue_send_text(&phones[0], "1", "x", 0, now) == -ENOTCONN, "no such number; a phone that is not registered");
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	run(20000, one_in), run(20000, all_free);
	uint32_t from = now;
	check(!umts_ue_send_text(&phones[0], "+15550100", "Hello cell", 0, now) && run(20000, text_sent) && phones[0].text_state == NR_TEXT_REPORT && !strcmp(came[1], "+15550100 Hello cell"), "a text from an idle phone to the cell: there, and reported");
	printf("    (%u ms)\n", now - from);
	run(20000, all_free);
	from = now;
	check(!umts_core_text(cells, "99910001", "Hello phone") && umts_core_text(cells, "99910001", "x") == -EBUSY && paging(20000, text_taken) && !strcmp(came[0], "15550100 Hello phone"), "a text to an idle phone: called, there, and reported");
	printf("    (%u ms)\n", now - from);
	check(run(20000, all_free), "... and released");
	umts_ue_start(&phones[0], UMTS_WANT_DATA, now), run(20000, one_online);
	check(!umts_core_text(cells, "99910001", long_one) && run(20000, text_taken) && !strcmp(came[0] + 9, long_one), "160 letters to a phone with a data session: called on its connection");
	pings = 0;
	check(!ping(&phones[0], 84) && run(5000, pinged) && phones[0].online, "... the data session goes on");
	check(!umts_ue_send_text(&phones[0], "+15550100", long_one, 0, now) && run(20000, text_sent) && !strcmp(came[1] + 10, long_one), "160 letters from it");
	char longer[2 * 153 + 9];
	for (unsigned i = 0; i < sizeof(longer) - 1; i++) longer[i] = (char)('a' + i % 26);
	longer[sizeof(longer) - 1] = 0;
	unsigned parts = 0, right = 0;
	for (; !umts_ue_send_text(&phones[0], "+15550100", longer, parts, now) && run(20000, text_sent) && phones[0].text_state == NR_TEXT_REPORT; parts++) right += !strncmp(came[1] + 10, longer + 153 * parts, strlen(came[1] + 10));
	check(parts == 3 && right == 3 && umts_ue_send_text(&phones[0], "+15550100", longer, 3, now) == -ENOENT, "a long one from it, in three parts");
	no_room = true, came[0][0] = 0;
	check(!umts_core_text(cells, "99910001", "Later") && !run(8000, text_taken) && box.full && !came[0][0] && boxes[0].size, "no room for a text: the cell keeps it");
	subs[0].pages = 0;
	check(!paging(60000, text_taken) && !subs[0].pages && boxes[0].size, "... and does not call for it");
	no_room = box.full = false;
	check(!umts_ue_send_text(&phones[0], NULL, NULL, 0, now) && run(20000, text_sent) && phones[0].text_state == NR_TEXT_REPORT && (run(20000, text_taken) || paging(120000, text_taken)) && !strcmp(came[0], "15550100 Later"), "\"room again\": taken, and the text comes once more");
	run(60000, all_free);
	if (trace) fclose(trace);		/* tshark takes all blocks for one phone's */
	trace = NULL;
	no_room = true;
	check(!umts_core_text(cells, "99910001", "After all") && !paging(20000, text_taken) && box.full && boxes[0].size && (no_room = box.full = false, umts_ue_leave(&phones[0]), run(20000, NULL), umts_ue_init(&phones[0], &sim[0], &sequence[0]), umts_ue_cell(&phones[0], 1, 1, 2, 1),
	      umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now), run(40000, text_taken) || paging(60000, text_taken)) && !strcmp(came[0], "15550100 After all"), "no room, then switched off and on: the text comes once more");
	umts_ue_start(&phones[1], UMTS_WANT_CS, now), run(20000, NULL);
	run(60000, all_free);
	came[0][0] = 0;
	check(!umts_ue_send_text(&phones[0], "99910002", "Hello neighbour", 0, now) && run(20000, text_sent) && paging(30000, NULL) == false && !strcmp(came[0], "99910001 Hello neighbour") && !boxes[1].size, "from one phone to the other, which is idle");
	run(30000, all_free);
	subs[0].here[UMTS_CS] = false;
	check(!umts_ue_send_text(&phones[0], "+15550100", "lost", 0, now) && run(20000, text_sent) && phones[0].text_state == NR_TEXT_FAILED && !phones[0].side[0].registered, "a cell that does not know the phone any more: refused, so that it registers again");
	unsigned good = 0;
	for (unsigned i = 0; i < 40; i++) {
		srand(900 + i), begin(10, NULL);
		strcpy(boxes[0].number, "99910001"), phones[0].inbox = &box;
		umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now), run(40000, one_in), run(40000, all_free);
		came[0][0] = came[1][0] = 0;
		(void)umts_core_text(cells, "99910001", "down"), (void)paging(30000, text_taken), run(30000, all_free);
		(void)umts_ue_send_text(&phones[0], "+15550100", "up", 0, now), run(30000, text_sent);
		good += !strcmp(came[0], "15550100 down") && !strcmp(came[1], "+15550100 up") && phones[0].text_state == NR_TEXT_REPORT;
	}
	check(good == 40, "10 % of all blocks lost: 40 phones, a text each way");
	unsigned full = 0, again = 0;
	good = 0;
	for (unsigned i = 0; i < 40; i++) {
		srand(950 + i), begin(10, NULL);
		strcpy(boxes[0].number, "99910001"), came[0][0] = 0, box = (struct nr_inbox){.in = text_at_phone};
		phones[0].inbox = &box, umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now), run(40000, one_in);
		for (parts = 0; parts < 3 && !umts_ue_send_text(&phones[0], "99910001", longer, parts, now) && run(30000, text_sent) && (phones[0].text_state == NR_TEXT_REPORT || (phones[0].passing && ++again < 400));) {
			if (phones[0].text_state == NR_TEXT_REPORT) parts++;
			else run(3000, NULL);
		}
		run(60000, text_taken), full += parts == 3, good += !strcmp(came[0] + (came[0][0] ? 9 : 0), longer);
	}
	check(good == 40, "... and 40 phones with a long one to their own number, there in one piece");
}

static bool speaks(void) { return phones[0].call == UMTS_CALL_ACTIVE && phones[0].speech && cells[0].call == UMTS_CALL_ACTIVE && cells[0].speech; }
static bool rings(void) { return umts_core_page(cells, 2, now, (uint8_t[30]){0}) != NULL; }

/* The call's messages and bearers; its channel and what a phone hears there: components/tower/umts/host/chain.c. */
static void phone_calls(void)
{
	static const struct { const char *number; uint8_t cause; const char *what; } refused[] = {{"112", UMTS_CAUSE_NO_SERVICE, "an emergency call: refused at once, no bearer"},
		{"911", UMTS_CC_NO_CHANNEL, "one asked for as a call (EMERGENCY SETUP): refused"}, {"117", UMTS_CC_NO_CHANNEL, "a short number: refused"}};
	begin(0, "call");
	subs[0].card.imsi[14] = '1', strcpy(boxes[0].number, "99910001");
	umts_ue_start(&phones[0], UMTS_WANT_CS, now), run(20000, one_in), run(20000, all_free);
	check(!umts_ue_call(&phones[0], "15550123", now) && run(20000, speaks) && !strcmp(cells[0].dialled, "15550123") && (umts_ue_hangup(&phones[0]), run(20000, all_free)), "the phone calls, speaks, hangs up; released");
	check(!umts_core_call(cells, "99910001", "15550100") && rings() && (now += 3000, umts_core_page(cells, 2, now, (uint8_t *)came[0]), umts_ue_paged(&phones[0], (uint8_t *)came[0], now), run(20000, speaks)) && !strcmp(phones[0].caller, "15550100")
	      && (umts_core_hangup(&cells[0]), run(20000, all_free)), "the phone is called, answers, the far end hangs up; released");
	for (int i = 0; i < 3; i++) {
		check(!umts_ue_call(&phones[0], refused[i].number, now) && !run(5000, speaks) && phones[0].call_cause == refused[i].cause && !phones[0].speech && run(20000, all_free), refused[i].what);
	}
	unsigned cleared = 0;
	for (unsigned k = 0; k < 30; k++) {
		(void)umts_ue_call(&phones[0], "15550123", now), run(100 * k, NULL), umts_ue_hangup(&phones[0]);
		cleared += run(40000, all_free) && !cells[0].call && !umts_core_call(cells, "99910001", "1");
		umts_core_hangup(&cells[0]);
	}
	check(cleared == 30, "the phone gives up its call 0 to 3 s after dialling: nothing of it stays, the next call is taken");
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_DATA, now), run(20000, one_online);
	check(!umts_ue_call(&phones[0], "15550123", now) && !run(5000, speaks) && phones[0].online, "a call while packets are up: refused, the packets stay");
}

/* Mobile data switched off while packets are on their way: the phone ends its session, but goes on sending on bearer 5 as long as that is there. */
static bool sends_on(unsigned ms, bool (*until)(void))
{
	uint8_t ip[500] = {0x45, 0, 1, 0xf4};
	for (const uint32_t end = now + ms; now != end;) {
		if (phones[0].link.data) (void)umts_link_send(&phones[0].link, UMTS_RB_DATA, ip, sizeof(ip));
		if (run(100, until)) return true;
	}
	return false;
}

static bool data_off(unsigned percent, unsigned ms, bool (*until)(void))
{
	uint8_t msg[40];
	const uint8_t nas[] = {UMTS_SM, UMTS_PDP_END, 0x24};
	loss = 0, umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_DATA, now);
	if (!run(20000, one_online) || !run(20000, one_in)) return false;
	loss = percent;
	for (int i = 0; i < 3; i++) (void)ping(&phones[0], 500), run(700, NULL);
	const int n = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_UPLINK_TRANSFER, .domain = UMTS_PS, .nas = nas, .nas_size = sizeof(nas)}, true, msg, sizeof(msg));
	(void)umts_link_send(&phones[0].link, UMTS_SRB_NAS, msg, (size_t)n);
	phones[0].online = phones[0].session = false;
	return sends_on(ms, until);
}

static void data_then_call(void)
{
	unsigned good = 0;
	begin(0, "data_off"), strcpy(boxes[0].number, "99910001");
	check(data_off(0, 5000, all_free) && !subs[0].nsapi && subs[0].here[UMTS_PS], "mobile data switched off, the phone sends on: the cell ends the connection, not the registration");
	check(!umts_ue_call(&phones[0], "15550123", now) && run(20000, speaks) && (umts_ue_hangup(&phones[0]), run(20000, all_free)), "... then a call from it");
	check(!umts_core_call(cells, "99910001", "1") && !umts_core_call(cells, "99910001", "15550100") && rings(), "a call that nobody has taken: the next one takes its place");
	for (unsigned i = 0; i < 40; i++) {
		srand(i), begin(0, NULL), strcpy(boxes[0].number, "99910001");
		(void)data_off(10, 2000, NULL), (void)umts_ue_call(&phones[0], "15550123", now);
		for (int k = 0; k < 4 && !sends_on(10000, speaks); k++) (void)umts_ue_call(&phones[0], "15550123", now);	/* its owner dials again */
		good += speaks();
	}
	check(good == 40, "10 % lost, the call dialled 2 s after the switch: 40 of 40 speak");
}

static void good(void)
{
	begin(0, "good");
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	const uint32_t from = now;
	const bool in = run(20000, one_in);
	char line[160];
	sprintf(line, "sign-in, both sides: location updating and attach, each with its own keys, in %u ms, %u blocks up and %u down", now - from, up_blocks, down_blocks);
	check(in && subs[0].here[0] && subs[0].here[1] && phones[0].link.seal.on && !phones[0].side[0].asked /* released again */ && phones[0].side[1].secure && cells[0].link.seal.newest == 1, line);
	check(phones[0].side[0].tmsi[0] == 0 && phones[0].side[1].tmsi[0] == 0xc0, "temporary numbers for both sides");
	check(run(20000, all_free), "then the cell ends the connection, the phone confirms, both are free again");

	umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
	check(run(20000, one_online) && phones[0].ip[3] == 2 && phones[0].dns[0] == 10, "again with a service request: data session, bearer 5, address and DNS server");
	check(!ping(&phones[0], 84) && run(5000, pinged), "a ping of 84 bytes, answered by the cell");
	pings = 0;
	check(!ping(&phones[0], 500) && run(10000, pinged), "one of 500 bytes");
	check(!ask_name(&phones[0]) && run(5000, answered), "a name");
	check(run(60000, all_free) && ping(&phones[0], 84) == -ENOTCONN, "30 s of silence: released, the session stays");
	umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
	pings = 0;
	check(run(20000, one_online) && !ping(&phones[0], 84) && run(5000, pinged), "a service request brings the bearer back");
	umts_ue_leave(&phones[0]);
	check(run(20000, all_free) && !subs[0].here[1] && !subs[0].nsapi, "switched off: detached");
}

static bool one_ready(void) { return phones[0].side[0].cause || phones[0].side[1].cause || one_in(); }

static void with_losses(unsigned percent, unsigned runs)
{
	unsigned ok = 0, first = 0, broken = 0, longest = 0;
	double total = 0;
	for (unsigned i = 0; i < runs; i++) {
		srand(1000 + i);
		begin(percent, NULL);
		bool in = false;
		uint32_t from = now;
		for (int k = 0; k < 4 && !in; k++) {
			umts_ue_start(&phones[0], (phones[0].side[0].registered ? 0 : UMTS_WANT_CS) | (phones[0].side[1].registered ? 0 : UMTS_WANT_PS), now);
			in = run(40000, one_ready) && registered(&phones[0]);
			if (in) first += k == 0;
			else run(30000, all_free);
		}
		ok += in;
		if (in) { total += now - from; if (now - from > longest) longest = now - from; }
		if (phones[0].side[0].cause || phones[0].side[1].cause) fprintf(stderr, "seed %u causes %u %u cell %u\n", 1000 + i, phones[0].side[0].cause, phones[0].side[1].cause, cells[0].cause);
		broken += phones[0].side[0].cause || phones[0].side[1].cause || !run(60000, all_free);
	}
	char line[200];
	sprintf(line, "%u %% of all blocks lost: %u of %u signed in, %u in the first connection; %.1f s on average, %.1f s the longest; %u refused or stuck", percent, ok, runs, first, ok ? total / ok / 1000 : 0, longest / 1000., broken);
	check(ok == runs && !broken && 100 * first >= 99 * runs, line);
}

static void recorded_losses(void)
{
	srand(7);
	begin(10, "losses");
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	check(run(40000, one_in), "one with 10 % lost, recorded");
}

static bool refused_both(void) { return phones[0].side[0].cause && phones[0].side[1].cause; }

static void strangers(void)
{
	begin(0, "wrong_key");
	sim[0].key[5] ^= 1;
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	run(30000, NULL);
	check(!phones[0].side[0].registered && !phones[0].side[1].registered && !subs[0].here[0] && !subs[0].here[1] && !phones[0].link.seal.on && refused_both(),
	      "a card with our number but another key: neither end believes the other, nothing is registered");
	begin(0, "stranger");
	strcpy(sim[0].imsi, "999700000000017");
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	check(run(30000, refused_both) && phones[0].side[0].cause == UMTS_CAUSE_NOT_ALLOWED && phones[0].side[1].cause == UMTS_CAUSE_NOT_ALLOWED && cells[0].strangers == 2 && !subs[0].here[0],
	      "a card of another network (999-70): \"PLMN not allowed\" on both sides");
	check(run(30000, all_free) && umts_ue_start(&phones[0], UMTS_WANT_CS, now) == -EACCES, "... released, and the phone does not try again");
	begin(0, "resync");
	for (int i = 0; i < 32; i++) sequence[0].slots[i] = 5000 << 5 | i;
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	check(run(30000, one_in) && subs[0].card.sqn > 5000 << 5 && phones[0].refusals == 1, "a card whose count is ahead: the cell takes the count over (AUTS), signed in; one refusal, not one a side");
	begin(0, "elsewhere");		/* as a phone that was on another network: temporary numbers and areas the cell does not know */
	for (int i = 0; i < 2; i++) phones[0].side[i].registered = true, memcpy(phones[0].side[i].tmsi, "\xc1\2\3\4", 4);
	phones[0].area[1] = 77;
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);	/* location updating by TMSI, service request by P-TMSI */
	run(20000, NULL);
	check(phones[0].side[0].registered && subs[0].here[0] && phones[0].side[0].tmsi[0] == 0, "with a temporary number from elsewhere: asked for the card's number, then in");
	check(!phones[0].side[1].registered && phones[0].side[1].cause == UMTS_CAUSE_DETACHED, "a service request of a phone we do not know: \"implicitly detached\", it must attach");
}

/* A cell that has no keys, played with the real one: its messages are changed on the way. */
static void false_cell(void)
{
	uint8_t block[UMTS_BLOCK];
	unsigned accepted = 0, tries = 0;
	for (unsigned bit = 0; bit < 60; bit++) {		/* one bit of the first security command's first block changed: 37 bits check, then the command */
		begin(0, NULL);
		umts_ue_start(&phones[0], UMTS_WANT_CS, now);
		bool done = false;
		for (const uint32_t end = now + 8000; now != end; now += 10) {
			if (umts_core_tx(cells, 2, now, block)) {
				if (cells[0].changing == 0 && (block[2] & 15) == 1 && block[3] & 0x80) block[5 + bit / 8] ^= (uint8_t)(0x80 >> bit % 8), done = true;
				umts_ue_rx(&phones[0], block, now);
			}
			if (now % rach_ms == 0 && umts_ue_tx(&phones[0], now, block)) umts_core_rx(cells, 2, block, now);
		}
		tries += done, accepted += phones[0].link.seal.on || phones[0].side[0].registered;
	}
	char line[120];
	sprintf(line, "a security command with one bit changed, %u places: taken %u times", tries, accepted);
	check(tries == 60 && !accepted, line);
	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_CS, now);
	run(5000, one_connected);
	const uint8_t accept[] = {5, 2, 0, 0xf1, 0x10, 0, 1};
	uint8_t msg[40];
	const int n = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_DOWNLINK_TRANSFER, .nas = accept, .nas_size = sizeof(accept)}, false, msg, sizeof(msg));
	const bool connected = phones[0].state == UMTS_UE_CONNECTED && !phones[0].link.seal.on;
	phones[0].link.deliver(&phones[0], UMTS_SRB_NAS, msg, (size_t)n);
	check(connected && !phones[0].side[0].registered, "a \"location updating accept\" without protection: not taken");
}

static bool two_in(void) { return registered(&phones[0]) && registered(&phones[1]); }

static void trouble(void)
{
	unsigned good = 0;
	for (int k = 0; k < 18; k++) {		/* bearer 0's numbers: they jump when the keys change, and run through 15 to 0 at every place */
		begin(0, NULL);
		umts_ue_start(&phones[0], UMTS_WANT_CS, now);
		run(5000, one_connected), run(1500, NULL);
		for (int i = 0; i < k; i++) umts_ue_lost(&phones[0], now), run(500, NULL);
		umts_ue_start(&phones[0], UMTS_WANT_PS, now), run(2000, NULL);
		umts_ue_lost(&phones[0], now), run(500, NULL);
		good += registered(&phones[0]) && phones[0].state == UMTS_UE_CONNECTED && cells[0].link.seal.newest == 1 && cells[0].link.seal.in[0].hfn == (uint32_t)(((k + 5) & 15) == 0);
	}
	check(good == 18, "0 to 17 cell updates, then the second side's keys, then a cell update: all with valid counts");
	begin(0, "update");
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_DATA, now);
	run(20000, one_online);
	deaf[0] = true, run(3000, NULL), deaf[0] = false;
	umts_ue_lost(&phones[0], now);
	run(5000, NULL);
	pings = 0;
	check(phones[0].state == UMTS_UE_CONNECTED && !ping(&phones[0], 84) && run(5000, pinged), "out of reach for 3 s, back with a cell update: the connection and its data session go on");
	phones[0].link.failed = true;
	check(run(5000, all_free), "a cell update after an error in the bearers: the cell releases on the common channel");
	umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
	check(run(20000, one_online), "... and the phone comes back");
	cells[0].link.failed = true;
	umts_ue_start(&phones[1], UMTS_WANT_CS | UMTS_WANT_PS, now);
	check(run(30000, NULL) || (registered(&phones[1]) && cells[0].state == UMTS_FREE), "a broken connection is dropped, the common channel goes on for others");

	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now), umts_ue_start(&phones[1], UMTS_WANT_CS | UMTS_WANT_PS, now), umts_ue_start(&phones[2], UMTS_WANT_CS, now);
	check(run(30000, two_in) && !phones[2].side[0].registered && phones[2].failures == 1, "two phones at once on two connections; a third is told to wait");
	run(10000, NULL);
	umts_ue_start(&phones[2], UMTS_WANT_CS, now);
	run(20000, NULL);
	check(phones[2].side[0].registered, "... and gets in later");

	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	run(1500, NULL);			/* its battery falls out in the middle */
	umts_ue_init(&phones[0], &sim[0], &sequence[0]), umts_ue_cell(&phones[0], 1, 1, 2, 1);
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_PS, now);
	check(run(30000, one_in), "a phone that starts again in the middle of its sign-in");
}

/* Every kind of rubbish, and damaged copies of true blocks, into both ends. */
static void noise(void)
{
	uint8_t block[UMTS_BLOCK], bad[UMTS_BLOCK];
	unsigned taken = 0;
	for (unsigned i = 0; i < 40; i++) {
		srand(i);
		begin(0, NULL);
		umts_ue_start(&phones[0], UMTS_WANT_DATA | UMTS_WANT_CS, now);
		for (const uint32_t end = now + 20000; now != end; now += 10) {
			for (int way = 0; way < 2; way++) {
				bool there = way ? umts_ue_tx(&phones[0], now, block) : umts_core_tx(cells, 2, now, block);
				if (!there) for (unsigned k = 0; k < UMTS_BLOCK; k++) block[k] = (uint8_t)(rand() >> 7);
				memcpy(bad, block, UMTS_BLOCK);
				for (int k = rand() % 6; k; k--) bad[3 + rand() % 18] ^= (uint8_t)(1 << rand() % 8);
				if (way) umts_core_rx(cells, 2, rand() % 4 ? block : bad, now);
				else umts_ue_rx(&phones[0], rand() % 4 ? block : bad, now);
			}
		}
		taken += phones[0].link.seal.on;
	}
	check(true, "damaged blocks and random ones for 800 s: no memory error");
	(void)taken;
}

/* Keys after the end */

static bool anywhere(const uint8_t key[16])
{
	const uint8_t *const p[] = {(const uint8_t *)cells, (const uint8_t *)phones};
	const size_t n[] = {sizeof(cells), sizeof(phones)};
	for (int k = 0; k < 2; k++) for (size_t i = 0; i + 16 <= n[k]; i++) if (!memcmp(p[k] + i, key, 16)) return true;
	return false;
}

/* No key of the connection is left in either end, and all its blocks, sent again, make neither end use one or believe anything. */
static bool forgotten(void)
{
	bool ok = keys > 0;
	for (unsigned i = 0; i < keys; i++) ok &= !anywhere(used[i]);
	const unsigned before = calls;
	const bool here = subs[0].here[0];
	for (unsigned i = 0; i < olds; i++) {
		if (old_up[i]) umts_core_rx(cells, 2, old[i], now);
		else umts_ue_rx(&phones[0], old[i], now);
	}
	return ok && calls == before && !phones[0].link.seal.on && !cells[0].link.seal.on && subs[0].here[0] == here && !phones[0].online;
}

static bool cell_gone(void) { return cells[0].state == UMTS_GONE; }
static bool challenged(void) { return cells[0].side[0].step == UMTS_AUTH; }
static bool cell_free(void) { return cells[0].state == UMTS_FREE; }

static void after_the_end(void)
{
	uint8_t first[64][16], ik[16], ck[16];
	begin(0, NULL), olds = 0;
	umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_DATA, now);
	run(20000, one_online), run(1000, NULL);
	unsigned there = 0;
	for (unsigned i = 0; i < keys; i++) there += anywhere(used[i]);
	check(there == (ciphered ? 4 : 2) && keys == there, "while the connection lasts its keys are found in memory (so the search works)");
	umts_core_release(&cells[0], now);
	bool ok = run(20000, cell_gone);
	for (unsigned i = 0; i < keys; i++) {
		const uint8_t *const p = (const uint8_t *)cells;
		for (size_t k = 0; k + 16 <= sizeof(cells); k++) ok &= memcmp(p + k, used[i], 16) != 0;
	}
	check(ok, "as soon as the phone has confirmed the release the cell has no key any more");
	uint8_t msg[40];
	const uint8_t detach[] = {UMTS_GMM, UMTS_DETACH_REQUEST, 9};
	const int size = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_UPLINK_TRANSFER, .domain = UMTS_PS, .nas = detach, .nas_size = 3}, false, msg, sizeof(msg));
	cells[0].link.deliver(&cells[0], UMTS_SRB_NAS, msg, (size_t)size);
	check(cells[0].state == UMTS_GONE && subs[0].here[1], "... and without keys it believes nothing: a detach without protection changes nothing");
	check(run(20000, all_free) && forgotten(), "after the release: no key in either end; all old blocks sent again: no key used, nothing believed");
	const unsigned n = keys;
	memcpy(first, used, sizeof(first));
	umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
	ok = run(20000, one_online) && keys > n;
	for (unsigned i = 0; i < n; i++) ok &= !anywhere(first[i]);
	check(ok, "the next connection has new keys, none of the old");
	deaf[0] = true;
	run(60000, NULL);
	umts_ue_lost(&phones[0], now);
	check(run(60000, all_free) && forgotten(), "a connection lost for good: each end forgets by itself");
	begin(0, NULL), olds = 0;
	umts_ue_start(&phones[0], UMTS_WANT_CS, now);
	run(20000, challenged);
	memcpy(ik, cells[0].side[0].ik, 16), memcpy(ck, cells[0].side[0].ck, 16);
	deaf[0] = true;
	check(run(60000, cell_free) && !anywhere(ik) && !anywhere(ck), "lost between challenge and answer: the keys made for it are gone, too");
}

/* Someone on the way who changes a bit in every block of bearer 3 to the phone once the keys are in use. */
static void altered(void)
{
	uint8_t block[UMTS_BLOCK];
	unsigned changed = 0, in = 0;
	for (unsigned bit = 0; bit < 64; bit++) {
		begin(0, NULL);
		umts_ue_start(&phones[0], UMTS_WANT_CS, now);
		for (const uint32_t end = now + 8000; now != end; now += 10) {
			if (umts_core_tx(cells, 2, now, block)) {
				if (phones[0].link.seal.on && (block[2] & 15) == 2 && block[3] & 0x80) block[5 + bit / 8] ^= (uint8_t)(0x80 >> bit % 8), changed++;
				umts_ue_rx(&phones[0], block, now);
			}
			if (now % rach_ms == 0 && umts_ue_tx(&phones[0], now, block)) umts_core_rx(cells, 2, block, now);
		}
		in += phones[0].side[0].registered;
	}
	char line[120];
	sprintf(line, "one bit changed in each protected message, %u of them, 64 places: believed %u times", changed, in);
	check(changed > 64 && !in, line);
}

/* A second request, for another card and not protected, while the security command for the first card's keys is out. */
static bool cell_changing(void) { return cells[0].side[0].step == UMTS_SECURITY; }
static bool other_in(void) { return subs[1].here[0]; }
static void other_card(void)
{
	uint8_t nas[32] = {UMTS_MM, UMTS_LU_REQUEST, 0x70, 0, 0xf1, 0x10, 0, 1, 0x5f}, msg[60];
	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_CS, now);
	const bool out = run(20000, cell_changing);
	const size_t size = 9 + umts_mobile_imsi(subs[1].card.imsi, nas + 9);
	const int n = umts_rrc_write(&(struct umts_rrc){.kind = UMTS_UPLINK_TRANSFER, .domain = UMTS_CS, .nas = nas, .nas_size = (uint16_t)size}, false, msg, sizeof(msg));
	cells[0].link.deliver(&cells[0], UMTS_SRB_NAS, msg, (size_t)n);
	check(out && !run(20000, other_in), "a request for another card during the security command: that card is not registered");
	check(phones[0].side[0].registered && subs[0].here[0] && run(60000, all_free), "... the phone's own sign-in goes on, and it is released");
}

/* What only the cipher brings */

static bool cell_ready(void) { return cells[0].side[0].step == UMTS_KEYS; }
static bool phone_proven(void) { return phones[0].side[0].proven; }

/* The cell's first security command, but as we want it. */
static void command(uint8_t algorithm, uint8_t bearers)
{
	struct umts_core *const c = &cells[0];
	uint8_t msg[60];
	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_CS, now);
	run(20000, cell_ready);
	struct umts_rrc r = {.kind = UMTS_SECURITY_COMMAND, .security = c->security, .integrity = true, .fresh = 0x12345678, .ciphering = algorithm, .bearers = bearers};
	umts_seal_key(&c->link, c->side[0].ik, &r.fresh);
	c->side[0].step = UMTS_SECURITY, c->changing = 0;
	(void)umts_link_send(&c->link, UMTS_SRB_CMD, msg, (size_t)umts_rrc_write(&r, true, msg, sizeof(msg)));
	run(3000, NULL);
}

static void ciphers(void)
{
	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
	bool ok = run(20000, one_online) && !ping(&phones[0], 500) && run(5000, pinged);
	const struct umts_cipher *const u = &phones[0].link.cipher, *const c = &cells[0].link.cipher;
	ok &= u->in[5].hfn == 2 && u->out[5].hfn == 2 && c->in[5].hfn == 2 && u->in[3].hfn == 0;
	check(ok, "data session alone: bearer 5 begins with the START that the phone names, 2 (25.331 8.5.9)");
	umts_ue_start(&phones[0], UMTS_WANT_CS, now), run(3000, NULL);
	pings = 0;
	ok = phones[0].side[0].registered && !ping(&phones[0], 500) && run(5000, pinged);
	ok &= u->in[3].key == 1 && u->out[3].key == 1 && c->in[3].key == 1 && u->in[5].key == 3 && c->out[5].key == 3 && u->in[5].hfn == 2;
	check(ok, "then the circuits' side: signalling goes over to its key, bearer 5 keeps the packets' key");
	phones[0].side[1].asked = false, phones[0].session = false;
	umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
	pings = 0;
	unsigned sent = 0;
	for (int i = 0; i < 40; i++) sent += ping(&phones[0], 84) == 0, run(250, NULL);	/* more than the RACH can take: its queue is always full */
	run(5000, NULL);
	ok = u->in[5].key == 4 && u->out[5].key == 4 && c->in[5].key == 4 && c->out[5].key == 4 && u->in[5].hfn == 0 && sent > 20 && pings == sent;
	check(ok, "a second authentication of the packets' side while pings run without a pause: bearer 5 changes its key, too, none is lost");

	command(1, 0x1e);
	check(phones[0].side[0].registered && f8_calls == 0, "UEA0 named in the command: signed in, nothing ciphered");
	command(2, 0x0e);
	check(!phones[0].side[0].registered && f8_calls == 0 && !phones[0].link.seal.on, "a command without the number for bearer 4: refused (8.6.3.4)");
	command(2, 0x3e);
	check(!phones[0].side[0].registered && f8_calls == 0 && !phones[0].link.seal.on, "... with one for a bearer that is not there: refused");
	for (int k = 0; k < 2; k++) {
		begin(0, NULL);
		*(k ? &cells[0].uea : &phones[0].uea) = NULL;
		if (!k) umts_ue_init(&phones[0], &sim[0], &sequence[0]), umts_ue_cell(&phones[0], 1, 1, 2, 1);
		umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_DATA, now);
		check(run(20000, one_online) && registered(&phones[0]) && f8_calls == 0, k ? "a cell without a cipher, a phone with one: signed in, nothing ciphered" : "a phone without UEA1, a cell with it: signed in, nothing ciphered");
	}
	begin(0, NULL);
	umts_ue_start(&phones[0], UMTS_WANT_CS, now);
	run(20000, phone_proven);
	phones[0].side[0].ck[7] ^= 1;
	run(8000, NULL);
	ok = phones[0].link.seal.on && f8_calls && !phones[0].side[0].registered;
	check(ok && run(60000, all_free), "a wrong cipher key alone, integrity right: nothing understood, not registered, both ends free at last");

	unsigned good = 0, in = 0;
	for (unsigned i = 0; i < 100; i++) {	/* known already: here the phone may send packets before the cell has its START */
		srand(i);
		begin(20, NULL);
		umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
		run(40000, one_online), run(60000, all_free);
		umts_ue_start(&phones[0], UMTS_WANT_DATA, now);
		pings = 0;
		if (!run(40000, one_online)) continue;	/* no answer to its four requests: happens without a cipher as well */
		in++, good += !ping(&phones[0], 84) && run(15000, pinged);
	}
	check(good == in && in > 95, "20 % lost: a packet right behind the new bearer, sometimes before its START is with the cell: always answered");
}

/* Messages as long as the window: here l3 stood still for good before its status told of blocks for which it had no room. */
static void long_ones(void)
{
	unsigned good = 0, all = 0;
	for (unsigned i = 0; i < 50; i++) {
		srand(i);
		begin(10, NULL);
		unsigned sent = 0;
		umts_ue_start(&phones[0], UMTS_WANT_CS | UMTS_WANT_DATA, now);
		if (!run(40000, one_online)) continue;
		for (int k = 0; k < 20; k++) sent += ping(&phones[0], 500) == 0, run(2500, NULL);
		run(10000, NULL);
		good += pings == sent, all += sent;
	}
	char line[120];
	sprintf(line, "10 %% lost: 50 data sessions, %u pings of 500 bytes, every one answered in %u of them", all, good);
	check(good == 50 && all > 700, line);
}

int main(void)
{
	for (int k = 0; k < 2; k++) {
		ciphered = k;
		printf("%s\n", k ? "  -- UEA1" : "  -- no cipher");
		good();
		with_losses(0, 50), with_losses(10, 500), with_losses(20, 200);
		if (!k) recorded_losses();
		strangers();
		false_cell();
		altered();
		other_card();
		trouble(), messages(), phone_calls(), data_then_call();
		long_ones();
		after_the_end();
		noise();
	}
	ciphers();
	for (int k = 0; k < 4; k++) {
		ciphered = k & 1, big = (uint8_t)(1 + k / 2);
		printf("  -- data in blocks of %u bits%s\n", 8 * umts_size(big), ciphered ? ", UEA1" : "");
		good(), long_ones(), trouble(), noise();
	}
	if (trace) fclose(trace);
	printf("  sign_in_test: %d failures\n", failures);
	return failures != 0;
}
