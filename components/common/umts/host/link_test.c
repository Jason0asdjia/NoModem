/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Layer 2 against itself over a channel that loses blocks, and against blocks made by hand from the text of 25.322 (kinds a phone may send and we
 * never do; no recorded phone among them). */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "umts_link.h"
#include "umts_sec.h"

static int failures;
static void check(bool ok, const char *what) { printf("  %-110s %s\n", what, ok ? "ok" : "FAIL"), failures += !ok; }

static struct umts_link cell, phone;
static struct umts_pdu store[2][UMTS_PDUS], in[2][UMTS_RX_PDUS];
static uint8_t work[2][UMTS_SDU];
static unsigned pending;			/* cipher changes that came before the last one was reached */
static struct end { struct umts_link *l; unsigned got[UMTS_RBS], sent[UMTS_RBS], wrong; size_t size; uint8_t msg[UMTS_SDU]; } ends[2] = {{.l = &cell}, {.l = &phone}};

/* Message k of a bearer: a length and bytes that follow from k. */
static size_t make(unsigned rb, unsigned k, uint8_t *msg)
{
	uint32_t x = 2654435761U * (k * 8 + rb + 1);
	const size_t n = 6 + (x >> 8) % (rb == 5 ? 300 : 90);
	for (size_t i = 0; i < n; i++) x = x * 1103515245U + 12345, msg[i] = (uint8_t)(x >> 16);
	msg[0] &= 0x7f, msg[5] = (uint8_t)k;
	return n;
}

static void deliver(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct end *e = context;
	uint8_t want[400];
	memcpy(e->msg, sdu, e->size = size);
	const bool sealed = e->l->seal.on && rb && rb < UMTS_SRBS;
	if (sealed && umts_seal_check(e->l, rb, sdu, 8 * size)) e->wrong++;
	unsigned k = e->got[rb];
	if (rb < 2) while ((uint8_t)k != sdu[5]) k++;		/* some never came */
	const size_t n = make(rb, k, want), from = sealed ? 5 : 0;
	e->wrong += n != size || memcmp(want + from, sdu + from, n - from);
	e->got[rb] = k + 1;
}

static void reset(void)
{
	memset(ends[0].got, 0, sizeof(ends[0].got)), memset(ends[1].got, 0, sizeof(ends[1].got));
	memset(ends[0].sent, 0, sizeof(ends[0].sent)), memset(ends[1].sent, 0, sizeof(ends[1].sent));
	ends[0].wrong = ends[1].wrong = 0;
	for (int i = 0; i < 2; i++) {
		struct umts_link *l = ends[i].l;
		l->uia = umts_f9, l->uea = umts_f8, l->deliver = deliver, l->context = &ends[i], l->tx = store[i], l->rx = in[i], l->work = work[i], l->id = 1;
		umts_link_reset(l, i == 0);
		l->crnti = 0x1234, l->urnti = 0x00156789, l->data = true;
	}
}

/* New cipher keys in the middle of everything: blocks of the old ones are still on their way, lost or waiting. Some changes are put some blocks ahead, so
 * the next one may come before they are reached. But not a third while blocks from before the last but one are out: a phone need not keep more (8.6.3.4). */
static bool new_ciphers(unsigned k)
{
	static uint16_t at[2][2][UMTS_RBS];
	uint8_t ck[16];
	for (int i = 0; k > 1 && i < 2; i++) for (unsigned rb = 1; rb < UMTS_RBS; rb++) {
		const unsigned wait = (at[k & 1][i][rb] - ends[i].l->rb[rb].acked) & (rb == 1 ? 127 : 4095);
		if (wait && wait <= UMTS_PDUS + 8) return false;
	}
	for (unsigned i = 0; i < 16; i++) ck[i] = (uint8_t)rand();
	umts_cipher_key(&cell, k & 1, ck), umts_cipher_key(&phone, k & 1, ck);
	for (int i = 0; i < 2; i++) {
		struct umts_rrc r = {.kind = i ? UMTS_SECURITY_COMPLETE : UMTS_SECURITY_COMMAND, .domain = k & 1, .ciphering = 2, .integrity = true};
		umts_cipher_turn_out(i ? &phone : &cell, &r);
		for (unsigned rb = 1; rb < UMTS_RBS; rb++) if (r.bearers >> rb & 1) {
			struct umts_count *const o = &ends[i].l->cipher.out[rb];
			uint16_t *const new = &o->at[o->turns - 1];
			const unsigned mask = rb == 1 ? 127 : 4095;
			if (rand() >> 8 & 1) *new = (uint16_t)((*new + (rand() >> 8) % 8) & mask);
			if (o->turns == 2 && ((o->at[1] - o->sn) & mask) < ((o->at[0] - o->sn) & mask)) *new = o->at[0];
			at[k & 1][i][rb] = r.cipher_at[rb] = *new;
			pending += o->turns == 2 && o->at[0] != o->at[1];
		}
		umts_cipher_turn_in(i ? &cell : &phone, k & 1, &r);
	}
	return true;
}

static unsigned changes;
static void traffic(unsigned loss, unsigned ms, uint32_t now, bool ciphered)
{
	const uint32_t until = now + ms;
	unsigned step = 0;
	bool busy = true;
	uint8_t block[UMTS_BLOCK], msg[400];
	struct umts_mac m;
	for (; busy && now - until != 300000; now += 10) {		/* then all that waits, up to 300 s */
		const bool sending = (int32_t)(until - now) > 0;
		busy = sending;
		if (ciphered && sending && step++ % 1000 == 700) for (int i = 0; i < 2; i++) changes += new_ciphers(changes);
		for (unsigned rb = 2; rb < UMTS_RBS; rb++) busy |= umts_link_busy(&cell, rb) || umts_link_busy(&phone, rb);
		for (int i = 0; i < 2 && sending; i++) for (unsigned rb = i ? 1 : 0; rb < UMTS_RBS; rb++) {
			if (rand() % 40) continue;
			const size_t n = make(rb, ends[i].sent[rb], msg);
			if (umts_link_send(ends[i].l, rb, msg, n) == 0) ends[i].sent[rb]++;
		}
		if (umts_link_tx(&cell, now, block) && (unsigned)rand() % 100 >= loss && umts_mac_read(true, block, &m)) umts_link_rx(&phone, &m, now);
		if (now / 10 % 2 && umts_link_tx(&phone, now, block) && (unsigned)rand() % 100 >= loss && umts_mac_read(false, block, &m)) umts_link_rx(&cell, &m, now);
	}
}

static void random_traffic(void)
{
	static const uint8_t ik[2][16] = {{1, 2, 3}, {4}};
	const uint32_t fresh = 0x12345678;
	uint8_t at[UMTS_SRBS] = {0};
	char line[200];
	for (unsigned loss = 0; loss <= 30; loss += 10) for (int run = 0; run < 2; run++) {	/* sealed only to 10 %: with more lost bearer 1 loses 16 messages in a row now and then, more than its 4 bit number bridges */
		reset();
		const bool seal = run && loss < 20;
		changes = pending = 0;
		if (seal) umts_seal_key(&cell, ik[0], &fresh), umts_seal_key(&phone, ik[0], &fresh);
		traffic(loss, 600000, run ? 0xfffc0000U : 5000, run);		/* the clock's wrap in the middle, too */
		if (seal) {	/* new keys each way, the numbers go on */
			umts_seal_key(&cell, ik[1], NULL), umts_seal_key(&phone, ik[1], NULL);
			umts_seal_turn_out(&cell, at), umts_seal_turn_in(&phone, at), umts_seal_turn_out(&phone, at), umts_seal_turn_in(&cell, at);
			traffic(loss, 60000, 7, false);
		}
		unsigned all = 0, um = 0, um_sent = 0;
		bool same = !ends[0].wrong && !ends[1].wrong && !cell.failed && !phone.failed;
		for (unsigned rb = 2; rb < UMTS_RBS; rb++) for (int i = 0; i < 2; i++) all += ends[i].sent[rb], same &= ends[i].sent[rb] == ends[!i].got[rb];
		um = ends[1].got[0] + ends[1].got[1] + ends[0].got[1], um_sent = ends[0].sent[0] + ends[0].sent[1] + ends[1].sent[1];
		snprintf(line, sizeof(line), "%u %% lost%s%s: %u messages on bearers 2 to 5, all once, in order; without repeats up to number %u of %u; cipher changed %u times, %u overlaps", loss, seal ? ", sealed, key changed" : "", run ? ", ciphered" : "", all, um, um_sent, changes, pending);
		check(same && all > 500 && (loss || um == um_sent), line);
	}
}

/* By hand */

static void feed(const char *hex, unsigned rb, bool to_phone)
{
	uint8_t body[18] = {0}, block[UMTS_BLOCK] = {0};
	struct umts_mac m;
	for (unsigned i = 0, v; i < 18 && sscanf(hex + 2 * i, "%2x", &v) == 1; i++) body[i] = (uint8_t)v;
	block[0] = to_phone ? 0xd1 : 0x51, block[1] = 0x23, block[2] = (uint8_t)(0x40 | (rb - 1));
	memcpy(block + 3, body, 18);
	if (umts_mac_read(to_phone, block, &m)) umts_link_rx(to_phone ? &phone : &cell, &m, 0);
}

static void missing_after(const char *hex, const char *what, const char *want)
{
	uint8_t msg[16 * 30], block[UMTS_BLOCK];
	char got[200] = "";
	reset();
	memset(msg, 0, sizeof(msg));
	umts_link_send(&cell, 2, msg, sizeof(msg));		/* 31 blocks, 0 to 30 */
	while (umts_link_tx(&cell, 0, block)) {}
	feed(hex, 2, false);
	for (unsigned sn = 0; sn < 31; sn++) for (unsigned i = 0; i < UMTS_PDUS; i++) if (cell.tx[i].of && cell.tx[i].again && cell.tx[i].sn == sn) sprintf(got + strlen(got), " %u", sn);
	check(!strcmp(got, want), what);
}

static void by_hand(void)
{
	/* D/C 0, status 000, then: LIST (3), 2 entries: 3 (+0), 7 (+2: 8, 9); ACK (2) below 12 */
	missing_after("032003000722" "00c0", "status with a list: 3, 7 to 9", " 3 7 8 9");
	/* BITMAP (4), length 1 = 16 blocks, from 4: 1011 1111 1111 0111; ACK below 20 */
	missing_after("04" "1004" "bff7" "2014", "status with a bitmap: 5, 16", " 5 16");
	/* RLIST (5), 4 words, first 2; distance 3 (0111); then a run (0001) of 2 (0101); distance 9 = 1 + 8 x 1 (0010 0011); ACK below 20 */
	missing_after("05" "5002" "715" "23" "2014" "0", "status with a relative list: 2, 5, 6, 7, 16", " 2 5 6 7 16");
	/* window (1) 32, then ACK 31: everything */
	missing_after("01" "020201f0", "status with a window: nothing", "");

	reset();		/* one block with the end of one message, a whole one, and a beginning; both lengths count from the first data byte */
	uint8_t want[400];
	ends[0].wrong = 0;
	feed("8001" "0b" "14" "6162636465" "666768696a" "6b6c6d", 3, false);
	check(ends[0].size == 5 && !memcmp(ends[0].msg, "fghij", 5), "two messages end in one block");
	feed("800d" "01" "fe" "00", 3, false);
	check(ends[0].size == 4 && !memcmp(ends[0].msg, "klm", 4), "a message that ends exactly with its block, told in the next one");
	/* a status behind the data: length 2, then 1111110; R2 0, 000, ACK below 0 */
	umts_link_send(&cell, 3, want, (memset(want, 0, sizeof(want)), 20));
	uint8_t block[UMTS_BLOCK];
	while (umts_link_tx(&cell, 1000, block)) {}
	feed("8015" "05" "fc" "7a7a" "02" "0020", 3, false);
	check(ends[0].size == 2 && !umts_link_busy(&cell, 3), "a status that rides on a data block");
	/* reset: type 001, RSN 0, HFNI 1; and again */
	umts_link_send(&cell, 3, want, 20);
	cell.cipher.out[3].hfn = 7;		/* its number 8, ours 7: both go on by one, ours is told as it was */
	feed("1000008000", 3, false);
	const bool answered = umts_link_tx(&cell, 2000, block) && block[3] == 0x20 && block[4] == 0 && block[5] == 0 && block[6] == 0x70 && cell.cipher.out[3].hfn == 8 && cell.cipher.in[3].hfn == 9 && !umts_link_busy(&cell, 3) && cell.rb[3].next == 0;
	feed("8005" "05" "fe" "7a7a", 3, false);
	check(answered && ends[0].size == 2 && cell.rb[3].next == 1, "a reset: answered with our count, both directions begin at 0, the counts' upper parts one on");
	umts_link_rx(&cell, &(struct umts_mac){.rb = 3, .size = 18, .pdu = {0x10}}, 0);
	check(cell.rb[3].next == 1 && cell.rb[3].reset_ack, "the same reset again: only the answer is repeated");
	/* The phone gives up on a message (MRW: 1 number, 2; 0 length fields): what is here of it goes, the window moves, and it is told so. */
	reset();
	const unsigned had = ends[0].got[3];
	feed("8000" "31313131313131313131313131313131", 3, false);
	feed("06100200", 3, false);
	const bool moved = umts_link_tx(&cell, 5000, block) && !memcmp(block + 3, (const uint8_t[]){0x07, 0x00, 0x02, 0x20, 0x02}, 5) && cell.rb[3].next == 2;
	feed("8011" "05" "fe" "7a7a", 3, false), feed("06100200", 3, false);
	check(moved && ends[0].got[3] == had + 1 && ends[0].size == 2 && umts_link_tx(&cell, 6000, block) && !memcmp(block + 3, (const uint8_t[]){0x07, 0x00, 0x03, 0x20, 0x03}, 5), "a message given up: the window moves, said again for an old one");
	feed("8005" "05" "fe" "7a7a", 3, false);		/* (number 0: old, with a poll) */
	check(umts_link_tx(&cell, 6500, block) && block[3] == 0x02 && block[4] == 0x00 && block[5] == 0x30, "... and the next status does not say it again");
	/* A status in two blocks: the first has a list and no acknowledgement. */
	reset();
	for (int i = 0; i < 3; i++) umts_link_send(&cell, 3, want, 20);
	while (umts_link_tx(&cell, 7000, block)) {}
	feed("0310010000", 3, false), feed("02001000", 3, false);	/* (25.322 9.2.2.11.2: its number is at most the first hole) */
	check(umts_link_tx(&cell, 7010, block) && (block[3] & 0x7f) == 0 && block[4] >> 3 == 1 && cell.rb[3].acked == 1, "a status in two blocks: what the first one lacks goes out again");
	/* A status without news, again and again: the last block is still repeated after its time. */
	reset();
	umts_link_send(&cell, 3, want, 10);
	bool again = umts_link_tx(&cell, 8000, block) && !umts_link_tx(&cell, 8100, block);
	for (uint32_t t = 8100; t < 8100 + UMTS_POLL_MS; t += 100) umts_link_rx(&cell, &(struct umts_mac){.rb = 3, .size = 18, .pdu = {0x02}}, t);
	check(again && umts_link_tx(&cell, 8000 + UMTS_POLL_MS, block) && block[3] & 0x80, "a status that confirms nothing new does not put off a repeat");
	/* Packets of a phone that comes back wait for its START: in the clear they would be lost to it. */
	reset();
	umts_cipher_key(&cell, UMTS_PS, (const uint8_t[16]){1});
	const bool waits = !umts_link_room(&cell, 300);
	umts_cipher_data(&cell, 5);
	check(waits && umts_link_room(&cell, 300), "no packet before the packets' cipher has begun");
	reset();		/* unacknowledged, down: begins in the middle: skipped to the first length field that says so */
	phone.rb[1].next = 5;
	const unsigned before = ends[1].got[1];
	feed("0c" "717171", 1, true);
	feed("0f" "07" "fe" "787878", 1, true);
	check(ends[1].got[1] == before, "without its beginning a message is not given on");
}

/* What goes into the integrity function, against the text (25.331 8.5.10.3, 10.3.3.16): the message with 27 zero bits and the bearer in 5 bits in place of
 * the MAC, number 0, padding included; COUNT-I = 28 bits, then the number; the first message after the start has number 1. */
static struct { uint32_t count, fresh; bool down; size_t bits; uint8_t msg[24]; } probe;
static uint32_t probe_uia(const uint8_t ik[16], uint32_t count, uint32_t fresh, bool down, const uint8_t *msg, size_t bits)
{
	(void)ik;
	probe.count = count, probe.fresh = fresh, probe.down = down, probe.bits = bits;
	memcpy(probe.msg, msg, (bits + 7) / 8);
	return 0xa1b2c3d4;
}

static void inputs(void)
{
	static const uint8_t ik[16] = {0};
	const uint32_t fresh = 0xfee1600d;
	bool ok = true;
	reset();
	for (int k = 0; k < 2; k++) for (unsigned rb = k ? 0 : 1; rb < UMTS_SRBS; rb++) {
		struct umts_link *l = k ? &phone : &cell;
		const size_t bits = rb ? 8 * 11 : UMTS_CCCH_BITS;
		if (rb < 2) l->uia = probe_uia, umts_seal_key(l, ik, &fresh);
		for (unsigned i = 1; i <= 17; i++) {
			uint8_t msg[21] = {0x80, 0, 0, 0, 7, 0x5a, 1, 2, 3, 4, 0xf0};
			umts_seal(l, rb, msg, bits);
			/* bit 0: 1; bits 1 to 32: the bearer; 33 to 36: 0; then the message */
			const uint8_t want[11] = {0x80, 0, 0, (uint8_t)(rb >> 1), (uint8_t)(rb << 7 | 7), 0x5a, 1, 2, 3, 4, 0xf0};
			ok &= !memcmp(probe.msg, want, 11) && probe.count == i && probe.fresh == fresh && probe.down == !k && probe.bits == bits;
			/* sent: 1, the MAC, the number */
			ok &= msg[0] == (0x80 | 0xa1 >> 1) && msg[1] == (uint8_t)(0xa1 << 7 | 0xb2 >> 1) && msg[4] == (uint8_t)(0xd4 << 7 | (i & 15) << 3 | 7) && msg[5] == 0x5a;
		}
	}
	check(ok, "what the integrity function gets: message, COUNT-I over the carry, FRESH, direction; and where its result goes");
}

/* What goes into the cipher: 25.331 8.5.8, 8.6.3.4, 25.322: COUNT-C is the upper part and the block's number, 25 and 7 bits or 20 and 12; the bearer less
 * one; the header (1 or 2 bytes) stays readable. The upper part goes on by one when the number runs over, but not for a change at number 0 itself. */
static struct { uint32_t count; unsigned bearer; bool down; size_t bits; } seen;
static unsigned calls;
static void probe_uea(const uint8_t ck[16], uint32_t count, unsigned bearer, bool down, uint8_t *data, size_t bits)
{
	(void)ck, (void)data;
	seen.count = count, seen.bearer = bearer, seen.down = down, seen.bits = bits, calls++;
}

static void cipher_inputs(void)
{
	static const uint8_t ck[16] = {0};
	bool ok = true;
	for (int k = 0; k < 2; k++) for (unsigned begin = 0; begin < 256; begin += 127) for (unsigned rb = 1; rb < UMTS_RBS; rb++) {
		struct umts_link *l = k ? &phone : &cell;
		uint8_t msg[10] = {0}, block[UMTS_BLOCK];
		const unsigned width = rb == 1 ? 7 : 12, first = begin == 254 ? (1U << width) - 1 : begin;
		reset();
		l->uea = probe_uea;
		l->rb[rb].built = l->rb[rb].sent = l->rb[rb].acked = (uint16_t)first;
		l->cipher.out[rb].sn = (uint16_t)((first - 1) & ((1U << width) - 1));
		struct umts_rrc r = {.kind = UMTS_SECURITY_COMMAND, .domain = UMTS_PS, .ciphering = 2};
		umts_cipher_key(l, UMTS_PS, ck), umts_cipher_turn_out(l, &r);
		const unsigned wait = (r.cipher_at[rb] - first) & ((1U << width) - 1);
		ok &= rb == UMTS_SRB_CMD ? wait == 2 : wait == 0;		/* the command itself: 176 bits, 2 blocks */
		const uint32_t start = (first + wait) >> width;			/* the change is in the next round of numbers: that is round 0 */
		if (rb == UMTS_RB_DATA && begin == 127) umts_cipher_data(l, 0x12345), l->cipher.out[rb].sn = (uint16_t)first;
		for (unsigned i = 0; i < 300; i++) {
			calls = 0;
			ok &= umts_link_send(l, rb, msg, sizeof(msg)) == 0;
			const uint32_t n = first + i - (start << width) + (rb == UMTS_RB_DATA && begin == 127 ? 0x12345U << 12 : 0);
			ok &= calls == (i >= wait) && (!calls || (seen.count == n && seen.bearer == rb - 1 && seen.down == !k && seen.bits == (rb == 1 ? 136 : 128)));
			while (umts_link_tx(l, 0, block)) {}
			for (unsigned q = 0; q < UMTS_PDUS; q++) l->tx[q].of = 0;
			l->rb[rb].acked = l->rb[rb].sent;
		}
	}
	check(ok, "what the cipher gets: COUNT-C over the carry, START, bearer, direction, bits; a change at 0, 127 and the last number");
}

/* A phone may go on with bearer 2 behind its answer to the security command (8.6.3.4), under the new key. If a block of the answer is lost, that comes first. */
static unsigned answers, after;
static void changes_in(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct umts_rrc r;
	(void)context;
	if (rb == UMTS_SRB_CMD && !umts_rrc_read(UMTS_UL_DCCH, sdu, 8 * size, &r) && r.kind == UMTS_SECURITY_COMPLETE) umts_cipher_turn_in(&cell, UMTS_CS, &r), answers++;
	else after += answers == 1 && size == 9 && !memcmp(sdu, "\x55" "behind it", 9);
}

static void new_key_first(void)
{
	static const uint8_t ck[16] = {7};
	uint8_t msg[60], block[8][UMTS_BLOCK];
	struct umts_mac m;
	unsigned n = 0;
	reset();
	cell.deliver = changes_in;
	umts_cipher_key(&cell, UMTS_CS, ck), umts_cipher_key(&phone, UMTS_CS, ck);
	struct umts_rrc r = {.kind = UMTS_SECURITY_COMPLETE, .integrity = true, .domain = UMTS_CS};
	umts_cipher_turn_out(&phone, &r);
	umts_link_send(&phone, UMTS_SRB_CMD, msg, (size_t)umts_rrc_write(&r, true, msg, sizeof(msg)));
	memcpy(msg, "\x55" "behind it", 9), umts_link_send(&phone, UMTS_SRB_CMD, msg, 9);
	while (n < 8 && umts_link_tx(&phone, 0, block[n])) n++;
	for (unsigned i = n; i-- > 0;) if (umts_mac_read(false, block[i], &m)) umts_link_rx(&cell, &m, 0);	/* the last one first */
	check(n >= 3 && answers == 1 && after == 1, "a block under the new key that is here before the message about that key");
}

static void swallow(void *context, unsigned rb, uint8_t *sdu, size_t size) { (void)context, (void)rb; if (size) sdu[size - 1] ^= 1; }

/* Every kind of rubbish: nothing may be read or written outside. */
static void noise(void)
{
	struct umts_mac m;
	uint8_t block[UMTS_BLOCK];
	reset();
	cell.deliver = phone.deliver = swallow;
	for (unsigned i = 0; i < 1500000; i++) {
		for (unsigned k = 0; k < UMTS_BLOCK; k++) block[k] = (uint8_t)(rand() >> 7);
		const bool down = i & 1;
		if (rand() % 4) block[0] = down ? 0xd1 : 0x51, block[1] = 0x23, block[2] = (uint8_t)(0x40 | rand() % 5);
		if (rand() % 2) block[3] &= 0x80, block[4] &= 0xff;		/* near the window */
		if (umts_mac_read(down, block, &m) && (m.rb || down)) umts_link_rx(down ? &phone : &cell, &m, i);
		if (i % 5 == 0 && umts_link_send(&cell, 2 + (unsigned)rand() % 3, block, 1 + (unsigned)rand() % UMTS_BLOCK)) {}
		(void)umts_link_tx(&cell, i, block), (void)umts_link_tx(&phone, i, block);
		if (i % 5000 == 0) {
			umts_link_reset(&cell, true), umts_link_reset(&phone, false);
			cell.crnti = phone.crnti = 0x1234, cell.data = phone.data = true;
		}
	}
	check(true, "1500000 random blocks");
}

int main(void)
{
	random_traffic();
	by_hand();
	inputs();
	cipher_inputs();
	new_key_first();
	noise();
	printf("  link_test: %d failures\n", failures);
	return failures != 0;
}
