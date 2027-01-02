/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts_link.h"

#include <errno.h>
#include <stddef.h>
#include <string.h>

#include "dch.h"
#include "lte_phy_internal.h"	/* rrc_read() */
#include "s3_lte_dl.h"		/* write_bits() */
#include "s3_lte_sec.h"		/* wipe() */

enum { am_size = 18, am_room = 16 };
enum { li_exact = 0, li_begins = 0x7c, li_status = 0x7e, li_padding = 0x7f };	/* length indicators with a meaning of their own (25.322 9.2.2.8) */
enum { sufi_end, sufi_window, sufi_ack, sufi_list, sufi_bitmap, sufi_rlist, sufi_move, sufi_moved };
enum { pdu_status, pdu_reset, pdu_reset_ack };

_Static_assert(UMTS_BODY >= (int)UMTS_PDU, "a block's place");

static bool am(unsigned rb) { return rb >= 2; }
static unsigned pdu_size(const struct umts_link *l, unsigned rb) { return rb != UMTS_RB_DATA ? am_size : l->fast ? l->net ? DCH_DOWN : DCH_UP : umts_size(l->big) - UMTS_MAC_HEAD; }
static unsigned window(const struct umts_link *l, unsigned rb, bool down) { return rb == UMTS_RB_DATA && l->fast && down ? UMTS_FAST_WINDOW : UMTS_WINDOW; }
static unsigned mask(unsigned rb) { return am(rb) ? 4095 : 127; }
static unsigned ahead(unsigned rb, unsigned sn, unsigned of) { return (sn - of) & mask(rb); }

void umts_link_reset(struct umts_link *l, bool net)
{
	const umts_uia uia = l->uia;
	const umts_uea uea = l->uea;
	void (*const up)(void *, unsigned, uint8_t *, size_t) = l->deliver;
	void *const context = l->context;
	const struct umts_rb common = l->rb[0];
	wipe(l, offsetof(struct umts_link, tx));
	l->net = net, l->uia = uia, l->uea = uea, l->deliver = up, l->context = context;
	if (net) l->rb[0] = common;
	else l->rb[0].lost = true;
	l->rb[1].lost = true;
	for (unsigned i = 0; i < UMTS_RX_PDUS; i++) if (l->rx[i].of == l->id) l->rx[i].of = 0;
	for (unsigned i = 0; i < UMTS_PDUS; i++) if (l->tx[i].of == l->id && !(net && l->tx[i].rb == 0)) l->tx[i].of = 0;
}

/* MAC (25.321 9.2.1). TCTF: down 2 or 8 bits, up 2; UE id type and UE id; the bearer's logical channel - 1. */

bool umts_mac_read(bool down, const uint8_t block[UMTS_BLOCK], struct umts_mac *m)
{
	const unsigned size = umts_block_size(block);
	struct rrc_bits in = {.bytes = block, .bits = 8 * size};
	memset(m, 0, sizeof(*m));
	const unsigned type = rrc_read(&in, 2);
	if (!down && type == 0) {
		m->size = UMTS_SMALL;
		for (unsigned i = 0; i < UMTS_SMALL; i++) m->pdu[i] = (uint8_t)(block[i] << 2 | (i + 1 < UMTS_SMALL ? block[i + 1] >> 6 : 0));
		return true;
	}
	if (down && block[0] == 0x40) in.pos = 8;
	else if (type == (down ? 3U : 1U)) {
		const unsigned id = rrc_read(&in, 2);
		if (id > 1) return false;
		m->by_urnti = id == 0;
		m->name = rrc_read(&in, id ? 16 : 32);
		m->rb = (uint8_t)(rrc_read(&in, 4) + 1);
		if (m->rb >= UMTS_RBS) return false;
	} else return false;
	if (size - in.pos / 8 > UMTS_PDU) return false;
	m->size = (uint8_t)(size - in.pos / 8);
	memcpy(m->pdu, block + in.pos / 8, m->size);
	return true;
}

void umts_mac_common_up(const uint8_t *msg, size_t size, uint8_t block[UMTS_BLOCK])
{
	memset(block, 0, UMTS_BLOCK);
	for (unsigned i = 0; i < size && i < UMTS_SMALL; i++) {
		block[i] |= msg[i] >> 2;
		if (i + 1 < UMTS_SMALL) block[i + 1] = (uint8_t)(msg[i] << 6);
	}
}

static void put_block(const struct umts_link *l, unsigned rb, const uint8_t *pdu, size_t size, uint8_t block[UMTS_BLOCK])
{
	size_t at = 0;
	memset(block, 0, UMTS_BLOCK);
	if (rb == 0) write_bits(block, &at, 0x40, 8);
	else {
		const bool by_urnti = l->by_urnti && rb == 1;
		write_bits(block, &at, l->net ? 3 : 1, 2);
		write_bits(block, &at, !by_urnti, 2);
		write_bits(block, &at, by_urnti ? l->urnti : l->crnti, by_urnti ? 32 : 16);
		write_bits(block, &at, rb - 1, 4);
	}
	memcpy(block + at / 8, pdu, size);
	block[UMTS_BIG] = (uint8_t)(at / 8 + size > UMTS_SMALL ? at / 8 + size : UMTS_SMALL);
}

/* RLC, sending. Every message begins a block of its own, and blocks are built at once: a repeat is the same bytes. */

/* A store and its size. A block is looked for from the place on that its number names: mostly it is there. */
#define TX(l) (l)->id, (l)->tx, UMTS_PDUS
#define RX(l) (l)->id, (l)->rx, UMTS_RX_PDUS

static struct umts_pdu *find(uint8_t id, struct umts_pdu *pool, unsigned size, unsigned rb, unsigned sn)
{
	for (unsigned i = 0, k = sn % size; i < size; i++, k = k + 1 == size ? 0 : k + 1) if (pool[k].of == id && pool[k].rb == rb && pool[k].sn == sn) return &pool[k];
	return NULL;
}

static unsigned vacant(const struct umts_pdu *pool, unsigned size)
{
	unsigned n = 0;
	for (unsigned i = 0; i < size; i++) n += !pool[i].of;
	return n;
}

static struct umts_pdu *get(uint8_t id, struct umts_pdu *pool, unsigned size, unsigned rb, unsigned sn)
{
	for (unsigned i = 0, k = sn % size; i < size; i++, k = k + 1 == size ? 0 : k + 1) if (!pool[k].of) return pool[k] = (struct umts_pdu){.of = id, .rb = (uint8_t)rb, .sn = (uint16_t)sn}, &pool[k];
	return NULL;
}

/* 25.331 8.5.8, 8.6.3.4: s goes on to block p, in order, some may be missing; then p is ciphered or deciphered, all behind its number (25.322). */
static void cipher(struct umts_link *l, struct umts_count *s, struct umts_pdu *p, bool down)
{
	const unsigned head = am(p->rb) ? 2 : 1;
	while (s->turns && ahead(p->rb, p->sn, s->sn) >= ahead(p->rb, s->at[0], s->sn))
		*s = (struct umts_count){.sn = s->at[0], .key = s->next[0], .turns = s->turns - 1, .at = {s->at[1]}, .next = {s->next[1]}};
	s->hfn += p->sn < s->sn;		/* not at the first number itself, be it 0: other than for the RRC numbers */
	s->sn = p->sn;
	if (s->key) l->uea(l->cipher.ck[s->key - 1], s->hfn << (am(p->rb) ? 12 : 7) | p->sn, p->rb - 1U, down, p->body + head, 8U * (p->size - head));
}

int umts_link_send(struct umts_link *l, unsigned rb, uint8_t *msg, size_t size)
{
	struct umts_rb *b = &l->rb[rb];
	const unsigned whole = am(rb) ? pdu_size(l, rb) : rb == 0 ? UMTS_SMALL - 1 : l->by_urnti ? 16 : am_size, head = am(rb) ? 2 : 1;
	if (!size || size > UMTS_SDU) return -EMSGSIZE;
	if ((size + 2) / (whole - head) + 2 + (rb == UMTS_RB_DATA ? UMTS_SRB_PDUS : 0) > vacant(l->tx, UMTS_PDUS)) return -EAGAIN;
	if (l->seal.on && rb < UMTS_SRBS && rb) umts_seal(l, rb, msg, 8 * size);
	size_t at = 0;
	for (bool ended = false; !ended; b->built = (uint16_t)((b->built + 1) & mask(rb))) {
		struct umts_pdu *const p = get(TX(l), rb, b->built);
		uint8_t li[3];
		unsigned n = 0;
		if (!am(rb) && at == 0) li[n++] = li_begins;	/* so a phone that listens from now on, or has lost the last block, can start here */
		const size_t left = size - at;
		size_t take = whole - head - n;
		if (left == 0) li[n++] = li_exact, li[n++] = li_padding, take = 0, ended = true;
		else if (left < take) {
			li[n++] = (uint8_t)left;
			if (left < take - 1) li[n++] = li_padding;
			take = left, ended = true;
		}
		p->size = (uint8_t)whole;
		if (am(rb)) p->body[0] = (uint8_t)(0x80 | b->built >> 5), p->body[1] = (uint8_t)(b->built << 3 | (n ? 1 : 0));
		else p->body[0] = (uint8_t)(b->built << 1 | (n ? 1 : 0));
		for (unsigned i = 0; i < n; i++) p->body[head + i] = (uint8_t)(li[i] << 1 | (i + 1 < n));
		memcpy(p->body + head + n, msg + at, take);
		at += take;
		if (rb) cipher(l, &l->cipher.out[rb], p, l->net);
	}
	return 0;
}

static void put_status(struct umts_link *l, unsigned rb, uint8_t pdu[UMTS_BODY])
{
	struct umts_rb *const b = &l->rb[rb];
	unsigned holes = 0, sn = b->next, from[7], more[7];
	size_t at = 4;						/* control, status */
	memset(pdu, 0, UMTS_BODY);
	while (sn != b->high && holes < 7) {
		if (find(RX(l), rb, sn)) { sn = (sn + 1) & 4095; continue; }
		from[holes] = sn, more[holes] = 0;
		for (sn = (sn + 1) & 4095; sn != b->high && more[holes] < 15 && !find(RX(l), rb, sn); sn = (sn + 1) & 4095) more[holes]++;
		holes++;
	}
	if (b->moved) write_bits(pdu, &at, sufi_moved, 4), write_bits(pdu, &at, b->at, 4), write_bits(pdu, &at, b->next, 12), b->moved = false;	/* once for each request: lost, it is asked for again */
	if (holes) write_bits(pdu, &at, sufi_list, 4), write_bits(pdu, &at, holes, 4);
	for (unsigned i = 0; i < holes; i++) write_bits(pdu, &at, from[i], 12), write_bits(pdu, &at, more[i], 4);
	write_bits(pdu, &at, sufi_ack, 4), write_bits(pdu, &at, sn, 12);	/* all below, but for the list */
}

bool umts_link_busy(const struct umts_link *l, unsigned rb) { return l->rb[rb].built != l->rb[rb].acked; }

bool umts_link_room(const struct umts_link *l, size_t size)
{
	const struct umts_rb *b = &l->rb[UMTS_RB_DATA];
	if (l->cipher.key[UMTS_PS] && !l->cipher.out[UMTS_RB_DATA].key) return false;	/* its START is on the way: a block built now would be in the clear, and the phone could never read it */
	return l->data && ((b->built - b->sent) & 4095) < (l->fast ? 16 : 8) && (size + 2) / (pdu_size(l, UMTS_RB_DATA) - 2) + 2 + UMTS_SRB_PDUS <= vacant(l->tx, UMTS_PDUS);
}

bool umts_link_owes(const struct umts_link *l)
{
	for (unsigned rb = 2; rb < UMTS_RBS; rb++) if (l->rb[rb].polled || l->rb[rb].reset_ack) return true;
	return false;
}

/* An acknowledged bearer's next block: a repeat, a new one, or, after a silence, an old one again with a poll. */
static struct umts_pdu *next_am(struct umts_link *l, unsigned rb, uint32_t now)
{
	struct umts_rb *b = &l->rb[rb];
	struct umts_pdu *p = NULL;
	bool more = false;
	const bool fast = l->fast && rb == UMTS_RB_DATA;
	for (unsigned i = 0; i < UMTS_PDUS; i++) {	/* (one look at the store, not one for each number: behind an old hole there are many) */
		struct umts_pdu *const q = &l->tx[i];
		if (q->of != l->id || q->rb != rb || !q->again) continue;
		more |= p != NULL;
		if (!p || ahead(rb, q->sn, b->acked) < ahead(rb, p->sn, b->acked)) p = q;
	}
	const unsigned most = window(l, rb, l->net);
	if (!p && b->sent != b->built && ahead(rb, b->sent, b->acked) < most && (!l->hold || rb == UMTS_SRB_CMD)) {
		p = find(TX(l), rb, b->sent);
		b->sent = (uint16_t)((b->sent + 1) & 4095);
		more = b->sent != b->built && ahead(rb, b->sent, b->acked) < most && (!fast || p->sn % (l->net ? 32 : 8) != 7);	/* (at that speed not only at the window's end) */
	}
	if (!p && now - b->poll_at >= (fast && l->net ? UMTS_FAST_POLL_MS : UMTS_POLL_MS))	/* the last one without an answer */
		for (unsigned sn = b->sent; !p && sn != b->acked;) sn = (sn - 1) & 4095, p = find(TX(l), rb, sn);
	if (!p) return NULL;
	p->again = false;
	if (++p->tries > UMTS_TRIES) l->failed = true;
	p->body[1] = (uint8_t)((p->body[1] & ~4) | (more ? 0 : 4));
	b->poll_at = now;
	return p;
}

/* The next block of the bearers from .. to - 1: its size, 0: none; *from: whose it is. */
static size_t next(struct umts_link *l, unsigned *from, unsigned to, uint32_t now, uint8_t pdu[UMTS_BODY])
{
	const unsigned first = *from;
	if (l->hold && !l->net && !umts_link_busy(l, UMTS_SRB_CMD)) l->hold = false;	/* the cell has our answer */
	for (unsigned rb = first < 2 ? 2 : first; rb < to && !l->failed; rb++) {
		struct umts_rb *b = &l->rb[rb];
		memset(pdu, 0, UMTS_BODY);
		if (b->reset_ack) {
			size_t at = 8;
			pdu[0] = (uint8_t)(pdu_reset_ack << 4 | (b->reset - 1) << 3), b->reset_ack = false;
			write_bits(pdu, &at, (l->cipher.out[rb].hfn - 1) & 0xfffff, 20);	/* the one before the reset */
		}
		else if (b->polled && now - b->status_at >= (l->fast && rb == UMTS_RB_DATA ? UMTS_FAST_STATUS_MS : UMTS_STATUS_MS)) put_status(l, rb, pdu), b->polled = false, b->status_at = now;
		else continue;
		return *from = rb, pdu_size(l, rb);
	}
	for (unsigned rb = first; rb < to; rb++) {
		struct umts_rb *b = &l->rb[rb];
		struct umts_pdu *p = NULL;
		if (rb && l->failed) return 0;
		if (am(rb)) p = next_am(l, rb, now);
		else if (b->sent != b->built && (rb == 0 || !l->hold)) p = find(TX(l), rb, b->sent), b->acked = b->sent = (uint16_t)((b->sent + 1) & 127), p->of = 0;
		if (p) return *from = rb, memcpy(pdu, p->body, p->size), p->size;
	}
	return 0;
}

bool umts_link_tx(struct umts_link *l, uint32_t now, uint8_t block[UMTS_BLOCK])
{
	uint8_t pdu[UMTS_BODY];
	unsigned rb = 0;
	const size_t size = next(l, &rb, l->fast ? UMTS_RB_DATA : UMTS_RBS, now, pdu);
	return size && (put_block(l, rb, pdu, size, block), true);
}

size_t umts_link_data(struct umts_link *l, uint32_t now, uint8_t pdu[UMTS_BODY])
{
	struct umts_rb *const b = &l->rb[UMTS_RB_DATA];
	if (!l->data || !l->fast) return 0;
	/* In the silent frames of a cell on one board a phone reads blocks of noise. When for 160 ms there is no good one among them it is out of step (25.214 4.3.1.2), and
	 * after 17 s the link is lost. So while nothing is under way it gets a status again and again. */
	if (UMTS_TURNS && l->net && b->sent == b->acked) b->polled = true;
	return next(l, &(unsigned){UMTS_RB_DATA}, UMTS_RBS, now, pdu);
}

/* RLC, receiving */

/* The other end lacks n blocks from sn on. */
static void missing(struct umts_link *l, unsigned rb, unsigned sn, unsigned n)
{
	for (; n; n--, sn = (sn + 1) & 4095) {
		struct umts_pdu *const p = ahead(rb, sn, l->rb[rb].acked) < ahead(rb, l->rb[rb].sent, l->rb[rb].acked) ? find(TX(l), rb, sn) : NULL;
		if (p) p->missing = true;
	}
}

/* A status' "super fields" (25.322 9.2.2.11), as many as we know. */
static void super_fields(struct umts_link *l, unsigned rb, struct rrc_bits *in, uint32_t now)
{
	struct umts_rb *b = &l->rb[rb];
	while (!in->truncated) {
		const unsigned type = rrc_read(in, 4);
		if (type == sufi_window) (void)rrc_read(in, 12);
		else if (type == sufi_list) {
			for (unsigned n = rrc_read(in, 4); n; n--) {
				const unsigned sn = rrc_read(in, 12), more = rrc_read(in, 4);
				if (!in->truncated) missing(l, rb, sn, more + 1);
			}
		} else if (type == sufi_bitmap) {
			const unsigned n = 8 * (rrc_read(in, 4) + 1), first = rrc_read(in, 12);
			for (unsigned i = 0; i < n; i++) if (!rrc_read(in, 1) && !in->truncated) missing(l, rb, (first + i) & 4095, 1);
		} else if (type == sufi_rlist) {	/* the first one missing, then the distances from one to the next; or 0: a run, so many more follow */
			unsigned n = rrc_read(in, 4), sn = rrc_read(in, 12), value = 0, shift = 0;
			bool run = false;
			if (!in->truncated) missing(l, rb, sn, 1);
			for (; n; n--) {
				const unsigned word = rrc_read(in, 4);
				value |= word >> 1 << shift, shift += 3;
				if (!(word & 1) && shift < 12) continue;
				if (in->truncated) break;
				value &= 4095;
				if (run) missing(l, rb, (sn + 1) & 4095, value), sn = (sn + value) & 4095, run = false;
				else if (value == 0) run = true;
				else sn = (sn + value) & 4095, missing(l, rb, sn, 1);
				value = shift = 0;
			}
		} else if (type == sufi_ack) {
			const unsigned to = rrc_read(in, 12), n = ahead(rb, to, b->acked), out = ahead(rb, b->sent, b->acked);
			if (in->truncated || n > out) return;	/* an old one */
			for (unsigned i = 0; i < UMTS_PDUS; i++) {
				struct umts_pdu *const p = &l->tx[i];
				if (p->of != l->id || p->rb != rb || ahead(rb, p->sn, b->acked) >= out) continue;
				if (!p->missing && ahead(rb, p->sn, b->acked) < n) p->of = 0;
			}
			while (b->acked != b->sent && !find(TX(l), rb, b->acked)) b->acked = (uint16_t)((b->acked + 1) & 4095);
			if (n) b->poll_at = now;		/* (one without news is no answer to what went out last) */
			return;					/* always the last one */
		} else if (type == sufi_move) {			/* it gives up on a message after 40 tries: nothing below the last of these numbers comes any more (11.6.3) */
			const unsigned n = rrc_read(in, 4);
			unsigned to = 0;
			for (unsigned i = 0; i < (n ? n : 1); i++) to = rrc_read(in, 12);
			const uint8_t used = (uint8_t)rrc_read(in, 4);	/* so many length fields of that block belong to it, too */
			if (in->truncated) return;
			b->moved = b->polled = true, b->at = 0;
			if (ahead(rb, to, b->next) > mask(rb) / 2) continue;	/* an old one */
			for (unsigned i = 0; i < UMTS_RX_PDUS; i++) if (l->rx[i].of == l->id && l->rx[i].rb == rb && ahead(rb, l->rx[i].sn, b->taken) < ahead(rb, to, b->taken)) l->rx[i].of = 0;
			if (ahead(rb, b->high, b->next) < ahead(rb, to, b->next)) b->high = (uint16_t)to;
			b->taken = b->next = (uint16_t)to, b->done = used, b->lost = false;
			while (b->next != b->high && find(RX(l), rb, b->next)) b->next = (uint16_t)((b->next + 1) & 4095);
			if (b->next == to) b->at = used;
		} else return;					/* the end, or one that our settings never bring */
	}
}

static void read_status(struct umts_link *l, unsigned rb, struct rrc_bits *in, uint32_t now)
{
	super_fields(l, rb, in, now);
	for (unsigned i = 0; i < UMTS_PDUS; i++) if (l->tx[i].of == l->id && l->tx[i].rb == rb) l->tx[i].again |= l->tx[i].missing, l->tx[i].missing = false;	/* (the first of two blocks has no ACK) */
}

static void drop(uint8_t id, struct umts_pdu *pool, unsigned size, unsigned rb) { for (unsigned i = 0; i < size; i++) if (pool[i].of == id && pool[i].rb == rb) pool[i].of = 0; }

/* Does a status ride on this block, behind its data? */
static void riding(struct umts_link *l, const struct umts_pdu *p, uint32_t now)
{
	for (unsigned i = 2, more = (p->body[1] & 3) == 1; more && i < p->size; i++) {
		more = p->body[i] & 1;
		if (p->body[i] >> 1 != li_status) continue;	/* R2 for D/C */
		unsigned end = 0, k = 2;
		for (; p->body[k] & 1 && k < i; k++) end = p->body[k] >> 1;
		struct rrc_bits in = {.bytes = p->body, .bits = 8U * p->size, .pos = 8U * (i + 1 + end) + 4};
		if (!more && in.pos < in.bits && !(p->body[in.pos / 8] >> 4 & 7)) read_status(l, p->rb, &in, now);
	}
}

/* What is complete and in order goes up. The blocks of a message stay in store until its end is there. A block is deciphered only when its turn has come:
 * from bearer 2 it may be here before the message that tells of its new key. */
static void take(struct umts_link *l, unsigned rb, uint32_t now)
{
	struct umts_rb *b = &l->rb[rb];
	size_t n = 0;
	for (unsigned sn = b->taken; sn != b->next; sn = (sn + 1) & mask(rb)) {
		struct umts_pdu *const p = find(RX(l), rb, sn);
		if (!p) return;
		if (rb && !p->open) {
			cipher(l, &l->cipher.in[rb], p, !l->net);
			p->open = true;
			if (am(rb)) riding(l, p, now);
		}
		const unsigned done = sn == b->taken ? b->done : 0;
		unsigned at = am(rb) ? 2 : 1, lis = 0;
		bool more = p->body[at - 1] & 1, rest = true;
		for (const uint8_t *q = p->body + at; more && at < p->size; q++) more = *q & 1, at++, lis++;
		const unsigned first = at - lis, begin = at;		/* length fields; data: each length counts from there */
		for (unsigned i = 0; i < lis; i++) {
			const unsigned li = p->body[first + i] >> 1;
			if (li == li_padding || (am(rb) && li == li_status)) { rest = false; break; }
			if (!am(rb) && li == li_begins) {
				if (i >= done) b->lost = false, n = 0;
			} else if (li <= p->size - begin && begin + li >= at) {
				const unsigned size = begin + li - at;
				if (i >= done) {
					if (n + size <= UMTS_SDU) memcpy(l->work + n, p->body + at, size);
					n += size;
					b->taken = (uint16_t)sn, b->done = (uint8_t)(i + 1);
					if (n && n <= UMTS_SDU && !b->lost) l->deliver(l->context, rb, l->work, n);
					if (!p->of) return;			/* deliver() has reset the link */
					b->lost = false, n = 0;
				}
				at = begin + li;
			} else break;
		}
		if (rest && at < p->size) {
			const unsigned size = p->size - at;
			if (n + size <= UMTS_SDU) memcpy(l->work + n, p->body + at, size);
			n += size;
		}
	}
	for (unsigned i = 0; i < UMTS_RX_PDUS; i++) if (l->rx[i].of == l->id && l->rx[i].rb == rb && ahead(rb, l->rx[i].sn, b->taken) > mask(rb) / 2) l->rx[i].of = 0;
}

/* Of the cell's phones only one at a time may have more than the small share of the store in use: so its packet (94 blocks at most, and a window behind them)
 * always finds room, and then the next one's. Two half packets would fill the store for ever. */
static bool crowded(const struct umts_link *l)
{
	enum { WHOLE = 160 };	/* (a smaller store: one phone's) */
	unsigned n[2] = {0};
	for (unsigned i = 0; i < UMTS_RX_PDUS; i++) if (l->rx[i].of) n[l->rx[i].of != l->id]++;
	return UMTS_RX_PDUS > WHOLE && n[0] + WHOLE >= UMTS_RX_PDUS && n[1] + WHOLE > UMTS_RX_PDUS;
}

void umts_link_rx(struct umts_link *l, const struct umts_mac *m, uint32_t now)
{
	const unsigned rb = m->rb;
	struct umts_rb *b = &l->rb[rb];
	unsigned sn, keep = 0;		/* room that stays free: else blocks from behind a hole could shut out the one that is missing */
	if (l->failed || (rb == UMTS_RB_DATA && !l->data)) return;
	if (rb == UMTS_RB_DATA && l->cipher.key[UMTS_PS] && !l->cipher.in[rb].key && !l->cipher.in[rb].turns) return;	/* its START is on the way: it repeats this */
	if (!am(rb)) {
		sn = m->pdu[0] >> 1;
		if (sn != b->next) drop(RX(l), rb), b->taken = (uint16_t)sn, b->done = 0, b->lost = true;
	} else if (!(m->pdu[0] & 0x80)) {
		struct rrc_bits in = {.bytes = m->pdu, .bits = 8U * m->size, .pos = 4};
		const unsigned type = m->pdu[0] >> 4, number = (m->pdu[0] >> 3 & 1) + 1U;
		if (type == pdu_status) read_status(l, rb, &in, now);
		else if (type == pdu_reset) {			/* it has given up on a block: both directions begin at 0 (25.322 11.4.3) */
			if (b->reset != number) {
				drop(TX(l), rb), drop(RX(l), rb);
				*b = (struct umts_rb){.reset = (uint8_t)number};
				l->cipher.in[rb].hfn = rrc_read(&(struct rrc_bits){.bytes = m->pdu, .bits = 8U * m->size, .pos = 8}, 20);
				for (int k = 0; k < 2; k++) {		/* both go one on, and a change that was to come is there */
					struct umts_count *const s = k ? &l->cipher.in[rb] : &l->cipher.out[rb];
					*s = (struct umts_count){.hfn = s->hfn + 1, .key = s->turns ? s->next[s->turns - 1] : s->key};
				}
			}
			b->reset_ack = true;
		}
		return;
	} else {
		sn = (m->pdu[0] & 127U) << 5 | m->pdu[1] >> 3;
		const unsigned far = ahead(rb, sn, b->next);
		if (m->pdu[1] & 4) b->polled = true;
		if (far >= window(l, rb, !l->net) || find(RX(l), rb, sn)) return;		/* a repeat */
		if (far >= ahead(rb, b->high, b->next)) b->high = (uint16_t)((sn + 1) & 4095);	/* also of one we have no room for: else our status hides the hole before it */
		keep = (far ? UMTS_SRB_PDUS : 0) + (rb == UMTS_RB_DATA ? UMTS_SRB_PDUS : 0);
	}
	if (vacant(l->rx, UMTS_RX_PDUS) <= keep || (rb == UMTS_RB_DATA && crowded(l))) {	/* it comes again */
		if (rb != UMTS_RB_DATA || sn != b->next || ahead(rb, b->next, b->taken) < UMTS_RX_PDUS - UMTS_SRB_PDUS - 4) return;	/* 4: each bearer keeps a last block */
		/* A packet too long for us: it would stand in the way for ever. What is here of it goes, the rest is not given on. */
		for (unsigned i = 0; i < UMTS_RX_PDUS; i++) if (l->rx[i].of == l->id && l->rx[i].rb == rb && ahead(rb, l->rx[i].sn, b->taken) < ahead(rb, b->next, b->taken)) l->rx[i].of = 0;
		b->taken = b->next, b->done = 0, b->lost = true;
	}
	struct umts_pdu *const p = get(RX(l), rb, sn);
	memcpy(p->body, m->pdu, p->size = m->size);
	if (am(rb)) {
		while (b->next != b->high && find(RX(l), rb, b->next)) b->next = (uint16_t)((b->next + 1) & 4095);
		if (b->next != b->high) b->polled = true;		/* a hole: tell at once */
	} else b->next = (uint16_t)((sn + 1) & 127);
	take(l, rb, now);
}

/* Integrity */

void umts_seal_key(struct umts_link *l, const uint8_t ik[16], const uint32_t *fresh)
{
	if (fresh) l->seal = (struct umts_integrity){.on = true, .fresh = *fresh};
	else l->seal.newest ^= 1;
	memcpy(l->seal.ik[l->seal.newest], ik, 16);
}

void umts_seal_turn_out(struct umts_link *l, uint8_t at[UMTS_SRBS])
{
	for (unsigned rb = 0; rb < UMTS_SRBS; rb++) {
		struct umts_seal *s = &l->seal.out[rb];
		if (rb == 0 && !l->net) s->sn = (s->sn + 3 + 1) & 15;	/* 8.6.3.5.3: N302 (3, SIB1's default) + 2 ahead */
		at[rb] = (s->sn + 1) & 15;
		s->hfn = 0, s->key = l->seal.newest;				/* new keys: the count begins again, the number goes on */
	}
}

void umts_seal_turn_in(struct umts_link *l, const uint8_t at[UMTS_SRBS])
{
	for (unsigned rb = 0; rb < UMTS_SRBS; rb++) {
		l->seal.in[rb].turning = true;
		l->seal.in[rb].at = rb == UMTS_SRB_CMD ? (l->seal.in[rb].sn + 1) & 15 : at[rb];
	}
}

/* 8.5.10.3: the MAC over the message with the bearer in the MAC's place and number 0. */
static uint32_t mac_i(const struct umts_link *l, const struct umts_seal *s, unsigned rb, bool down, uint8_t *msg, size_t bits)
{
	size_t at = 0;
	memset(msg, 0, 4), msg[4] &= 7;
	write_bits(msg, &at, 1, 1), write_bits(msg, &at, rb, 32), write_bits(msg, &at, 0, 4);
	return l->uia(l->seal.ik[s->key], s->hfn << 4 | s->sn, l->seal.fresh, down, msg, bits);
}

void umts_seal(struct umts_link *l, unsigned rb, uint8_t *msg, size_t bits)
{
	struct umts_seal *s = &l->seal.out[rb];
	s->sn = (s->sn + 1) & 15;
	s->hfn += s->sn == 0;
	const uint32_t mac = mac_i(l, s, rb, l->net, msg, bits);
	size_t at = 1;
	memset(msg, 0, 4), msg[0] = 0x80, msg[4] &= 7;
	write_bits(msg, &at, mac, 32), write_bits(msg, &at, s->sn, 4);
}

int umts_seal_check(struct umts_link *l, unsigned rb, uint8_t *msg, size_t bits)
{
	struct umts_seal s = l->seal.in[rb];
	struct rrc_bits in = {.bytes = msg, .bits = bits};
	if (!l->seal.on) return 0;
	if (!rrc_read(&in, 1)) return -ENOMSG;
	const uint32_t mac = rrc_read(&in, 32);
	const uint8_t sn = (uint8_t)rrc_read(&in, 4);
	if (in.truncated) return -EBADMSG;
	if (s.turning && ((sn - s.sn - 1) & 15) >= ((s.at - s.sn - 1) & 15)) s = (struct umts_seal){.sn = (s.at - 1) & 15, .key = l->seal.newest, .seen = true};
	if (s.seen && sn == s.sn) return -EALREADY;
	if (s.seen && sn < s.sn) s.hfn++;
	s.sn = sn, s.seen = true;
	if (mac_i(l, &s, rb, !l->net, msg, bits) != mac) return -EACCES;
	l->seal.in[rb] = s;
	return 0;
}

/* Cipher */

void umts_cipher_key(struct umts_link *l, unsigned domain, const uint8_t ck[16])
{
	uint8_t *const key = &l->cipher.key[domain];
	*key = !ck ? 0 : (uint8_t)(1 + 2 * domain + (*key & 1));		/* not the place of the one in use */
	if (ck) memcpy(l->cipher.ck[*key - 1], ck, 16);
}

unsigned umts_cipher_bearers(const struct umts_link *l, unsigned domain) { return 0x1e | (domain == UMTS_PS && l->data ? 1U << UMTS_RB_DATA : 0); }

/* A third one takes the second's place: right where nothing was sent since (bearer 4 mostly), and a peer need not keep more (8.6.3.4). */
static void turn(struct umts_count *s, unsigned at, uint8_t key)
{
	if (s->turns < 2) s->turns++;
	s->at[s->turns - 1] = (uint16_t)at, s->next[s->turns - 1] = key;
}

void umts_cipher_turn_out(struct umts_link *l, struct umts_rrc *r)
{
	uint8_t msg[100];
	r->bearers = (uint8_t)umts_cipher_bearers(l, r->domain);
	const int size = umts_rrc_write(r, true, msg, sizeof(msg));		/* for its size only */
	for (unsigned rb = 1; rb < UMTS_RBS; rb++) if (r->bearers >> rb & 1) {
		r->cipher_at[rb] = (uint16_t)((l->rb[rb].built + (rb == UMTS_SRB_CMD ? size / am_room + 1 : 0)) & mask(rb));
		turn(&l->cipher.out[rb], r->cipher_at[rb], l->cipher.key[r->domain]);
	}
}

void umts_cipher_turn_in(struct umts_link *l, unsigned domain, const struct umts_rrc *r)
{
	for (unsigned rb = 1; rb < UMTS_RBS; rb++) if (umts_cipher_bearers(l, domain) >> rb & 1) turn(&l->cipher.in[rb], r->cipher_at[rb] & mask(rb), l->cipher.key[domain]);
}

void umts_cipher_data(struct umts_link *l, uint32_t start) { l->cipher.in[UMTS_RB_DATA] = l->cipher.out[UMTS_RB_DATA] = (struct umts_count){.hfn = start, .key = l->cipher.key[UMTS_PS]}; }

uint32_t umts_link_start(const struct umts_link *l)
{
	uint32_t most = 0;
	for (unsigned rb = 0; rb < UMTS_RBS; rb++) for (int k = 0; k < 2; k++) {
		const struct umts_count *const c = k ? &l->cipher.in[rb] : &l->cipher.out[rb];
		uint32_t top = c->key ? c->hfn >> (am(rb) ? 0 : 5) : 0;		/* the upper 20 bits of each count */
		if (top > most) most = top;
		if (rb < UMTS_SRBS && (top = (k ? &l->seal.in[rb] : &l->seal.out[rb])->hfn >> 8) > most) most = top;
	}
	return most + 2;
}

void umts_link_forget(struct umts_link *l) { wipe(&l->seal, sizeof(l->seal)), wipe(&l->cipher, sizeof(l->cipher)); }
