/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "sms.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

size_t nr_bcd(uint8_t *out, const char *digits, size_t n)
{
	for (size_t i = 0; i < n; i += 2) out[i / 2] = (uint8_t)((i + 1 < n ? digits[i + 1] & 15 : 15) << 4 | (digits[i] & 15));
	return (n + 1) / 2;
}

void nr_digits(const uint8_t *bcd, size_t digits, char *out)
{
	for (size_t i = 0; i < digits; i++) {
		const unsigned d = bcd[i / 2] >> (i % 2 ? 4 : 0) & 15;
		if (d > 9) digits = i;
		else out[i] = (char)('0' + d);
	}
	out[digits] = '\0';
}

enum { sms_pd = 9, cp_data = 1, cp_ack = 4, cp_error = 16 };

/* TS 23.038 6.2.1: the 7 bit letters; 27 leads to the second table, here "code, letter" by turns. */
static const uint16_t letters[] = u"@£$¥èéùìòÇ\nØø\rÅåΔ_ΦΓΛΩΠΨΣΘΞ\x1b" u"ÆæßÉ !\"#¤%&'()*+,-./0123456789:;<=>?¡ABCDEFGHIJKLMNOPQRSTUVWXYZÄÖÑÜ§¿abcdefghijklmnopqrstuvwxyzäöñüà";
static const uint16_t second[] = u"\x14^({)}/\\<[=~>]@|e€";
enum { escape = 27 };

static unsigned next_letter(const char **s)	/* UTF-8; 0 at the end, what is broken comes as it is */
{
	const uint8_t *p = (const uint8_t *)*s;
	const unsigned more = p[0] >= 0xf0 ? 3 : p[0] >= 0xe0 ? 2 : p[0] >= 0xc0 ? 1 : 0;
	unsigned c = p[0] & (more ? 0x3fU >> more : 0xffU), n = 1;
	for (; n <= more && (p[n] & 0xc0) == 0x80; n++) c = c << 6 | (p[n] & 63U);
	*s += p[0] ? n : 0;
	return c;
}

static bool put_letter(char **out, const char *end, unsigned c)	/* false: no room */
{
	char *p = *out;
	const unsigned more = c < 0x80 ? 0 : c < 0x800 ? 1 : c < 0x10000 ? 2 : 3;
	if (end - p < (int)more + 2) return false;
	*p++ = (char)(more ? 0xff00U >> (more + 1) | c >> 6 * more : c);
	for (unsigned i = more; i-- > 0;) *p++ = (char)(0x80U | (c >> 6 * i & 63U));
	*p = 0, *out = p;
	return true;
}

/* The next letter in 7 bit codes, 1 or 2 of them; 0 at the end. */
static unsigned codes(const char **s, uint8_t code[2])
{
	const unsigned c = next_letter(s);
	for (unsigned i = 0; c && i < 128; i++) if (letters[i] == c && i != escape) return code[0] = (uint8_t)i, 1;
	for (unsigned i = 1; c && i < sizeof(second) / 2; i += 2) if (second[i] == c) return code[0] = escape, code[1] = (uint8_t)second[i - 1], 2;
	return code[0] = '?', c != 0;
}

/* The end of the part of s that has room codes. */
static const char *part_end(const char *s, unsigned room, unsigned *used)
{
	uint8_t code[2];
	const char *next = s;
	*used = 0;
	for (unsigned n; (n = codes(&next, code)) != 0 && *used + n <= room; s = next) *used += n;
	return s;
}

static size_t address(const char *number, bool semi_octets, uint8_t *out)	/* its length in digits (TPDU) or octets (RP) */
{
	const bool plus = number[0] == '+';
	const size_t n = strlen(number + plus);
	out[1] = plus ? 0x91 : 0x81;
	const size_t bytes = nr_bcd(out + 2, number + plus, n);
	out[0] = (uint8_t)(semi_octets ? n : 1 + bytes);
	return 2 + bytes;
}

static uint32_t tpdu_id(const uint8_t *p, const uint8_t *end)
{
	uint32_t h = *p++ & ~4U;	/* "more to come", or "sent again" */
	while (p < end) h = (h ^ *p++) * 16777619U;
	return h;
}

void nr_text_again(uint8_t *cp) { cp[8 + cp[6]] |= 4; }

/* All before the text of user bytes: returns where that goes, NULL: no room. */
static uint8_t *text_head(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const uint8_t kind[3], size_t user, uint8_t *out, size_t capacity)
{
	if (strlen(number) > 20 || strlen(center) > 20 || capacity < 3 + 2 + 14 + 1 + 24 + user) return NULL;
	uint8_t *p = out;
	*p++ = (uint8_t)(ti << 4 | sms_pd), *p++ = cp_data, p++;
	*p++ = from_cell, *p++ = ref;			/* RP-DATA */
	if (!from_cell) *p++ = 0;			/* from: nobody */
	p += address(center, false, p);
	if (from_cell) *p++ = 0;			/* to: nobody */
	uint8_t *const tpdu = ++p;
	*p++ = (from_cell ? 4 : 1) | kind[0];		/* DELIVER, no more to come; SUBMIT, no time limit */
	if (!from_cell) *p++ = ref;
	p += address(number, true, p);
	*p++ = kind[1], *p++ = kind[2];
	static uint8_t n;	/* a time: the cell has no clock, but no two texts are alike */
	if (from_cell) n = (uint8_t)((n + 1) % 60), memcpy(p, (const uint8_t[]){0x62, 0x21, 0x42, 0, 0, (uint8_t)(n % 10 << 4 | n / 10), 0}, 7), p += 7;
	tpdu[-1] = (uint8_t)(p + 1 + user - tpdu);
	out[2] = (uint8_t)(p + 1 + user - out - 3);
	return p;
}

size_t nr_text_forward(const struct nr_text *t, const char *from, uint8_t *out, size_t capacity)
{
	uint8_t *const p = text_head(true, 0, 0, "0", from, (const uint8_t[]){t->header, t->protocol, t->coding}, t->user_size - 1U, out, capacity);
	return p ? memcpy(p, t->user, t->user_size), (size_t)(p - out) + t->user_size : 0;
}

size_t nr_text_part(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, unsigned part, uint8_t *out, size_t capacity)
{
	enum { whole = 160, head = 7, room = whole - head };	/* the header of a part (23.040 9.2.3.24.1) in the place of 7 codes */
	unsigned used, parts = 1;
	const char *end = part_end(text, whole, &used), *s = text;
	const bool several = *end != 0;
	if (several) for (parts = 0, s = end = text; *end && parts < 255; parts++) if (end = part_end(end, room, &used), parts < part) s = end;
	if (part >= parts) return 0;
	end = part_end(s, several ? room : whole, &used);
	const size_t all = used + (several ? head : 0), bytes = (7 * all + 7) / 8;
	uint8_t *p = text_head(from_cell, ti, ref, center, number, (const uint8_t[3]){several ? 0x40 : 0}, bytes, out, capacity);	/* 7 bit letters */
	if (!p) return 0;
	*p++ = (uint8_t)all;
	memset(p, 0, bytes);
	if (several) memcpy(p, (const uint8_t[]){5, 0, 3, (uint8_t)(ref - part), (uint8_t)parts, (uint8_t)(part + 1)}, 6);
	uint8_t code[2];
	for (size_t bit = several ? 7 * head : 0; s < end;) {
		const unsigned n = codes(&s, code);
		for (unsigned i = 0; i < n; i++, bit += 7) {
			const unsigned v = (unsigned)code[i] << bit % 8;
			p[bit / 8] |= (uint8_t)v;
			if (v >> 8) p[bit / 8 + 1] |= (uint8_t)(v >> 8);
		}
	}
	return (size_t)(p - out) + bytes;
}

size_t nr_text_write(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, uint8_t *out, size_t capacity)
{
	unsigned used;
	return *part_end(text, 160, &used) ? 0 : nr_text_part(from_cell, ti, ref, center, number, text, 0, out, capacity);
}

static unsigned code_at(const uint8_t *user, unsigned at)
{
	const unsigned bit = 7 * at;
	return (user[bit / 8] | (bit % 8 > 1 ? (unsigned)user[bit / 8 + 1] << 8 : 0)) >> bit % 8 & 127;
}

/* The letters of user data (its length first) behind *out: 7 bit, 16 bit; octets are no letters. False: no room for all. */
static bool read_letters(const uint8_t *user, bool header, unsigned coding, char **out, const char *end)
{
	const unsigned size = *user++;
	const bool wide = NR_TEXT_WIDE(coding);
	if (NR_TEXT_OCTETS(coding)) return true;
	unsigned at = !header ? 0 : wide ? *user + 1U : ((*user + 1U) * 8 + 6) / 7;	/* the header: parts of a long text */
	while (at + wide < size) {
		unsigned c;
		if (wide) {
			c = (unsigned)user[at] << 8 | user[at + 1], at += 2;
			if (c >> 10 == 0x36 && at + 1 < size) c = 0x10000U + ((c & 0x3ffU) << 10 | ((unsigned)user[at] << 8 & 0x300U) | user[at + 1]), at += 2;	/* a pair (UTF-16) */
		} else {
			const unsigned v = code_at(user, at++);
			c = letters[v];
			if (v == escape) {
				if (at >= size) break;
				const unsigned w = code_at(user, at++);
				c = letters[w];		/* 6.2.1.1: what the second table has not */
				for (unsigned i = 0; i + 1 < sizeof(second) / 2; i += 2) if (second[i] == w) c = second[i + 1];
			}
		}
		if (!put_letter(out, end, c ? c : ' ')) return false;
	}
	return true;
}

size_t nr_text_answer(bool from_cell, uint8_t kind, uint8_t ti, uint8_t ref, uint8_t cause, uint8_t out[7])
{
	out[0] = (uint8_t)((ti ^ 8) << 4 | sms_pd);	/* the flag: the other side began */
	out[1] = kind == NR_TEXT_CP_ACK ? cp_ack : cp_data;
	if (kind == NR_TEXT_CP_ACK) return 2;
	out[2] = cause ? 4 : 2;
	out[3] = (from_cell ? 3 : 2) + (cause ? 2 : 0);	/* RP-ACK, RP-ERROR */
	out[4] = ref, out[5] = 1, out[6] = cause;
	return cause ? 7 : 5;
}

void nr_text_read(bool from_cell, const uint8_t *cp, size_t n, struct nr_text *t)
{
	memset(t, 0, sizeof(*t));
	if (n < 2 || (cp[0] & 15) != sms_pd) return;
	t->ti = cp[0] >> 4;
	if (cp[1] == cp_ack) t->kind = NR_TEXT_CP_ACK;
	if (cp[1] == cp_error) t->kind = NR_TEXT_FAILED;
	t->cause = 111;
	if (cp[1] != cp_data || n < 5 || cp[2] > n - 3 || cp[2] < 2) return;
	const uint8_t *p = cp + 3, *const end = p + cp[2];
	const unsigned type = *p++ & 7;
	t->ref = *p++;
	if (type == (from_cell ? 3 : 2)) t->kind = NR_TEXT_REPORT;
	if (type == (from_cell ? 5 : 4)) t->kind = NR_TEXT_FAILED, t->cause = p + 1 < end ? p[1] & 127 : 111;
	if (from_cell && type == 5 && p < end && end - p > *p + 4 && p[1 + *p] == 0x41 && p[4 + *p] == 0xc5) t->kind = NR_TEXT_REPORT;	/* it has that one */
	if (!from_cell && type == 6) t->kind = NR_TEXT_ROOM;
	if (type != from_cell) return;
	t->kind = NR_TEXT_OTHER;
	for (unsigned i = 0; i < 2; i++) if (p < end) p += 1 + *p;	/* from, to */
	if (p >= end || end - p - 1 < *p || *p < 8) return;
	p++;
	t->id = tpdu_id(p, end);
	const uint8_t first = *p++;
	if ((first & 3) != !from_cell) return;		/* not a DELIVER, SUBMIT: a status report */
	if (!from_cell) p++, t->again = first & 4;
	const unsigned digits = *p++, ton = *p++ & 0x70;
	const bool plus = ton == 0x10;
	if (digits + plus > 20 || end - p < (int)(digits + 1) / 2 + 3) return;
	t->number[0] = '+';
	if (ton == 0x50) {	/* a name in 7 bit letters */
		uint8_t name[12] = {(uint8_t)(4 * digits / 7)};
		char *to = t->number;
		memcpy(name + 1, p, (digits + 1) / 2);
		*to = 0, (void)read_letters(name, false, 0, &to, t->number + sizeof(t->number));
	} else nr_digits(p, digits, t->number + plus);
	p += (digits + 1) / 2;
	t->protocol = *p++;
	const unsigned coding = t->coding = *p, after = from_cell ? 7 : (first >> 3 & 3) == 2 ? 1 : first >> 3 & 3 ? 7 : 0;	/* the time */
	if (end - p < (int)after + 2) return;
	p += 1 + after;
	t->user = p, t->header = first & 0x40;
	const unsigned size = *p++, user = NR_TEXT_OCTETS(coding) || NR_TEXT_WIDE(coding) ? size : (7 * size + 7) / 8;
	if (user > (size_t)(end - p) || user > 140 || (t->header && (!user || p[0] >= user))) return;
	t->user_size = (uint8_t)(1 + user);
	t->kind = NR_TEXT_MESSAGE;
	for (unsigned i = 1; t->header && i + 1 < p[0]; i += 2U + p[i + 1]) {	/* which part of what */
		const bool two = p[i] == 8 && p[i + 1] == 4 && i + 5 <= p[0], one = p[i] == 0 && p[i + 1] == 3 && i + 4 <= p[0];
		if (one || two) t->long_ref = one ? p[i + 2] : (uint16_t)(p[i + 2] << 8 | p[i + 3]), t->parts = p[i + 3 + two], t->part = p[i + 4 + two];
	}
	char *out = t->text;
	(void)read_letters(t->user, t->header, coding, &out, t->text + sizeof(t->text));
}

/* The phone's side */

/* What has come of the long text goes on, in its order. */
enum { long_done = 0x80 };	/* in have: all of it did */
static bool long_out(struct nr_inbox *b)
{
	char *to = b->text;
	*to = 0;
	for (unsigned i = 0; !(b->have & long_done) && i < b->parts; i++) if (b->have >> i & 1U) (void)read_letters(b->user[i], true, b->coding[i], &to, b->text + sizeof(b->text));
	if (*b->text && !b->in(b->arg, b->from, b->text)) return false;
	return b->have = b->have == (1U << b->parts) - 1U ? long_done : 0, true;
}

/* 0, or why not. */
static uint8_t inbox(struct nr_inbox *b, const struct nr_text *t)
{
	const bool of_long = t->parts > 1 && t->parts <= NR_TEXT_PARTS && t->part && t->part <= t->parts;
	const bool same_one = of_long && b->long_ref == t->long_ref && b->parts == t->parts && !strcmp(b->from, t->number);
	if (t->id == b->last || t->kind != NR_TEXT_MESSAGE || NR_TEXT_OCTETS(t->coding) || t->protocol == 0x40) return 0;	/* a copy; not for people */
	if (same_one && b->have & long_done) return 0;
	if (!same_one) {
		if (!long_out(b)) return NR_TEXT_FULL;	/* another one comes, that one stays unfinished */
		if (!of_long) return b->in(b->arg, t->number, t->text) ? b->last = t->id, 0 : NR_TEXT_FULL;
		b->long_ref = t->long_ref, b->parts = t->parts, b->have = 0, memcpy(b->from, t->number, sizeof(b->from));
	}
	const unsigned i = t->part - 1U;
	const uint8_t had = b->have;
	memcpy(b->user[i], t->user, t->user_size), b->coding[i] = t->coding, b->have |= (uint8_t)(1U << i);
	if (b->have == (1U << b->parts) - 1U && !long_out(b)) return b->have = had, NR_TEXT_FULL;
	b->last = t->id;
	return 0;
}

int nr_text_got(struct nr_inbox *b, const uint8_t *cp, size_t n, struct nr_text *t, uint8_t out[2][8])
{
	nr_text_read(true, cp, n, t);
	if (t->kind == NR_TEXT_NONE) return -ENOTSUP;
	if (cp[1] != cp_data) return 0;
	out[0][0] = (uint8_t)nr_text_answer(false, NR_TEXT_CP_ACK, t->ti, 0, 0, out[0] + 1);
	if (t->kind != NR_TEXT_MESSAGE && t->kind != NR_TEXT_OTHER) return 1;
	const uint8_t cause = inbox(b, t);
	b->full |= cause == NR_TEXT_FULL;
	out[1][0] = (uint8_t)nr_text_answer(false, NR_TEXT_REPORT, t->ti, t->ref, cause, out[1] + 1);
	return 2;
}

size_t nr_text_room(uint8_t ti, uint8_t ref, uint8_t out[5])
{
	return memcpy(out, (const uint8_t[]){(uint8_t)(ti << 4 | sms_pd), cp_data, 2, 6, ref}, 5), 5;
}

/* The cell's side */

static bool same(const char *a, const char *b) { return a && b && *a && !strcmp(a + (a[0] == '+'), b + (b[0] == '+')); }

int nr_post_box(const struct nr_post *o, const char *number)
{
	for (unsigned i = 0; o->boxes && i < o->count; i++) if (same(o->boxes[i].number, number)) return (int)i;
	return -ENOENT;
}

/* The text is over: the phone has it (1), never said so (2), or 128 + why it refused it (24.011 8.2.5.4). */
enum { box_there = 1, box_silent, box_refused = 128 };
static void box_end(struct nr_box *b, uint8_t news) { b->size = b->tries = 0, b->full = false, b->news = news; }

bool nr_box_go(struct nr_box *b)
{
	if (nr_box_waits(b) && b->tries >= NR_BOX_TRIES) box_end(b, box_silent);
	return nr_box_waits(b);
}

const char *nr_box_news(struct nr_box *b)
{
	static char s[48];
	const uint8_t news = b->news;
	b->news = 0;
	if (news < box_refused) return news == box_there ? "has it" : news ? "never reported it: dropped" : NULL;
	(void)snprintf(s, sizeof(s), "refused it, cause %u: %s", news - box_refused, news == box_refused + NR_TEXT_FULL ? "no room, it waits" : "dropped");
	return s;
}

int nr_post_text(const struct nr_post *o, const char *to, const char *from, const char *text)
{
	const int i = nr_post_box(o, to);
	if (i < 0) return i;
	struct nr_box *const b = &o->boxes[i];
	if (b->size) return -EBUSY;
	b->size = (uint8_t)nr_text_write(true, 0, 0, "0", from, text, b->cp, sizeof(b->cp));
	return b->size ? i : -EINVAL;
}

char *nr_post_typed(uint8_t ch, char **to)
{
	static char line[180];
	static size_t len;
	if (ch != '\r' && ch != '\n') {
		if (len < sizeof(line) - 1) line[len++] = (char)ch;
		return NULL;
	}
	line[len] = 0, len = 0;
	char *const text = line[0] == 't' && line[1] == ' ' ? strchr(line + 2, ' ') : NULL;
	if (text) *text = 0, *to = line + 2;
	return text ? text + 1 : NULL;
}

/* 0, or why not (24.011 8.2.5.4). */
static uint8_t post(const struct nr_post *o, unsigned who, const struct nr_text *t, int *to)
{
	if (o->boxes && t->again && t->id == o->boxes[who].took) return *to = -1, 0;	/* our answer was lost */
	*to = nr_post_box(o, t->number);
	if (*to < 0 && !same(o->console, t->number)) return 1;		/* no such number */
	if (*to < 0) return o->text_in ? o->text_in(o->context, who, t->number, t->text) : (void)0, 0;
	struct nr_box *const b = &o->boxes[*to];
	if (b->size) return 41;						/* one is there: later */
	b->size = (uint8_t)nr_text_forward(t, o->boxes[who].number, b->cp, sizeof(b->cp));
	return b->size ? 0 : 111;
}

int nr_post_up(const struct nr_post *o, unsigned who, bool *texting, const uint8_t *cp, size_t n, uint8_t out[2][8], int *to)
{
	struct nr_text t;
	int answers = 0;
	*to = -1;
	nr_text_read(false, cp, n, &t);
	if (t.kind == NR_TEXT_NONE) return -ENOTSUP;
	if (t.kind == NR_TEXT_CP_ACK) return 0;
	if (cp[1] == cp_data) out[0][0] = (uint8_t)nr_text_answer(true, NR_TEXT_CP_ACK, t.ti, 0, 0, out[0] + 1), answers = 1;
	struct nr_box *const b = o->boxes ? &o->boxes[who] : NULL;
	const bool refused = t.kind == NR_TEXT_FAILED && t.ti & 8;	/* (not a word about its own text) */
	if (*texting && b && (refused || t.kind == NR_TEXT_REPORT)) {
		*texting = false;
		if (refused && t.cause == NR_TEXT_FULL) b->full = true, b->tries = 0, b->news = box_refused + NR_TEXT_FULL;
		else box_end(b, refused ? (uint8_t)(box_refused + t.cause) : box_there);
	}
	if (t.kind == NR_TEXT_ROOM && b) b->full = false;
	if (t.kind == NR_TEXT_ROOM) return *texting = false /* the one that waits goes again */, out[1][0] = (uint8_t)nr_text_answer(true, NR_TEXT_REPORT, t.ti, t.ref, 0, out[1] + 1), 2;
	if (t.kind != NR_TEXT_MESSAGE) return answers;
	const uint8_t cause = post(o, who, &t, to);
	if (!cause && b) b->took = t.id;
	out[1][0] = (uint8_t)nr_text_answer(true, NR_TEXT_REPORT, t.ti, t.ref, cause, out[1] + 1);
	return 2;
}
