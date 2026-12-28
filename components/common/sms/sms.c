/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "sms.h"

#include <errno.h>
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

static uint8_t letter(char c)		/* TS 23.038: like ASCII where most texts live */
{
	return c == '@' ? 0 : c == '$' ? 2 : c == '_' ? 0x11 : c == '\n' ? 10 : c >= ' ' && c < '`' && c != '[' && c != '\\' && c != ']' && c != '^' ? (uint8_t)c :
	       c >= 'a' && c <= 'z' ? (uint8_t)c : '?';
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
	if (from_cell) memcpy(p, (const uint8_t[]){0x62, 0x21, 0x42, 0, 0, 0, 0}, 7), p += 7;	/* a time: the cell has no clock */
	tpdu[-1] = (uint8_t)(p + 1 + user - tpdu);
	out[2] = (uint8_t)(p + 1 + user - out - 3);
	return p;
}

size_t nr_text_forward(const struct nr_text *t, const char *from, uint8_t *out, size_t capacity)
{
	uint8_t *const p = text_head(true, 0, 0, "0", from, (const uint8_t[]){t->header, t->protocol, t->coding}, t->user_size - 1U, out, capacity);
	return p ? memcpy(p, t->user, t->user_size), (size_t)(p - out) + t->user_size : 0;
}

size_t nr_text_write(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, uint8_t *out, size_t capacity)
{
	const size_t letters = strlen(text);
	uint8_t *p = letters > 160 ? NULL : text_head(from_cell, ti, ref, center, number, (const uint8_t[3]){0}, (7 * letters + 7) / 8, out, capacity);	/* 7 bit letters */
	if (!p) return 0;
	*p++ = (uint8_t)letters;
	memset(p, 0, (7 * letters + 7) / 8);
	for (size_t i = 0, bit = 0; i < letters; i++, bit += 7) {
		const unsigned v = (unsigned)letter(text[i]) << bit % 8;
		p[bit / 8] |= (uint8_t)v;
		if (v >> 8) p[bit / 8 + 1] |= (uint8_t)(v >> 8);
	}
	return (size_t)(p - out) + (7 * letters + 7) / 8;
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
	if (cp[1] != cp_data || n < 5 || cp[2] > n - 3 || cp[2] < 2) return;
	const uint8_t *p = cp + 3, *const end = p + cp[2];
	const unsigned type = *p++ & 7;
	t->ref = *p++;
	if (type == (from_cell ? 3 : 2)) t->kind = NR_TEXT_REPORT;
	if (type == (from_cell ? 5 : 4)) t->kind = NR_TEXT_FAILED;
	if (type != from_cell) return;
	for (unsigned i = 0; i < 2; i++) if (p < end) p += 1 + *p;	/* from, to */
	if (p >= end || end - p - 1 < *p || *p < 8) return;
	p++;
	const uint8_t first = *p++;
	if ((first & 3) != !from_cell) return;		/* DELIVER, SUBMIT */
	if (!from_cell) p++;
	const unsigned digits = *p++;
	const bool plus = (*p++ & 0x70) == 0x10;
	if (digits + plus > 20 || end - p < (int)(digits + 1) / 2 + 3) return;
	t->number[0] = '+';
	nr_digits(p, digits, t->number + plus);
	p += (digits + 1) / 2;
	t->protocol = *p++;
	const unsigned coding = t->coding = *p, after = from_cell ? 7 : (first >> 3 & 3) == 2 ? 1 : first >> 3 & 3 ? 7 : 0;	/* the time */
	if (end - p < (int)after + 2) return;
	p += 1 + after;
	t->user = p, t->header = first & 0x40;
	unsigned size = *p++, at = 0;
	const bool wide = (coding & 0xec) == 8, octets = wide || (coding & (coding < 0xf0 ? 0xcc : 4)) == 4;	/* 16 bit letters; no letters */
	if (first & 0x40 && p < end) at = wide ? *p + 1U : ((*p + 1U) * 8 + 6) / 7;	/* a header: parts of a long text */
	const unsigned user = octets ? size : (7 * size + 7) / 8;
	if (user > (size_t)(end - p) || user > 140) return;
	t->user_size = (uint8_t)(1 + user);
	t->kind = NR_TEXT_MESSAGE;
	char *out = t->text;
	if (wide) {
		for (; at + 1 < size; at += 2) *out++ = p[at] || p[at + 1] < ' ' || p[at + 1] > '~' ? '?' : (char)p[at + 1];
		return;
	}
	for (; !octets && at < size; at++) {
		const unsigned bit = 7 * at, v = (p[bit / 8] | (bit % 8 > 1 ? (unsigned)p[bit / 8 + 1] << 8 : 0)) >> bit % 8 & 127;
		*out++ = v == 0 ? '@' : v == 2 ? '$' : v == 0x11 ? '_' : v == 10 || (v >= ' ' && v <= 'Z') || (v >= 'a' && v <= 'z') ? (char)v : '?';
	}
}

/* The cell's side */

static bool same(const char *a, const char *b) { return a && b && *a && !strcmp(a + (a[0] == '+'), b + (b[0] == '+')); }

int nr_post_box(const struct nr_post *o, const char *number)
{
	for (unsigned i = 0; o->boxes && i < o->count; i++) if (same(o->boxes[i].number, number)) return (int)i;
	return -ENOENT;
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
	if (t.kind == NR_TEXT_REPORT && *texting) o->boxes[who].size = 0, *texting = false;
	if (t.kind != NR_TEXT_MESSAGE) return answers;
	out[1][0] = (uint8_t)nr_text_answer(true, NR_TEXT_REPORT, t.ti, t.ref, post(o, who, &t, to), out[1] + 1);
	return 2;
}
