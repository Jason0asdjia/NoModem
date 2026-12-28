/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Text messages, the same in 4G and 5G (and 3G): what a NAS transport carries is a CP message of TS 24.011, in it RP and the TPDU of
 * TS 23.040. 7 bit letters. No heap, no log. */
#ifndef SMS_H_
#define SMS_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Digits as half octets, low one first, 0xf at the end of an odd number. Returns the bytes. */
size_t nr_bcd(uint8_t *out, const char *digits, size_t n);
void nr_digits(const uint8_t *bcd, size_t digits, char *out);

enum nr_text_kind { NR_TEXT_NONE, NR_TEXT_MESSAGE, NR_TEXT_CP_ACK, NR_TEXT_REPORT, NR_TEXT_FAILED };
struct nr_text {
	uint8_t kind, ti, ref;
	char number[21], text[161];
	uint8_t header, protocol, coding, user_size;	/* as they came, for nr_text_forward(): user points into the message read */
	const uint8_t *user;
};
size_t nr_text_write(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, uint8_t *out, size_t capacity);
/* A phone's message t on its way to another phone, any letters, parts of a long one too. */
size_t nr_text_forward(const struct nr_text *t, const char *from, uint8_t *out, size_t capacity);
size_t nr_text_answer(bool from_cell, uint8_t kind, uint8_t ti, uint8_t ref, uint8_t cause, uint8_t out[7]);	/* CP-ACK or the report; cause: why not */
void nr_text_read(bool from_cell, const uint8_t *cp, size_t n, struct nr_text *t);

/* The cell's side: texts go between its own cards' numbers and its console, nowhere else. */
struct nr_box {				/* the text that waits for a card's phone, as it will go out */
	char number[21];		/* the card's phone number, set by the owner */
	uint8_t size, cp[190];		/* 0: none, or the phone has it */
};
struct nr_post {
	struct nr_box *boxes;		/* count of them, one a card; NULL: only texts to the console */
	unsigned count;
	const char *console;		/* the cell's own number; NULL: none */
	void (*text_in)(void *context, unsigned who, const char *to, const char *text);	/* a phone's text for the cell itself */
	void *context;
};
int nr_post_box(const struct nr_post *o, const char *number);	/* the card with this number, or -ENOENT */
/* A text from the cell's console into a card's box. The card; -ENOENT: no such number; -EBUSY: one waits there already; -EINVAL: too long. */
int nr_post_text(const struct nr_post *o, const char *to, const char *from, const char *text);
/* What is typed at the cell's console, byte by byte. The text of a whole line "t <number> <text>", and *to its number; else NULL. */
char *nr_post_typed(uint8_t ch, char **to);
/* A CP message from the phone of card who. Returns its answers in out, 0 to 2, each behind its size, or -ENOTSUP. *texting: that card's text is on
 * its way, cleared with the phone's report. *to: the card it wrote to, -1: none. */
int nr_post_up(const struct nr_post *o, unsigned who, bool *texting, const uint8_t *cp, size_t n, uint8_t out[2][8], int *to);
#endif
