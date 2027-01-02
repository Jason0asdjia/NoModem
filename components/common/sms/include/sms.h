/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Text messages, the same in 4G and 5G (and 3G): what a NAS transport carries is a CP message of TS 24.011, in it RP and the TPDU of
 * TS 23.040. Texts are UTF-8 here; they go in 7 bit letters ('?' for one those do not have) and come in 7 or 16 bit ones. No heap, no log. */
#ifndef SMS_H_
#define SMS_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Digits as half octets, low one first, 0xf at the end of an odd number. Returns the bytes. */
size_t nr_bcd(uint8_t *out, const char *digits, size_t n);
void nr_digits(const uint8_t *bcd, size_t digits, char *out);

/* OTHER: nothing with a text (a status report); ROOM: the phone has room again. */
enum nr_text_kind { NR_TEXT_NONE, NR_TEXT_MESSAGE, NR_TEXT_CP_ACK, NR_TEXT_REPORT, NR_TEXT_FAILED, NR_TEXT_OTHER, NR_TEXT_ROOM };
enum { NR_TEXT_BYTES = 321 /* 160 letters of two bytes */, NR_TEXT_PARTS = 3, NR_TEXT_LONG = 481, NR_TEXT_FULL = 22 /* 24.011: memory capacity exceeded */ };
#define NR_TEXT_WIDE(coding) (((coding) & 0xec) == 8)	/* 16 bit letters; octets: no letters (23.038 4) */
#define NR_TEXT_OCTETS(coding) (!NR_TEXT_WIDE(coding) && ((coding) & ((coding) < 0xf0 ? 0xcc : 4)) == 4)
struct nr_text {
	uint8_t kind, ti, ref, cause;	/* FAILED: why */
	char number[21], text[NR_TEXT_BYTES];
	uint8_t header, protocol, coding, user_size;	/* as they came, for nr_text_forward(): user points into the message read */
	const uint8_t *user;
	uint32_t id;			/* the same for a copy sent again */
	uint16_t long_ref;		/* parts of a long text: which one, how many, this one's number from 1; parts 0: none */
	uint8_t parts, part;
	bool again;			/* a phone's: it may have come before */
};
size_t nr_text_write(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, uint8_t *out, size_t capacity);
/* The same with a text of any length, part 0 and so on, each with the ref after the last one's; 0: there is no such part. */
size_t nr_text_part(bool from_cell, uint8_t ti, uint8_t ref, const char *center, const char *number, const char *text, unsigned part, uint8_t *out, size_t capacity);
/* Marks a phone's message that goes again (23.040 TP-RD): the network drops it when it has it. */
void nr_text_again(uint8_t *cp);
/* A phone's message t on its way to another phone, any letters, parts of a long one too. */
size_t nr_text_forward(const struct nr_text *t, const char *from, uint8_t *out, size_t capacity);
size_t nr_text_answer(bool from_cell, uint8_t kind, uint8_t ti, uint8_t ref, uint8_t cause, uint8_t out[7]);	/* CP-ACK or the report; cause: why not */
void nr_text_read(bool from_cell, const uint8_t *cp, size_t n, struct nr_text *t);

/* The phone's side: what comes goes to in(), once, a long text of up to NR_TEXT_PARTS parts whole (one at a time; a longer one part by part). */
struct nr_inbox {
	bool (*in)(void *arg, const char *from, const char *text);	/* false: no room, the network keeps it */
	void *arg;
	bool full;			/* one was refused: nr_text_room() once there is room; the owner clears it */
	uint32_t last;			/* the last one's id */
	uint8_t parts, have, coding[NR_TEXT_PARTS], user[NR_TEXT_PARTS][141];
	uint16_t long_ref;
	char from[21], text[NR_TEXT_LONG];
};
/* A CP message from the network, read into *t. Returns our answers in out, 0 to 2, each behind its size, or -ENOTSUP. */
int nr_text_got(struct nr_inbox *b, const uint8_t *cp, size_t n, struct nr_text *t, uint8_t out[2][8]);
size_t nr_text_room(uint8_t ti, uint8_t ref, uint8_t out[5]);	/* the CP message "there is room again" */

/* The cell's side: texts go between its own cards' numbers and its console, nowhere else. */
struct nr_box {				/* the text that waits for a card's phone, as it will go out */
	char number[21];		/* the card's phone number, set by the owner */
	uint8_t size, cp[190];		/* 0: none, or the phone has it */
	uint32_t took;			/* the last text from it: its id */
	bool full;			/* its phone had no room for it: it waits until the phone says that there is room (RP-SMMA) or signs in anew, nobody is called */
	uint8_t tries, news;		/* how often it went out; what became of it, for nr_box_news() */
};
enum { NR_BOX_TRIES = 5 };		/* a text that went out so often without any report is dropped */
static inline bool nr_box_waits(const struct nr_box *b) { return b->size && !b->full; }	/* worth a page */
bool nr_box_go(struct nr_box *b);	/* It waits, and may go out once more; the sender then counts it in tries. */
const char *nr_box_news(struct nr_box *b);	/* What became of its text, once, for the console: "has it", "refused it ..."; else NULL */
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
