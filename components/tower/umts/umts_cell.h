/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the cell does beside the radio, on core 0 and on the PC alike (host/chain.c): the frames' contents, the blocks that the ear has read, the lines
 * that come in, and the layers above (components/common/umts: umts_core) between them. No radio, no clock. All calls from one task, umts_cell_cards()
 * and umts_cell_begin() before the start. now: ms. With a second board as ear (UMTS_TURNS 0) lines come and
 * go through the PC: umts_line.h. */
#ifndef UMTS_CELL_H_
#define UMTS_CELL_H_
#include <stdbool.h>
#include "umts_line.h"
#include "umts_link.h"
#include "wcdma_dl.h"

struct umts_cell_set {
	bool barred;
	bool big;		/* data in blocks of 360 bits, both ways: 2.5 times as fast. Not with our own phone, which reads the small ones only */
	bool cipher;		/* UEA1, on both sides, for a phone that can; no calls then: speech has none here */
	bool fast;		/* packets on a dedicated channel. With a second board as ear only */
	uint16_t starts;	/* how often the cell was started: the area code and value tags follow it, so that a phone that still thinks it is signed in does it anew */
};
extern struct umts_cell_count { uint32_t fach, pch, up, bad; } umts_cell_count;
extern uint32_t umts_cell_heard;	/* by turns: when the ear heard a knock last: the cell is busy for TURNS_BUSY_MS */
extern uint32_t umts_cell_two;		/* by turns: the period + 1 whose second pair of silences is on (umts_cell_frame() says it, the sender reads it) */

int umts_cell_cards(char *p);		/* "<IMSI> <K> <OPc> ...", up to three of one test network, MCC 001 or 999. Their number, or -1: then none is kept */
void umts_cell_begin(struct wcdma_dl *c, const struct umts_cell_set *set);	/* before frame 0 */
void umts_cell_frame(uint32_t f, uint32_t now);		/* frame f into the ring: BCH, a due paging block, one FACH block, the dedicated channel. Once a frame, in order */
void umts_cell_up(const uint8_t *block, unsigned size, uint32_t now);	/* a RACH block of 21 or 45 bytes */
bool umts_cell_line(char *line, uint32_t now);		/* a line of those above, or "t <number> <text>" (it is changed); false: not understood */

/* The owner's: */
int sdr_console_printf(const char *fmt, ...);
void umts_cell_random(void *to, size_t size);
void umts_cell_said(const char *what, const uint8_t *b, unsigned size);		/* on the PC alone: what goes out: "down", "page", "ddown", "sdown", "fast" */
#endif
