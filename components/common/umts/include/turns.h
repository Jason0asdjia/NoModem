/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The timetable of a 3G cell on ONE board, mouth and ear by turns; the same numbers for the cell, our phone's receiver and its sender.
 *
 * Twice in each half period (8 frames) the cell may fall silent, listen at the uplink frequency and send on with its frame count unbroken. It cannot
 * answer a knock (random access preamble) it has just heard: the answer is due 12,800 chips after the knock's start. So it HEARS the knock of one
 * place and ANSWERS the phone's next one, 12 access slots later, which a phone without an answer sends by itself (3GPP TS 25.214 6.1). The message
 * that follows falls into the second silence, which happens only then. The first half's listening silence comes in every period, the second half's
 * only while the cell is BUSY: for TURNS_BUSY_MS after a knock was heard.
 *
 * Chips are counted from the start of a frame whose SFN is a multiple of the period. The cell says that it works so in its master block: the BCH block
 * that carries it (never in a silence) ends with the 12 bits TURNS_MARK and 4 bits n; the period is 2^n frames. Other cells have 0 there. */
#ifndef TURNS_H_
#define TURNS_H_
#include <stdint.h>

/* What the cell is built for: one board alone, or a sending board beside a hearing one, which is never silent. */
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#ifdef CONFIG_UMTS_CELL_SEND
#define UMTS_TURNS 0
#endif
#endif
#ifndef UMTS_TURNS
#define UMTS_TURNS 1
#endif

enum {
	TURNS_LOG2 = 4, TURNS_PERIOD = 1 << TURNS_LOG2, TURNS_HALF = TURNS_PERIOD / 2,
	TURNS_FROM = 2 * 38400 + 26496,     /* the first chip the cell does not send: a bank's edge (bank 17 of frame 2) */
	TURNS_KNOCK = 2 * 38400 + 33280,    /* the phone's preamble: a place of RACH sub-channel 0 */
	TURNS_TO = 3 * 38400 + 384 + 8 * 1536,      /* back after the knock: bank 8 of frame 3 (6.4 ms) */
	TURNS_ANSWER = 12 * 5120,           /* chips from the heard knock to the answered one (frame 4 chip 17,920), */
	TURNS_AICH = 6,                     /* whose answer is in this access slot of its two frames (frame 4 chip 30,720) */
	TURNS_FROM2 = 4 * 38400 + 384 + 23 * 1536,  /* the bank with the answer's end is the last: the message begins 2,688 chips later (frame 5 chip 0) */
	TURNS_TO2 = 7 * 38400 + 384 + 8 * 1536,     /* and ends at frame 7 chip 0: back at bank 8 of frame 7 */
	TURNS_LATE = 4,                     /* chips: a knock comes so much after its place at the cell's ear (two S3 boards over the cable) */
	/* Our own phone's signature, one that system information 5 does not offer: no shop phone draws it. A shop phone that knocks at the same place is
	 * 20 dB stronger at the ear; with a signature of its own ours is found beside it and its message read beside the other's. It does not wait for the
	 * answer. */
	TURNS_OWN = 5,
	TURNS_BUSY_MS = 2500,               /* longer than the phones' T300 of 2 s: a second try finds the cell still busy */
	TURNS_MARK_AT = 230, TURNS_MARK = 0xc17,    /* bit 230 to 245 of the BCH block's 246 */
};

/* The system information repeats every 32 frames; the silences cover type 7 (the message's, frames 6 and 7 of the even period) and types 1, 3, 5
 * and 11 (the second pair's). One such cycle in four is kept clear of them, so that a phone that comes new finds every type. */
static inline int turns_clear(unsigned sfn) { return !(sfn >> 5 & 3U); }
/* Is a knock heard in the silence of this frame (2 or 10 of a period) answered? Not before type 7 in a clear cycle. */
static inline int turns_answered(unsigned sfn) { return !(turns_clear(sfn) && !(sfn & 24U)); }

/* For the phone's receiver. period: frames, 0: a cell that never is silent. May the cell be silent at this chip of the frame with this SFN? From the
 * first silence's begin to the second's end: the phone does not know if a message comes. */
static inline int turns_at(unsigned period, unsigned sfn, int chip)
{
	const int c = period ? (int)(sfn % period) * 38400 + chip : 0;

	return c >= TURNS_FROM && c < TURNS_TO2;
}
/* ... in a busy cell's second pair of silences: such a slot is read, and nothing is followed in it. */
static inline int turns_maybe(unsigned period, unsigned sfn, int chip)
{
	const int c = period ? (int)(sfn % period) * 38400 + chip - (int)period * 19200 : -1;

	return !turns_clear(sfn) && ((c >= TURNS_FROM && c < TURNS_TO) || (c >= TURNS_FROM2 && c < TURNS_TO2));
}
/* For most of slot `slot` of that frame? */
static inline int turns_silent(unsigned period, unsigned sfn, int slot) { return turns_at(period, sfn, 2560 * slot + 1280); }

/* For the cell: a phone that has just sent may be back in frame 8. No S-CCPCH block for a phone in these frames; */
static inline int turns_dark(unsigned sfn) { return sfn % TURNS_PERIOD >= 2 && sfn % TURNS_PERIOD < TURNS_HALF; }
/* and a paging occasion (25.304 8.3: the PICH frame's SFN = IMSI mod 128; its indicator begins 7680 chips before that frame, the block is in the
 * frame after) that a silence would hit is held 8 frames later. */
static inline unsigned turns_page(unsigned sfn) { return sfn % TURNS_PERIOD >= 1 && sfn % TURNS_PERIOD < TURNS_HALF ? sfn + 8 : sfn; }

/* The period a master block's BCH block names (its 246 bits, a bit a byte); 0: none. */
static inline unsigned turns_period(const uint8_t *bits)
{
	unsigned v = 0;

	for (int i = 0; i < 16; i++) v = v << 1 | (bits[TURNS_MARK_AT + i] & 1U);
	return v >> 4 == TURNS_MARK && (v & 15U) >= 4 && (v & 15U) <= 12 ? 1U << (v & 15U) : 0;
}
#endif
