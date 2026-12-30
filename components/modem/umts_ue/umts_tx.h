/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A phone's random access as DAC words at 40 MS/s: a knock (preamble) and the message with one block (3GPP TS 25.211 5.2.2.1, 25.212 4.2, 25.213 4.3), as the
 * cell's system information describes them (umts_si.h).
 *
 * Time: a burst is one stream of banks. A bank is TX_BANK sample times = 400 us = 1,536 chips: TX_PLAYED words and the driver's hole of 14, in which
 * the signal goes on unseen. Bank 0 begins with chip `from`; banks with nothing in them are silent.
 *
 * Levels: the knock and the message have the same strength, data and control part of it as the cell wants. Chips are rectangles of 10 or 11 words: what the
 * ear's sum over a chip is matched to. */
#ifndef UMTS_TX_H_
#define UMTS_TX_H_
#include <stdbool.h>
#include "umts_si.h"
#include "wcdma.h"

enum {
	TX_PLAYED = 15986, TX_BANK = 16000,
	TX_LEVEL = 353,                         /* DAC steps of 511: the strength of a chip */
	TX_BLOCK = 45,                          /* bytes of a block at most */
	TX_TURNS = 16,                          /* the carrier's turn: one of so many angles for each 32 chips */
};
struct umts_burst {
	const struct wcdma_prach *code;
	uint32_t step;                  /* chips a sample time, x 2^32 */
	uint32_t turn;                  /* the carrier's turn in 32 chips, x 2^32 */
	uint32_t pal[TX_TURNS][13];     /* message: small I | I minus << 1 | Q minus << 2; knock 8 + turn; 12: nothing. [a]: turned by a / TX_TURNS */
	uint32_t sig, cd[8], cc[8];     /* the signature twice, 256 chips of the data and the control code: a bit a chip, 1: -1 */
	uint32_t data[2][DCH_BITS], ctrl[5];    /* a bit a symbol: of each frame, of the control part */
	uint8_t shift;                  /* a data symbol is 32 << shift chips */
	uint32_t msg, last;             /* chips from the knock's begin to the message's, to its end */
	uint32_t from, to;              /* the part to be sent: the caller's (at first all) */
};
/* j: the combination of r that goes; block: its bits, the first is the top bit of block[0]. sig: 0..15. ppb: this board's clock is so much fast against the
 * cell's. hz: the burst's carrier lies so much above the radio's (the phone steers its uplink by what it tracks of the cell). */
void umts_burst_init(struct umts_burst *b, const struct wcdma_prach *code, const struct umts_rach *r, unsigned sig, unsigned j, const uint8_t *block, int ppb, int hz);
static inline unsigned umts_burst_banks(const struct umts_burst *b) { return (b->to - b->from + 1535) / 1536; }
/* TX_PLAYED words of bank k (up to 10 more are written). false: nothing is sent in them, and nothing was written. */
bool umts_burst_bank(const struct umts_burst *b, unsigned k, uint32_t *words);

/* ---- umts_fire.c: the one door to the transmitter. The lab's limits are here and nowhere else: 1950 MHz and no other frequency, and the power step. ---- */
enum { TX_STEP_MAX = 3 };       /* of the driver's 0..17 (its table: step 10 = 0 dBm): another S3 over the cable records from step 2 on */
/* Opens the transmit session and makes the burst's first two banks (1 ms of work). 0; -EINVAL: step over TX_STEP_MAX; the driver's error. */
int umts_fire_open(int step, const struct umts_burst *b);
int umts_fire(uint32_t target_cycle);           /* the burst, its first chip at target_cycle, 20 us or more ahead. 0; -EIO: a bank was late; the driver's error */
void umts_fire_close(void);                     /* always, after an open: the transmitter is off, and the radio receives at the cell's frequency */
#endif
