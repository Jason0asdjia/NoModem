/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Our phone's random access for a cell by turns (turns.h), as DAC words at 40 MS/s: a knock (preamble), 16 ms later the knock that the cell answers, and
 * behind it the 20 ms message with one block of 168 bits (3GPP TS 25.211 5.2.2.1, 25.212 4.2, 25.213 4.3). The phone does not wait for the answer.
 *
 * Time: the burst is one stream of banks. A bank is TX_BANK sample times = 400 us = 1,536 chips: TX_PLAYED words and the driver's hole of 14, in which
 * the signal goes on unseen. Bank 0 begins with the first knock's first chip; banks with nothing in them are silent.
 *
 * Levels: the data part on I and the control part on Q at 4 : 3 (the standard's 15 : 11 within 0.2 dB), so a scrambled chip is (+-1, +-7) or (+-7, +-1)
 * units; the knock has the same strength, (+-5, +-5). Chips are rectangles of 10 or 11 words: what the ear's sum over a chip is matched to. */
#ifndef UMTS_TX_H_
#define UMTS_TX_H_
#include <stdbool.h>
#include "turns.h"
#include "wcdma.h"

enum {
	TX_PLAYED = 15986, TX_BANK = 16000,
	TX_CHIPS = WCDMA_MSG_AT + 2 * WCDMA_FRAME,   /* a knock and its message */
	TX_BANKS = 64 + TURNS_ANSWER / 1536,
	TX_UNIT = 50,                           /* DAC steps: the strongest value is 7 units = 350 of 511 */
	TX_TURNS = 16,                          /* the carrier's turn: one of so many angles for each 32 chips */
};
struct umts_burst {
	const struct wcdma_prach *code;
	uint32_t step;                  /* chips a sample time, x 2^32 */
	uint32_t turn;                  /* the carrier's turn in 32 chips, x 2^32 */
	uint32_t pal[TX_TURNS][13];     /* message: small I | I minus << 1 | Q minus << 2; knock 8 + turn; 12: nothing. [a]: turned by a / TX_TURNS */
	uint32_t sig, cd[4], cc[8];     /* the signature twice, the data and the control code: a bit a chip, 1: -1 */
	uint32_t data[2][10], ctrl[5];  /* a bit a symbol: 300 of each frame, 150 of the control part */
};
/* block: 168 bits, the first is the top bit of block[0]. sig: 0..15. ppb: this board's clock is so much fast against the cell's. hz: the burst's carrier
 * lies so much above the radio's (the phone steers its uplink by what it tracks of the cell). */
void umts_burst_init(struct umts_burst *b, const struct wcdma_prach *code, unsigned sig, const uint8_t block[21], int ppb, int hz);
/* TX_PLAYED words of bank k (up to 10 more are written). false: nothing is sent in them, and nothing was written. */
bool umts_burst_bank(const struct umts_burst *b, unsigned k, uint32_t *words);

/* ---- umts_fire.c: the one door to the transmitter. The lab's limits are here and nowhere else: 1950 MHz and no other frequency, the power step, the
 * pace, and the length of a run. ---- */
enum {
	TX_STEP_MAX = 3,                /* of the driver's 0..17 (its table: step 10 = 0 dBm): another S3 over the cable records from step 2 on */
	TX_APART_US = 150000,           /* at most 6.7 bursts a second: one in each period of the cell */
	TX_RUN_US = 60000000,           /* a run ends 60 s after its beginning */
	TX_PAUSE_US = 1000000,          /* and a new one begins after this long without a burst */
};
/* Opens the transmit session and makes the burst's first two banks (1 ms of work). 0; -EINVAL: step over TX_STEP_MAX; -EPERM: too soon after the last
 * burst, or the run is over; the driver's error. */
int umts_fire_open(int step, const struct umts_burst *b);
int umts_fire(uint32_t target_cycle);           /* the burst, its first chip at target_cycle, 20 us or more ahead. 0; -EIO: a bank was late; the driver's error */
void umts_fire_close(void);                     /* always, after an open: the transmitter is off, and the radio receives at the cell's frequency */
#endif
