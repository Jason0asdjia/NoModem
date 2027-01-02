/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A WCDMA downlink as DAC words for the ESP32-S3 at 40 MS/s (20 MS/s of content, every value written twice): pilot,
 * P-SCH, S-SCH, P-CCPCH (BCH), PICH, AICH, one S-CCPCH (PCH and FACH) and a dedicated channel (DPCH: a call's, or packets; only from a cell with a second board as
 * ear). Plain C but for the two vector functions (gen_dl20.py), which the PC runs in an interpreter (host/dl_test.c).
 *
 * Levels: the pilot is two units, every other channel one, the dedicated channel too. So
 * a chip is an odd number of units from -7 to 7 on each axis: three two-level streams of weight 4, 2 and 1, made
 * with a bit adder, 32 chips a step. A channel that is off stands on a code nobody reads (C(256,128)), two such
 * with opposite signs: they cancel. The whole signal is turned by -45 degrees.
 *
 * Time: a bank is 16,000 sample times = 1,536 chips = 400 us: WCDMA_PLAYED words and a hole, in which the signal
 * goes on unseen. 25 banks are a frame; bank 0 begins at chip 384 of frame 0, so no hole falls into an SCH. */
#ifndef WCDMA_DL_H_
#define WCDMA_DL_H_
#include <stddef.h>
#include <stdint.h>

#include "dch.h"
#include "turns.h"
#include "wcdma.h"
#include "wcdma_sysinfo.h"

enum {
	WCDMA_PLAYED = 15985,       /* words of a bank that are played */
	WCDMA_SEAM_CYCLES = 90,     /* the hole: 15 samples, so that the trim for the crystal can shorten it to the driver's 84 */
	WCDMA_BANK_CYCLES = 6 * WCDMA_PLAYED + WCDMA_SEAM_CYCLES,   /* 96,000 CPU cycles = 400 us */
	WCDMA_FRAME_BANKS = 25, WCDMA_FRAME_WORDS = 1200, WCDMA_BANK_WORDS = 48,   /* a word: 32 chips */
	WCDMA_MAX_RUNS = 5,
	WCDMA_RING = 8,             /* frames kept ready */
	WCDMA_FACH_BITS = 168, WCDMA_FACH_MID = 360, WCDMA_FACH_BIG = 488 /* instead of it, never beside a paging block */, WCDMA_PCH_BITS = 240,                 /* one block of each in 10 ms, as block type 5 says */
};

struct wcdma_job {      /* what the vector functions read: offsets fixed by gen_dl20.py */
	uint32_t *dst;      /* +0 */
	uint32_t blocks;    /* +4 */
	uint32_t r;         /* +8 */
	uint32_t bit;       /* +12 */
	const uint32_t *y;                        /* +16: wcdma_dl.y */
	const int8_t *t[3];                       /* +20 .. +28: the tables of weight 4, 2, 1 */
	const int8_t *sch;                        /* +32 */
	const uint16_t *k;                        /* +36 */
	uint32_t a0, pad;                         /* +40 */
	uint8_t carry[32];                        /* +48 */
} __attribute__((aligned(16)));
void wcdma20_run_plain(struct wcdma_job *job), wcdma20_run_sch(struct wcdma_job *job);

/* Blocks j .. j + n of a bank in one call; phase and at: where in the stored SCH piece, phase < 0: not at an SCH. */
struct wcdma_run { uint8_t j, n; int8_t phase; uint8_t at; };

/* What one frame carries beside pilot and SCH. Made on the other core, wcdma_frame_code(), some frames ahead. */
struct wcdma_frame {
	volatile uint32_t frame;        /* which frame this is, as a check */
	uint32_t pi;                    /* bit q: paging indicator q (of 18) of the PICH frame that begins 7680 chips before this frame */
	uint8_t bch[34];                /* P-CCPCH: 270 bits, the first is bit 0 of bch[0] */
	uint8_t sccpch[150];            /* S-CCPCH: 1200 bits the same way */
	uint8_t on;                     /* the S-CCPCH is sent in this frame */
	uint8_t dpch_there;             /* the DPCH is sent in this frame */
	volatile uint8_t turns;         /* a cell by turns: 0: the first table (turns.h), 1: the dedicated channel's, this frame is sent whole; 2: with its silence: */
	uint32_t dpch_code;             /* its code's signs within 8 chips, four times */
};

struct wcdma_dl {
	int8_t *t[3], *sch;               /* pulse tables of weight 4, 2, 1; the stored SCH piece */
	uint32_t *s_i, *s_q;              /* the scrambling code = the pilot, as bits (1: -1), 1200 words a frame */
	uint32_t ssch[15][8];             /* the S-SCH, per slot */
	uint32_t y[6][WCDMA_BANK_WORDS + 2];   /* the streams of the bank being built, 32 chips before it and 32 after: weight 4 I, Q; 2 I, Q; 1 I, Q */
	struct wcdma_frame ring[WCDMA_RING];
	/* What the dedicated channel sends in frame f: dpch[f % 4], as dch_dl_frame() makes it, before wcdma_frame_code(). Not more than 3 frames after the one
	 * whose last bank is still to be built */
	uint8_t dpch[4][DCH_AIR];
	uint32_t frame0;
	volatile uint32_t aich;           /* a cell by turns: 16 | signature: "go on" to it in the next access slot ai_slot (TURNS_AICH; or 12: the channel's table). Cleared when it is in a bank. */
	uint8_t ai_slot, ai_on, ai_sig, missing;   /* the AICH being sent; a frame that was not ready */
	struct wcdma_run run[WCDMA_FRAME_BANKS][WCDMA_MAX_RUNS];
	uint8_t runs[WCDMA_FRAME_BANKS];
	struct wcdma_job job;
};

/* Tables, codes and call lists for primary scrambling code psc (0..511), computed here. alloc: 16-byte aligned memory that stays (internal RAM),
 * 68,736 bytes in 6 pieces: 3 of 16,384, then 9,984 and 2 of 4,800. work: WCDMA_WORK bytes for the time of the call (not from the heap on the chip:
 * with them the third table found no piece of 16,384 any more). 0, or -1 (no memory: the pieces it got are in c). */
enum { WCDMA_WORK = 21504 };
int wcdma_dl_init(struct wcdma_dl *c, unsigned psc, void *(*alloc)(size_t bytes), double *work);

/* Transport coding (25.212) of one frame: fr->bch from the BCH block that begins in frame `frame` (even) or the one
 * before (odd): 246 bits, highest first; fr->sccpch from a PCH block (30 bytes) and a FACH block (fach_bits), either
 * may be NULL: CRC 16, code 1/2, repetition to 636 and 444 bits, TFCI 1, 2 or 3. Neither: the channel is off.
 * Where one of the two is missing its bits are sent as 0 (the standard: not sent). pi: see struct wcdma_frame.
 * dpch: what the dedicated channel in wcdma_dl.dpch is, its frames beginning with the P-CCPCH's (timing offset 0); NULL: none. */
void wcdma_frame_code(struct wcdma_frame *fr, uint32_t frame, const uint8_t bch[31], const uint8_t *pch, const uint8_t *fach, int fach_bits, uint32_t pi, const struct dch_cfg *dpch);

/* Paging one phone: the first frame after `from` whose S-CCPCH may carry a paging block for this IMSI, and in *pi the
 * indicator that goes with it. 25.304 8.3 (cycle of 128 frames, one S-CCPCH) and 25.211 5.3.3.10 (18 indicators); by turns: turns_page(). */
uint32_t wcdma_page_frame(uint64_t imsi, uint32_t from, uint32_t *pi);

/* Before the first bank: bank 0 will begin at chip 384 of frame frame0 (its SFN: frame0 mod 4096). The ring must
 * hold frame0 and the next; from then on frame f + 1 must be there 1 ms before chip 30720 of frame f. */
void wcdma_dl_start(struct wcdma_dl *c, uint32_t frame0);

/* The words of bank kb into bank[0 .. WCDMA_PLAYED) (15 words more are written). kb = 0, 1, 2, ... in order, each once. */
void wcdma_dl_bank(struct wcdma_dl *c, uint32_t kb, uint32_t *bank);

/* The crystal's error as the length of the seams. A bank must last 400 us of the carrier's time. The CPU's clock
 * is ppb / 1e9 fast (the value our cells keep in NVS; positive: the crystal runs high), and the carrier is
 * residual_hz above WCDMA_DL_MHZ after the driver's correction: so a bank is 96,000 (1 + ppb / 1e9) (1 - residual /
 * carrier) cycles. wcdma_dl_trim_step: what is over per bank, in 1e-9 cycles. wcdma_dl_trim: the whole cycles
 * to add to the seam after this bank; acc is the caller's, 0 at the start. */
static inline int64_t wcdma_dl_trim_step(int32_t ppb, int32_t residual_hz)
{
	return (int64_t)WCDMA_BANK_CYCLES * ppb - (int64_t)WCDMA_BANK_CYCLES * residual_hz * 1000 / WCDMA_DL_MHZ;
}
static inline int32_t wcdma_dl_trim(int64_t *acc, int64_t step)
{
	int32_t trim = 0;
	for (*acc += step; *acc >= 500000000; *acc -= 1000000000) trim++;
	for (; *acc < -500000000; *acc += 1000000000) trim--;
	return trim;
}
#endif
