/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What more than one part of the 3G radio needs, for the cell and the phone alike, both directions: codes (3GPP TS 25.213), channel coding
 * (25.212) and the tables of 25.211. Nothing is allocated. A code's chip as a bit: 1 = -1. */
#ifndef WCDMA_H_
#define WCDMA_H_
#include <stddef.h>
#include <stdint.h>

#ifdef ESP_PLATFORM	/* what runs for every sample or chip is in RAM */
#include "esp_attr.h"
#define WCDMA_HOT IRAM_ATTR
#else
#define WCDMA_HOT
#define DRAM_ATTR
#endif

enum { WCDMA_UARFCN = 10700, WCDMA_DL_MHZ = WCDMA_UARFCN / 5 /* 2140 */, WCDMA_UL_MHZ = WCDMA_DL_MHZ - 190 /* band 1 */ };
enum { WCDMA_SLOT = 2560, WCDMA_FRAME = 38400,	/* chips; */
       WCDMA_PRE = 4096 /* of a random access preamble */, WCDMA_MSG_AT = 20480 /* from its start to the 20 ms message's (AICH timing 1) */ };

extern const uint8_t wcdma_col30[30];			/* 25.212 Table 7: the second interleaver's columns in the order they are sent */
extern const uint8_t wcdma_rach_pilot[15];		/* 25.211 Table 8: a slot's 8 pilot bits, bit k = the k-th sent */
extern const uint8_t wcdma_ssc[64][15];			/* 25.213 Table 4: the secondary synchronisation code of each slot, by code group */
extern const int8_t wcdma_sch_a[16], wcdma_sch_sign[16], wcdma_sch_z[16];	/* 25.213 5.2.3.1: the sequence a, the P-SCH's signs, those of z */

static inline unsigned wcdma_parity(unsigned v) { v ^= v >> 8, v ^= v >> 4; return 0x6996U >> (v & 15U) & 1U; }	/* of 16 bits */
unsigned wcdma_ovsf(unsigned log2sf, unsigned k, unsigned i);	/* chip i of code k of length 2^log2sf */
/* Chips from .. from + count of downlink scrambling code n (16 x the primary code) into a frame's code, chip c at bit c % 32 of word c / 32. */
void wcdma_scramble(uint32_t *zi, uint32_t *zq, unsigned n, unsigned from, unsigned count);

/* The PRACH's scrambling code n = 16 x the cell's primary code + the code word number of system information 5: c1: c_long,1,n. w: (-1)^i c_long,2,n(2 floor(i / 2)).
 * Chips 0..4095 are the preamble's, the next 38400 a message frame's (25.213 4.3.2.5, 4.3.3.2). */
struct wcdma_prach { uint32_t c1[(WCDMA_PRE + WCDMA_FRAME) / 32], w[(WCDMA_PRE + WCDMA_FRAME) / 32]; };
void wcdma_prach_code(struct wcdma_prach *c, unsigned n);

unsigned wcdma_crc(const uint8_t *bits, unsigned n, unsigned size);	/* 4.2.1: of 12 or 16 bits; a bit a byte */
int wcdma_crc_good(const uint8_t *bits, unsigned n, unsigned size);	/* the parity bits behind them, last one first */
/* A block of n bits (first = top bit of block[0]), its CRC (0: none), 8 tail bits, the code of length 9 and rate 1/2 or 1/3 (4.2.3.1):
 * rate x (n + crc + 8) bits, a byte each. Returns their number. */
unsigned wcdma_encode(const uint8_t *block, unsigned n, unsigned crc, unsigned rate, uint8_t *out);
/* Undone: soft: `rate` values a step, positive = 0; period: the sums are brought back every so many steps (32 at most); bits: one a step;
 * trace: 32 bytes a step. On the chip by its vector unit, 12 to 29 times faster than the C code. */
void wcdma_viterbi(const int8_t *soft, unsigned steps, unsigned rate, unsigned period, uint8_t *bits, uint8_t *trace);
uint32_t wcdma_tfci_word(unsigned tfci);		/* 4.3.3: the 32 bits of the code word, bit i = b_i */
#endif
