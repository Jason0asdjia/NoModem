/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* System information of a small WCDMA FDD test cell: the 246 bits of each BCH transport block (3GPP TS 25.331).
 * Plain C, no heap; the blocks are packed once into about 150 bytes of static RAM. */
#ifndef WCDMA_SYSINFO_H_
#define WCDMA_SYSINFO_H_
#include <stdint.h>

struct wcdma_sysinfo_cell {
	uint16_t mcc, mnc;      /* test network: 001, 01 */
	uint8_t mnc_digits;     /* 2 or 3 */
	uint16_t lac;           /* location area code */
	uint8_t rac;            /* routing area code */
	uint32_t cell_id;       /* 28 bits */
	uint16_t psc;           /* primary scrambling code 0..511: the cell's own entry in block type 11 */
	uint8_t barred;         /* 1: cell barred, every access class too. 0: open, but for class 10 (emergency calls) */
	uint8_t big;            /* 1: a second block size, 360 bits, on RACH and FACH, 2: a third, 488 */
	int8_t pilot_dbm;       /* the pilot's power as the phone is told; less what it hears of it is the way, by which it sets its first power */
	uint8_t turn;           /* how often the cell was started: with it the value tags of the master block and of type 1 change */
};

/* What block type 5 says and wcdma_dl.c sends: one place for both. */
enum {
	WCDMA_CODE_PICH = 2, WCDMA_CODE_AICH = 3,   /* channelisation codes of length 256; the pilot is 0, the P-CCPCH 1 */
	WCDMA_CODE_SCCPCH = 1,                      /* of length 64 = codes 4..7 of length 256 */
	WCDMA_AICH_TIMING = 1,                      /* the AICH begins 7680 + 5120 x this chips after its preamble (25.211 7.3) */
	WCDMA_RACH_SIGNATURE = 0, WCDMA_RACH_SUBCHANNEL = 0,   /* the one signature and the one RACH sub-channel (25.214 6.1.1: every 12th access
	                                               slot) a phone may use: so the cell knows each answer before it is asked */
};

/* Packs the master information block and blocks 1, 3, 5, 7, 11. Before the first block; not while wcdma_bch_block runs. */
void wcdma_sysinfo_init(const struct wcdma_sysinfo_cell *c);

/* The BCH transport block sent in frames sfn and sfn + 1 (sfn 0..4095; an odd sfn gives the block of sfn - 1):
 * 246 bits, first bit = out[0] bit 7, the last two bits of out[30] are 0. CRC and coding (25.212) are the caller's. */
void wcdma_bch_block(unsigned sfn, uint8_t out[31]);
#endif
