/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The transport channels of a S-CCPCH, as a cell's system information describes them (umts_si.h), read back (3GPP TS 25.212 4.2, 4.3): fixed or flexible
 * positions, intervals of one, two or (up to 600 bits a frame) four frames, the convolutional codes, the turbo code for blocks of up to 368 bits, CRC of 12 or 16
 * bits. Other channels are stepped over. */
#ifndef UMTS_FACH_H_
#define UMTS_FACH_H_
#include "umts_si.h"
#include "wcdma_rx.h"

struct umts_fach {
	struct umts_sccpch c;
	uint8_t kept;                                   /* so many frames have room below: 2 or 4 */
	uint16_t data;                                  /* data bits a frame */
	uint16_t size[UMTS_TRCHS][UMTS_TFS], most[UMTS_TRCHS];   /* coded bits of an interval, by format; the largest */
	int16_t more[UMTS_TRCHS][UMTS_TFS];             /* of them so many are sent twice (less than 0: not at all) */
	/* The last frames, by their number modulo `kept`: the number, where each channel begins in it, with which format, */
	struct { uint32_t number; uint16_t at[UMTS_TRCHS]; uint8_t tf[UMTS_TRCHS]; } was[4];
	int8_t bits[2 * WCDMA_S_BITS];                  /* and its data bits, the second interleaver undone */
};
void umts_fach_plan(struct umts_fach *f, const struct umts_sccpch *c);
/* Frame number `frame` (SFN) as wcdma_rx.sccpch gives it. out(): each block that was sent in an interval that ends here, first bit = top bit of byte 0;
 * channel: its place in c.t; good: its CRC (none: true). work: WCDMA_WORK_BYTES. */
void umts_fach_frame(struct umts_fach *f, const int8_t *soft, uint32_t frame, uint8_t *work, void (*out)(void *context, unsigned channel, const uint8_t *block, unsigned bits, bool good), void *context);
#endif
