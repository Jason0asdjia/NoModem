/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A dedicated bearer's block on a dedicated transport channel (25.321 9.2.1.4): the bearer's logical channel - 1 in 4 bits ("C/T": several bearers
 * share the channel), then the RLC block of 144 bits: 148 bits, UMTS_DCH bytes (dch.h's signalling configuration, 25.331 13.7.1). The link (umts_link.h)
 * knows RACH and FACH blocks alone: there the same RLC block stands behind 24 bits (what the block is, the phone's C-RNTI, the bearer). These two turn
 * one into the other, at both ends, so that nothing above the MAC header changes with the channel. */
#ifndef UMTS_DCH_H_
#define UMTS_DCH_H_
#include <string.h>
#include "umts_link.h"

enum { UMTS_DCH = 19 };

/* block: one of the link's for RACH (the phone's) or FACH (the cell's). false: none of a dedicated bearer of the phone with this C-RNTI (the common
 * channel's, another phone's, one named by U-RNTI, a block of 360 bits): that one stays on RACH or FACH. */
static inline bool umts_dch_from(const uint8_t block[UMTS_BLOCK], uint16_t crnti, uint8_t out[UMTS_DCH])
{
	if ((block[0] & 0x30) != 0x10 || (block[0] >> 6 != 1 && block[0] >> 6 != 3) || umts_block_size(block) != UMTS_SMALL) return false;
	if (((block[0] & 15U) << 12 | block[1] << 4 | block[2] >> 4) != crnti) return false;
	for (unsigned i = 0; i < UMTS_DCH; i++) out[i] = (uint8_t)(block[i + 2] << 4 | (i + 3 < UMTS_SMALL ? block[i + 3] >> 4 : 0));
	return true;
}

/* down: the cell's block, as it would be on the FACH; else the phone's, as on the RACH. */
static inline void umts_dch_to(const uint8_t in[UMTS_DCH], bool down, uint16_t crnti, uint8_t block[UMTS_BLOCK])
{
	memset(block, 0, UMTS_BLOCK);
	block[0] = (uint8_t)((down ? 0xd0 : 0x50) | crnti >> 12), block[1] = (uint8_t)(crnti >> 4), block[2] = (uint8_t)(crnti << 4);
	for (unsigned i = 0; i < UMTS_DCH; i++) {
		block[i + 2] |= in[i] >> 4;
		if (i + 3 < UMTS_SMALL) block[i + 3] = (uint8_t)(in[i] << 4);
	}
	block[UMTS_BIG] = UMTS_SMALL;
}
#endif
