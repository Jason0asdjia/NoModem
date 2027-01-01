/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Receive-only DCI 1C for normal-CP LTE FDD SIB1 at 75/100 PRB.
 * The caller must verify the SI-RNTI, transport CRC and SIB1 payload. */
#pragma once
#include <stdint.h>
#include <stdbool.h>

static inline unsigned sib1_1c_width(unsigned nrb)
{
	return nrb == 75 ? 14 : nrb == 100 ? 15 : 0;
}

/* 36.321 5.3.1: k = floor(SFN / 2) mod 4 for SIB1, ceil(3k/2) mod 4. */
static inline unsigned sib1_1c_rv(unsigned sfn)
{
	unsigned k = (sfn >> 1) & 3U;
	return ((3U * k + 1U) >> 1) & 3U;
}

/* 36.213 tables 7.1.6.3-1 and 7.1.7.2.3-1 and 36.211 sec. 6.2.3.2.
 * The 4-VRB step covers one whole row of all four columns. For these
 * bandwidths no padding is needed and the slots select the same set
 * (slot 1 swaps column pairs). Gap 2 interleaves in 32-PRB units. */
static inline bool sib1_1c_map(unsigned nrb, unsigned bits, uint32_t prbs[4], uint16_t *tbs)
{
	static const uint16_t sizes[32] = {
		40,56,72,120,136,144,176,208,224,256,280,296,328,336,392,488,
		552,600,632,696,776,840,904,1000,1064,1128,1224,1288,1384,1480,1608,1736
	};
	const unsigned width = sib1_1c_width(nrb);
	if (!width || (bits >> width)) return false;
	const unsigned gap2 = bits >> (width - 1);
	const unsigned groups = nrb == 75 ? 16 : 24;
	const unsigned riv = (bits >> 5) & ((1U << (width - 6U)) - 1U);
	if (riv >= groups * (groups + 1U) / 2U) return false;
	unsigned first = riv % groups, count = riv / groups + 1;
	if (first + count > groups) {
		first = groups - 1 - first;
		count = groups + 2 - count;
	}
	if (!count || first + count > groups) return false;
	const unsigned rows = gap2 ? 8 : groups;
	for (int i=0; i<4; i++) prbs[i] = 0;
	for (unsigned r=first; r<first+count; r++) {
		const unsigned base = (r / rows) * (4U * rows) + (r % rows);
		for (unsigned j=0; j<4; j++) {
			const unsigned p = base + j * rows;
			if (p >= nrb) return false;
			prbs[p / 32] |= UINT32_C(1) << (p % 32);
		}
	}
	*tbs = sizes[bits & 31U];
	return true;
}
