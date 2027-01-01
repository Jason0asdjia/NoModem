/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host-only checks for the receiver's compact SIB1 grant mapping.
 * From the repo root: cc -std=c11 -Wall -Wextra -Werror -Icomponents/modem/lte20
 * apps/cell_scan/tests/test_sib1_1c.c -o /tmp/check_1c && /tmp/check_1c */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "sib1_1c.h"

static unsigned riv(unsigned n, unsigned first, unsigned count)
{
	return count - 1 <= n / 2 ? n * (count - 1) + first : n * (n - count + 1) + n - 1 - first;
}

static void reference(unsigned nrb, unsigned gap2, unsigned first, unsigned count, unsigned slot, uint32_t *out)
{
	/* Independent column readout of the 36.211 interleaver, one VRB at
	 * a time. Both slots must give the same PRB set for the 4-VRB step. */
	unsigned gap = gap2 ? 16 : (nrb == 100 ? 48 : 32);
	unsigned unit = 2 * gap;
	memset(out, 0, 4 * sizeof(*out));
	for (unsigned v = first * 4; v < (first+count)*4; v++) {
		unsigned index = v % unit;
		unsigned physical = (index % 4) * (unit / 4) + index / 4;
		if (slot) physical = (physical + gap) % unit;
		physical += (v / unit) * unit;
		assert(physical < nrb);
		out[physical/32] |= UINT32_C(1) << (physical%32);
	}
}

int main(void)
{
	const unsigned rv[4] = {0, 2, 3, 1};
	unsigned valid = 0, invalid = 0;
	uint32_t prbs[4];
	uint16_t tbs;
	for (unsigned i = 0; i < 2048; i += 2) assert(sib1_1c_rv(i) == rv[(i%8)/2]);
	assert(!sib1_1c_map(50, 6, prbs, &tbs));
	for (unsigned bw=75; bw<=100; bw+=25) {
		const unsigned width = bw == 75 ? 14 : 15, n = bw == 75 ? 16 : 24;
		assert(sib1_1c_width(bw) == width);
		assert(!sib1_1c_map(bw, 1U<<width, prbs, &tbs));
		assert(sib1_1c_map(bw, 6, prbs, &tbs) && tbs == 176);
		const uint32_t expected75[4] = {0x10001, 0x10001, 0, 0};
		const uint32_t expected100[4] = {0x1000001, 0x10000, 0x100, 0};
		assert(!memcmp(prbs,bw == 75 ? expected75 : expected100,sizeof(prbs)));
		for (unsigned g = 0; g <= 1; g++) {
			bool seen[512] = {0};
			for (unsigned first=0; first<n; first++) for (unsigned cnt=1; cnt<=n-first; cnt++) {
				const unsigned r = riv(n, first, cnt);
				assert(!seen[r]);
				seen[r] = true;
				uint32_t slot0[4],slot1[4];
				reference(bw,g,first,cnt,0,slot0);
				reference(bw,g,first,cnt,1,slot1);
				assert(!memcmp(slot0,slot1,sizeof(slot0)));
				uint16_t prev = 0;
				for (unsigned t=0; t<32; t++) {
					unsigned word = (g << (width-1)) | (r << 5) | t;
					assert(sib1_1c_map(bw, word, prbs, &tbs));
					assert(tbs > prev && tbs % 8 == 0 && tbs <= 1736);
					assert(!memcmp(slot0, prbs, sizeof(prbs)));
					prev = tbs;
					valid++;
				}
			}
			for (unsigned r=0; r<(1U<<(width-6)); r++) if (!seen[r]) {
				for (unsigned t=0; t<32; t++) {
					assert(!sib1_1c_map(bw,(g << (width-1)) | (r << 5) | t,prbs,&tbs));
					invalid++;
				}
			}
		}
	}
	assert(valid + invalid == 49152);
	printf("PASS: %u valid, %u reserved, both slots verified, 1024 RV checks.\n",valid,invalid);
}
