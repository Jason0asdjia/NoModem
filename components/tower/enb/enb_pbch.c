/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* eNB PBCH (MIB) encoder, the exact inverse of MIB_DECODE in common/lte_phy/dl_rar.c:
 *   24-bit MIB -> CRC16 masked by the port count -> 40-bit block ->
 *   tail-biting K=7 conv code (0133/0171/0165) -> 120 coded bits ->
 *   rate-match to 480 (4 circular reps, enb_code.h) -> scramble (PCI seed,
 *   segment sfn%4) -> 240 QPSK (I,Q). The decoder sums the 4 reps per frame, so one
 *   frame is independently decodable; the segment carries the SFN's 2 LSBs. */
#include "enb_pbch.h"

#include "enb_code.h"
#include "srsran.h"

#ifndef M_SQRT1_2
#define M_SQRT1_2 0.70710678118654752440
#endif

/* nprb -> the MIB 3-bit bandwidth field (inverse of the decoder's bw[6] table). -1 if unsupported. */
static int nprb_to_bw(int nprb)
{
	static const int bw[6] = {6, 15, 25, 50, 75, 100};
	for (int i = 0; i < 6; i++)
		if (bw[i] == nprb) return i;
	return -1;
}

int enb_pbch_qpsk(const struct enb_mib *mib, uint32_t pci, int sfn, float *out)
{
	int bw = nprb_to_bw(mib->nprb);
	unsigned qmask;
	switch (mib->ports) {
	case 1: qmask = 0x0000u; break;
	case 2: qmask = 0xFFFFu; break;
	case 4: qmask = 0x5555u; break;
	default: return -1;
	}
	if (bw < 0 || mib->phich_res < 0 || mib->phich_res > 3 || mib->phich_ext < 0 ||
	    mib->phich_ext > 1 || sfn < 0 || sfn > 1023)
		return -1;

	/* 1. 24-bit MIB word v, MSB-first into bits[0..23]; low 10 bits (incl. SFN LSBs) stay 0. */
	unsigned v = 0;
	v |= ((unsigned)bw & 7U) << 21;
	v |= ((unsigned)mib->phich_ext & 1U) << 20;
	v |= ((unsigned)mib->phich_res & 3U) << 18;
	v |= (((unsigned)sfn >> 2) & 0xFFU) << 10;
	uint8_t bits[40];
	for (int i = 0; i < 24; i++)
		bits[i] = (v >> (23 - i)) & 1U;

	/* 2. CRC16 over the 24 bits, XOR the port mask, append MSB-first -> 40-bit block. */
	unsigned crc = enb_crc(bits, 24, ENB_CRC16) ^ qmask;
	for (int i = 0; i < 16; i++)
		bits[24 + i] = (crc >> (15 - i)) & 1U;

	/* 3. Tail-biting conv encode -> 120 coded bits.
	 * 4. Rate-match: the frame is 4 circular copies of them. */
	uint8_t w[120];
	enb_conv(bits, 40, w);

	/* 5. Scramble: gen_f with value M_SQRT1_2 writes seq[e]*M_SQRT1_2 (seq = 1-2*chip).
	 *    Advance to segment sfn%4 (each call overwrites `out`). */
	srsran_sequence_state_t st;
	srsran_sequence_state_init(&st, pci);
	for (int s = 0; s <= sfn % 4; s++)
		srsran_sequence_state_gen_f(&st, (float)M_SQRT1_2, out, 480);

	/* 6. QPSK: a data bit of 1 flips the scrambled symbol. out[2k]=I, out[2k+1]=Q. */
	for (int e = 0; e < 480; e++)
		if (w[e % 120])
			out[e] = -out[e];

	return 0;
}
