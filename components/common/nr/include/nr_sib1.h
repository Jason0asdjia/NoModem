/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What a phone needs of 5G's SIB1 (38.331). Values as numbers of the message unless a unit is named. */
#ifndef NR_SIB1_H_
#define NR_SIB1_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct nr_bwp { int prb, prbs, scs; };		/* first block and width in the carrier's grid; scs: 0 = 15 kHz */
struct nr_time { uint8_t k, type_b, symbol, symbols; };	/* K0 or K2 */
struct nr_net { int mcc, mnc, mnc_digits; uint32_t tac; bool reserved; };	/* reserved: for the operator's own use */
enum { NR_NETS = 6 };
struct nr_sib1 {
	int mcc, mnc, mnc_digits;		/* the first network, or the one the phone has chosen: nr_sib1_choose() */
	uint32_t tac;
	bool reserved;
	struct nr_net net[NR_NETS];
	int networks;				/* how many it lists */
	bool other;				/* reserved for other use: no phone may come */
	int ssb_dbm;				/* power: of a tone of the SSB; */
	int preamble_dbm, msg3_db, grant_dbm, answer_dbm;	/* that wanted at the cell: preambles; Msg3 so much louder; a block of any other order; answers */
	int ramp_db, tries, most_dbm;		/* each preamble louder than the one before, how many; no phone may send with more */
	int point_a, carrier, carrier_prbs;	/* down: point A in blocks below the SSB's block; the carrier's offset, width */
	struct nr_bwp down, up;
	struct nr_time pdsch[16], pusch[16];
	int npdsch, npusch;
	bool ra_coreset0;			/* random access on CORESET 0 */
	uint32_t up_arfcn;			/* point A of the uplink, x 5 kHz */
	int up_carrier, up_prbs;
	int prach_index, prach_start, prach_zone, prach_root, preambles;
	int ra_window_slots, contention_sf;
	int pucch_set, pucch_hopping, pucch_hopping_id;
	int page_cycle, page_offset, page_frames;	/* paging: frames; of them so many are for paging */
	bool transform_precoding;		/* Msg3 as DFT-s-OFDM */
};
/* The BCCH-DL-SCH message choice (38.331): c1, systemInformationBlockType1. */
static inline bool nr_sib1_message(const uint8_t *data, size_t bytes) { return bytes && (data[0] >> 6) == 1; }
/* 0, or -1: not a SIB1, or a part that is not read is in the way. In nr_l3 (nr_rrc.c). */
int nr_sib1_parse(const uint8_t *data, size_t bytes, struct nr_sib1 *s);
void nr_sib1_choose(struct nr_sib1 *s, int i);	/* network i of the list is the one meant from now on */
#endif
