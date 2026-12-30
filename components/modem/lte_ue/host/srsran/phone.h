/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef PHONE_H_
#define PHONE_H_
#include <stdbool.h>
#include <stdint.h>
int phone_cell(int nprb, int pci, int phich);	/* two ports, normal cyclic prefix; PHICH: 0 to 3: 1/6, 1/2, 1, 2 */
int phone_phich(const float _Complex *iq, int count, int lead, int sf, int rb, int dmrs);	/* 10 MHz: 1 ACK, 0 NACK, or -errno */
/* The block for rnti in a subframe, its bytes in out: the length, or -errno. format: 0: no grant found. */
int phone_block(int nprb, const float _Complex *iq, int count, int lead, int sf, int tm, unsigned rnti, uint8_t *out, int cap, int *format, int *mcs);
/* The uplink, all 14 symbols of a subframe of nprb blocks in grid, one after the other: what the cell's SIB2 says of pilots and sounding (srs: esp_sdr_sib2_rach's);
 * a PUSCH, its MAC PDU of size bytes, with a HARQ-ACK if ack; a PUCCH of format 1 (a request) or 1a (an ACK). 0, or -errno. */
struct phone_ul { int nprb, pci, sf, group_hopping, sequence_hopping, group, shift, srs, srs_ack; };
int phone_block_size(int prbs, int mcs);
int phone_pusch(const struct phone_ul *u, unsigned rnti, int rb, int prbs, int mcs, int rv, int dmrs, bool ack, const uint8_t *mac, int size, float _Complex *grid);
int phone_pucch(const struct phone_ul *u, unsigned resource, bool ack, float _Complex *grid);
#endif
