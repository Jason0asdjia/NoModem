/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef TOWER_DL_H_
#define TOWER_DL_H_

/* The tower's downlink SRB1 build for the attach, before AS security: RRC DLInformationTransfer
 * (DL-DCCH, the mirror of the UE's UL version), plain PDCP, RLC AM (one unsegmented SDU + the
 * STATUS that ACKs the UE's polled SetupComplete) and the SF5 MAC multiplex. Pure, no radio. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* DL-DCCH DLInformationTransfer (UPER) carrying dedicatedInfoNAS. nas <= 255 octets. Returns the length or -ENOSPC/-EINVAL. */
int tower_rrc_dl_information_transfer(uint8_t transaction, const uint8_t *nas, size_t size,
				      uint8_t *out, size_t cap);

/* SRB1 DL PDCP data PDU, plain (before AS security): [SN (5-bit)] [rrc] [4-octet zero MAC-I],
 * mirroring the UE's UL. Returns size + 5 or -ENOSPC. */
int tower_pdcp_srb1_dl(uint8_t sn, const uint8_t *rrc, size_t size, uint8_t *out, size_t cap);

/* RLC AM data PDU, one complete unsegmented SDU (FI 00), poll optional. Returns size + 2 or
 * -ENOSPC/-EINVAL (sn > 1023 or size > 2043). */
int tower_rlc_amd(unsigned sn, bool poll, const uint8_t *sdu, size_t size, uint8_t *out, size_t cap);

/* One SF5 downlink MAC PDU of tbs_bytes carrying one RLC PDU on SRB1 (LCID 1), zero-padded.
 * Returns tbs_bytes or -ENOSPC. */
int tower_mac_dl_srb1(const uint8_t *rlc, size_t rlc_len, size_t tbs_bytes, uint8_t *out);
/* The bytes of such a PDU that are not padding: a smaller block may end there. */
static inline size_t tower_mac_dl_used(const uint8_t *mac) { return mac[1] & 0x80U ? 4U + ((mac[1] & 0x7fU) << 8 | mac[2]) : 3U + mac[1]; }

/* The two RRC messages alone (a reassembled SRB1 PDCP SDU without its SN octet and MAC-I): the NAS of an
 * RRCConnectionSetupComplete, of an ULInformationTransfer. Returns its length or -EBADMSG (also: over cap). */
int tower_rrc_setup_complete_nas(const uint8_t *rrc, size_t rrc_len, uint8_t *nas, size_t cap);
int tower_rrc_ul_information_nas(const uint8_t *rrc, size_t rrc_len, uint8_t *nas, size_t cap);

/* NB-IoT's (TS 36.331 6.7): DLInformationTransfer-NB, and the NAS of an uplink message of SRB1bis (no PDCP), setup: an
 * RRCConnectionSetupComplete-NB, else an ULInformationTransfer-NB. nas may be rrc. Returns the length or -errno. */
int tower_nb_dl_information(uint8_t transaction, const uint8_t *nas, size_t size, uint8_t *out, size_t cap);
int tower_nb_ul_nas(bool setup, const uint8_t *rrc, size_t rrc_len, uint8_t *nas, size_t cap);

/* The first SDU or control element of lcid in an uplink MAC PDU (subheaders, then payloads: 36.321 6.1.2), or the one after so many:
 * a STATUS and data of one bearer can share a block. Returns 0 or -EBADMSG. */
int tower_mac_ul_nth(const uint8_t *macpdu, size_t size, uint8_t lcid, unsigned after, const uint8_t **sdu, size_t *sdu_len);
static inline int tower_mac_ul_sdu(const uint8_t *macpdu, size_t size, uint8_t lcid, const uint8_t **sdu, size_t *sdu_len)
{
	return tower_mac_ul_nth(macpdu, size, lcid, 0, sdu, sdu_len);
}

/* What a decoded UL MAC PDU brings: TOWER_UL_POLL, its SRB1 AMD PDU has the poll bit (a STATUS is due);
 * TOWER_UL_MORE, a BSR says data is left, or the block is full without one (the UE sends no new SR for it: grant again); TOWER_UL_DATA, an SDU of
 * SRB1, SRB2 or the DRB (not only padding: the UE is active). */
enum { TOWER_UL_POLL = 1, TOWER_UL_MORE = 2, TOWER_UL_DATA = 4 };
unsigned tower_mac_ul_wants(const uint8_t *macpdu, size_t size);

#endif
