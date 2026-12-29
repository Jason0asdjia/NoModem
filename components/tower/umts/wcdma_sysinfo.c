/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See wcdma_sysinfo.h. Unaligned PER by hand, field by field in the order of the ASN.1 of 3GPP TS 25.331 clause 11.
 * A SEQUENCE starts with one bit per OPTIONAL or DEFAULT field; a number in a..b takes the bits of b - a and is
 * sent as value - a; a CHOICE or ENUMERATED is its index.
 * Type 5 describes what wcdma_dl.c sends (PICH, AICH, one S-CCPCH with paging and FACH): change both or neither,
 * and give type 5 a new value tag (mib()) with every change. */

#include "wcdma_sysinfo.h"
#include "turns.h"

#include <string.h>

/* ---- the values a phone judges the cell by --------------------------------------------------------------------- */
#define Q_QUALMIN        (UMTS_TURNS ? -24 : -18)   /* dB: pilot Ec/N0 needed to camp (25.304 5.2.3.1.2); by turns: the lowest */
#define Q_RXLEVMIN_DBM   (UMTS_TURNS ? -115 : -89)  /* dBm, odd: pilot level needed to camp. -89 is high on purpose, as the 4G cell's: a phone on
                                    the cable reads -70 to -80 dBm, one that hears only what leaks stays away. By turns: the lowest, that
                                    cell's board may reach the phone some 80 dB down */
#define MAX_UL_DBM       (UMTS_TURNS ? 0 : 20)    /* dBm: most a phone may send; it knocks louder and louder, only until it is answered */
#define T_BARRED         0       /* 0..7 = 10 s .. 1280 s until a phone looks again at a barred cell */
#define CPICH_TX_DBM     (UMTS_TURNS ? 34 : 40)   /* the pilot's power as the phone is told: its first power is lower by as much. By turns less, so that a shop
                                    phone does not drown our own */
#define UL_INTERFERENCE  (-70)  /* dBm; with CONSTANT_VALUE it sets a phone's first preamble power (25.331 8.5.7) */
#define CONSTANT_VALUE   (-10)   /* dB */
#define PERSISTENCE      1       /* 1..8: a phone may start an access with probability 2^-(N-1) (25.331 8.5.12) */

/* ---- schedule: a cycle of 32 frames = 16 BCH blocks; a block type's segments lie in consecutive blocks ------------- */
enum { MIB, SIB1, SIB3, SIB5, SIB7, SIB11, NSIB };
static const uint8_t sib_type[NSIB] = {0, 1, 3, 5, 7, 11};   /* SIB-Type */
static const uint8_t sib_rep[NSIB] = {4, 16, 16, 16, 16, 16};  /* repetition in blocks: master block every 8 frames */
/* First block = SIB_POS / 2; type 5 may grow to blocks 5, 6, 7. In a cell by turns (turns.h) the silences cover blocks 1 and 9, and while a message
 * comes 2, 3, 10 and 11, so to the phone that sends it: type 7 only. */
static const uint8_t sib_pos[NSIB] = {0, 13, 14, 5, 3, 15};

static uint8_t store[128];           /* the packed blocks one after the other, each starting on a byte: 102 used, 112 with the big blocks */
static uint8_t sib_at[NSIB];         /* where each starts in store */
static uint16_t sib_bits[NSIB];      /* its length in bits */

static uint8_t *wb;                  /* bit writer: first bit = bit 7 of wb[0] */
static int wpos;

static void put(unsigned v, int n)
{
	for (int i = n - 1; i >= 0; i--, wpos++)
		if ((v >> i) & 1U) wb[wpos >> 3] |= (uint8_t)(0x80U >> (wpos & 7));
}

/* ---- the blocks (25.331 10.2.48.8) ------------------------------------------------------------------------------- */

/* Type 1: core network values (the NAS octets are those of 24.008 10.5.1.12) and the phone's timers. */
static void sib1(const struct wcdma_sysinfo_cell *c)
{
	put(6, 3);                      /* ue-ConnTimersAndConstants and ue-IdleTimersAndConstants present, no extension */
	put(1, 3); put(c->lac, 16);     /* cn-CommonGSM-MAP-NAS-SysInfo: 2 octets = LAC */
	put(1, 2);                      /* cn-DomainSysInfoList: 2 entries */
	put(0, 1); put(0, 1);           /* cs-domain, gsm-MAP */
	put(1, 3); put(0, 8); put(0, 8);   /* 2 octets: T3212 = 0 (no periodic update), ATT = 0 (no IMSI attach) */
	put(1, 2);                      /* cn-DRX-CycleLengthCoeff 7: paging cycle 1.28 s */
	put(1, 1); put(0, 1);           /* ps-domain, gsm-MAP */
	put(1, 3); put(c->rac, 8); put(1, 8);   /* 2 octets: RAC, NMO = 1 (network mode of operation II) */
	put(1, 2);                      /* cn-DRX-CycleLengthCoeff 7 */
	put(0, 22);                     /* ue-ConnTimersAndConstants: all 22 fields at their defaults */
	put(10, 4); put(7, 3);          /* t-300 2000 ms, n-300 7: an answer that comes later than T300 is good too, until the last try is over */
	put(1, 4); put(0, 3);           /* t-312 1 s, n-312 1 */
}

/* Type 3: cell identity, the levels needed to camp, and who may use the cell. */
static void sib3(const struct wcdma_sysinfo_cell *c)
{
	put(0, 1);                      /* no extension */
	put(0, 1);                      /* sib4indicator: no type 4 */
	put(c->cell_id >> 12, 16); put(c->cell_id & 0xfffU, 12);
	put(0, 2);                      /* cellSelectReselectInfo: no mappingInfo, no HCS */
	put(0, 1); put(0, 1);           /* quality measure cpich-Ec-N0; q-HYST-2-S absent = q-Hyst-1 */
	put(0, 1); put(0, 4);           /* fdd; s-Intrasearch, s-Intersearch, s-SearchHCS, rat-List absent */
	put(Q_QUALMIN + 24, 5);
	put((Q_RXLEVMIN_DBM - 1) / 2 + 58, 6);   /* q-RxlevMin: dBm = 2 x value + 1 */
	put(2, 5);                      /* q-Hyst-l-S: 4 dB */
	put(1, 5);                      /* t-Reselection-S: 1 s */
	put(MAX_UL_DBM + 50, 7);        /* maxAllowedUL-TX-Power */
	put(1, 1);                      /* cellAccessRestriction: accessClassBarredList present */
	if (c->barred) {
		put(0, 1);                  /* cellBarred: barred */
		put(0, 1); put(T_BARRED, 3);   /* cells on the same frequency allowed; t-Barred */
	} else {
		put(1, 1);                  /* notBarred */
	}
	put(1, 1); put(1, 1);           /* not reserved for operator use; cellReservationExtension not reserved */
	put(c->barred ? 0 : 0xffdf, 16);  /* access classes 0..15; 10 (emergency calls) is always barred: nobody would answer */
}

/* TransportFormatSet of a common channel: one block size, `from`..1 blocks, convolutional code 1/2, CRC 16. big: and a second format, one block of 360 bits. */
static void tfs(unsigned tti, unsigned size, unsigned from, unsigned rm, unsigned list, unsigned big)
{
	put(1, 1);                      /* commonTransChTFS */
	put(tti, 3);                    /* tti10, tti20, .. */
	put(big, 5);                    /* 1 or 2 CommonDynamicTF-Info */
	put(0, 1); put(0, 2); put((size - 48) / 8, 5);   /* fdd, sizeType1: bits = 8 x value + 48 */
	put(1 - from, 5);               /* numberOfTbSizeList */
	for (unsigned k = from; k <= 1; k++) put(k, 2);  /* zero, one */
	put(list, 2);                   /* logicalChannelList: 0 allSizes, 1 configured. A phone ignores the block unless a RACH says 1, a FACH or PCH 0 (8.6.5.1) */
	if (big) put(0, 1), put(1, 2), put((360 - 312) / 16, 6), put(0, 5), put(1, 2), put(list, 2);   /* fdd, sizeType2: bits = 16 x value + 312; one */
	put(1, 2); put(0, 1);           /* convolutional, half */
	put(rm - 1, 8);                 /* rateMatchingAttribute */
	put(3, 3);                      /* crc16 */
}

/* Type 5: the common physical channels. One PRACH with its AICH, one S-CCPCH with paging and one FACH, the PICH. */
static void sib5(unsigned big)
{
	put(4, 3);                      /* primaryCCPCH-Info present; no cell broadcast, no extension */
	put(0, 1);                      /* sib6indicator: no type 6 */
	put(-6 + 10, 4);                /* pich-PowerOffset -6 dB: half the pilot's amplitude */
	put(0, 1); put(-6 + 22, 5);     /* fdd: aich-PowerOffset -6 dB, the same */
	put(0, 1); put(0, 1);           /* primaryCCPCH-Info: fdd, no transmit diversity (as the SCH says: a = -1) */

	put(0, 4);                      /* prach-SystemInformationList: 1 PRACH */
	put(0x1d, 5);                   /* TFS, TFCS, partitioning present; no scaling factors; AC to ASC mapping present */
	put(0, 1);                      /* prach-RACH-Info: fdd */
	put(1U << WCDMA_RACH_SIGNATURE, 16);   /* availableSignatures: one (signature 15 is the first bit), so that the cell knows it beforehand */
	put(1, 2);                      /* availableSF 64 */
	put(0, 4);                      /* preambleScramblingCodeWordNumber 0 */
	put(15, 4);                     /* puncturingLimit 1 */
	put(1U << WCDMA_RACH_SUBCHANNEL, 12);  /* availableSubChannelNumbers: one (11 is the first bit): a preamble can begin every 12th access slot = 16 ms */
	put(15 - 1, 5);                 /* transportChannelIdentity 15 */
	tfs(1, 168, 1, 150, 1, big);       /* RACH: 20 ms, one block of 168 bits */
	put(0, 1); put(0, 2); put(0, 3);   /* rach-TFCS: normalTFCI-Signalling, complete, ctfc2Bit */
	put(big, 10);                   /* 1 combination, or 2: TFCI = the block's size */
	put(1, 1); put(0, 2);           /* powerOffsetInformation present; ctfc 0 */
	put(1, 1);                      /* powerOffsetPp-m present */
	put(0, 1); put(0, 1); put(0, 1);   /* signalledGainFactors, no referenceTFC-ID, fdd */
	put(11, 4); put(15, 4);         /* gainFactorBetaC 11, gainFactorBetaD 15 */
	put(-1 + 5, 4);                 /* powerOffsetPp-m -1 dB: message against the last preamble */
	if (big) put(1, 1), put(1, 2), put(1, 1), put(0, 3), put(8, 4), put(15, 4), put(-1 + 5, 4);   /* the same for ctfc 1: twice the bits, so more power for the data part */
	put(0, 1); put(0, 3);           /* prach-Partitioning: fdd, 1 access service class */
	put(1, 1); put(0, 4); put(0, 4); put(15, 4);   /* ASC 0: the first of the available signatures, all available subchannels */
	put(0, 21);                     /* ac-To-ASC-MappingTable: 7 x class 0 */
	put(0, 1); put(0x1f, 5);        /* fdd: all five present */
	put(CPICH_TX_DBM + 10, 6);      /* primaryCPICH-TX-Power */
	put(CONSTANT_VALUE + 35, 5);    /* constantValue */
	/* powerRampStep 2 dB, by turns 1, preambleRetransMax 32: a cell by turns hears one place in ten and answers the knock after it: so a phone comes by that
	 * place in every ramp and is not much louder by then. */
	put((UMTS_TURNS ? 1 : 2) - 1, 3); put(32 - 1, 6);
	put(8 - 1, 5); put(3, 6); put(10, 6);   /* mmax 8, nb01Min 3, nb01Max 10 */
	put(WCDMA_CODE_AICH, 8); put(0, 1); put(WCDMA_AICH_TIMING, 1);   /* aich-Info: code, no STTD, timing 1: the answer 12800 chips after the preamble's start */

	put(0, 4);                      /* sCCPCH-SystemInformationList: 1 S-CCPCH */
	put(7, 3);                      /* tfcs, fach-PCH-InformationList, pich-Info present */
	put(0, 1); put(0, 3);           /* secondaryCCPCH-Info: fdd; no dummy2, no secondary scrambling code, timingOffset 0 */
	put(0, 1); put(0, 1);           /* dummy1 mayBeUsed, no STTD */
	put(4, 3); put(WCDMA_CODE_SCCPCH, 6);   /* sf-AndCodeNumber: sf64 */
	put(0, 1); put(1, 1); put(1, 1);   /* no pilot symbols, TFCI, flexible positions */
	put(0, 1); put(0, 2); put(big, 3);   /* tfcs: normalTFCI-Signalling, complete, ctfc2Bit or ctfc4Bit */
	put(3 + big, 10);               /* 4 combinations: ctfc = paging blocks + 2 x FACH format (none, 168, 360); 360 and paging together do not fit */
	for (unsigned k = 0; k < 4 + big; k++) put(k, big ? 5 : 3);   /* each: no power offset, ctfc k */
	put(1, 3);                      /* fach-PCH-InformationList: 2, paging first (10.3.6.72 note 2) */
	tfs(0, 240, 0, 230, 0, 0); put(12 - 1, 5); put(0, 1);   /* PCH: 10 ms, 0 or 1 block of 240; channel 12; no CTCH */
	tfs(0, 168, 0, 220, 0, big); put(13 - 1, 5); put(0, 1);   /* FACH: 10 ms, 0 or 1 block of 168; channel 13; no CTCH */
	put(0, 1); put(WCDMA_CODE_PICH, 8); put(0, 2); put(0, 1);   /* pich-Info: fdd, code, 18 indicators a frame, no STTD */
}

/* Type 7: the fast-changing access values; it has no value tag, phones read it again when it expires. */
static void sib7(void)
{
	put(2, 3);                      /* no type 6 list; expirationTimeFactor present; no extension */
	put(0, 1); put(UL_INTERFERENCE + 110, 6);   /* fdd: ul-Interference */
	put(0, 4); put(PERSISTENCE - 1, 3);   /* prach-Information-SIB5-List: 1 dynamicPersistenceLevel */
	put(8 - 1, 3);                  /* expirationTimeFactor 8, the longest: valid for 2^8 x 32 frames = 82 s. The values never change */
}

/* Type 11: what to measure. No neighbours; the list holds the cell itself. */
static void sib11(const struct wcdma_sysinfo_cell *c)
{
	put(0, 2);                      /* no fach-MeasurementOccasionInfo, no extension */
	put(0, 1);                      /* sib12indicator: no type 12 */
	put(0, 2);                      /* measurementControlSysInfo: no traffic volume, no dummy */
	put(0, 1); put(0, 1);           /* hcs-not-used; no inter-RAT measurements */
	put(1, 1); put(2, 2);           /* quality measure cpich-Ec-N0 (as type 3): intra-frequency present, inter- absent */
	put(0x18, 6);                   /* identity 1 (default); cell list and quantity present; nothing for RACH or DCH */
	put(0, 1); put(0, 5);           /* no cells to remove; newIntraFreqCellList: 1 */
	put(1, 1); put(0, 5);           /* intraFreqCellID 0 */
	put(0, 3);                      /* cellInfo: offset 0 (default), no time difference, no reselection values */
	put(0, 1); put(2, 2);           /* fdd: primaryCPICH-Info present, no power */
	put(c->psc, 9);
	put(0, 1); put(0, 1);           /* readSFN-Indicator false, no transmit diversity */
	put(0, 1); put(0, 1); put(0, 2);   /* intraFreqMeasQuantity: no filter (default), fdd, cpich-Ec-N0 */
}

static unsigned segments(unsigned bits) { return bits <= 226 ? 1 : (bits + 221) / 222; }

/* Master block: network, and where each block lies. Packed last: it states the segment counts. */
static void mib(const struct wcdma_sysinfo_cell *c)
{
	put(0, 1);                      /* no extension */
	put((3 - c->barred + 2U * c->turn) & 7U, 3);   /* mib-ValueTag 3 or 4, two more each turn; they go round after 8 */
	put(0, 2);                      /* plmn-Type gsm-MAP */
	put(c->mcc / 100U % 10, 4); put(c->mcc / 10U % 10, 4); put(c->mcc % 10U, 4);
	put(c->mnc_digits == 3, 1);     /* mnc: 2 or 3 digits */
	if (c->mnc_digits == 3) put(c->mnc / 100U % 10, 4);
	put(c->mnc / 10U % 10, 4); put(c->mnc % 10U, 4);
	put(NSIB - 2, 5);               /* sibSb-ReferenceList: one entry per block */
	for (int i = SIB1; i < NSIB; i++) {
		const unsigned n = segments(sib_bits[i]);
		put(sib_type[i] - 1U, 5);   /* sibSb-Type: sysInfoType1, 3, 5, 7, 11 */
		if (i == SIB1) put((1U + c->turn) & 255U, 8);   /* PLMN-ValueTag 2, one more each turn */
		else if (i == SIB3) put((c->barred ? 0 : 1) + 2 * UMTS_TURNS, 2);   /* CellValueTag 1 or 2; by turns 3 or 4 */
		else if (i != SIB7) put(i == SIB5 ? 2 : 0, 2);   /* CellValueTag 1, type 5: 3; type 7 has none */
		put(n > 1, 1); put(0, 1);   /* segCount unless 1; no sib-PosOffsetInfo: consecutive blocks */
		if (n > 1) put(n - 1, 4);
		put(3, 4); put(sib_pos[i], 4);   /* sib-Pos: rep32, position / 2 */
	}
}

void wcdma_sysinfo_init(const struct wcdma_sysinfo_cell *c)
{
	static const uint8_t order[NSIB] = {SIB1, SIB3, SIB5, SIB7, SIB11, MIB};
	memset(store, 0, sizeof store);
	wb = store;
	wpos = 0;
	for (int k = 0; k < NSIB; k++) {
		const int i = order[k], at = (wpos + 7) / 8;
		wpos = at * 8;
		if (i == SIB1) sib1(c);
		else if (i == SIB3) sib3(c);
		else if (i == SIB5) sib5(c->big);
		else if (i == SIB7) sib7();
		else if (i == SIB11) sib11(c);
		else mib(c);
		sib_at[i] = (uint8_t)at;
		sib_bits[i] = (uint16_t)(wpos - at * 8);
	}
}

/* SYSTEM INFORMATION on the BCH (25.331 10.2.48, 8.1.1.1.3): sfn-Prime, then one segment, one whole block or nothing. */
void wcdma_bch_block(unsigned sfn, uint8_t out[31])
{
	memset(out, 0, 31);
	wb = out;
	wpos = 0;
	put(sfn / 2 & 2047U, 11);       /* sfn-Prime */
	for (int i = 0; i < NSIB; i++) {
		const unsigned n = sib_bits[i], segs = segments(n), seg = sfn / 2 % sib_rep[i] - sib_pos[i];
		unsigned take = 222;        /* a segment's data; unsigned seg: blocks before sib_pos are far above segs */
		if (seg >= segs) continue;
		if (segs == 1) {
			take = n;
			if (n <= 214) { put(7, 4); put(0, 4); put(sib_type[i], 5); put(n - 1, 8); }   /* completeSIB-List of 1 */
			else { put(9, 4); put(sib_type[i], 5); }                /* completeSIB: 226 bits, the rest stays 0 */
		} else if (seg == 0) {
			put(1, 4); put(sib_type[i], 5); put(segs - 1, 4);       /* firstSegment with seg-Count */
		} else if (seg < segs - 1) {
			put(2, 4); put(sib_type[i], 5); put(seg - 1, 4);        /* subsequentSegment with segmentIndex */
		} else {
			take = n - 222 * seg;
			if (take <= 214) { put(3, 4); put(sib_type[i], 5); put(seg - 1, 4); put(take - 1, 8); }   /* lastSegmentShort */
			else { put(10, 4); put(sib_type[i], 5); put(seg - 1, 4); }   /* lastSegment: 222 bits, the rest stays 0 */
		}
		for (unsigned k = 222 * seg, end = k + take; k < end; k++)
			put((unsigned)store[sib_at[i] + (k >> 3)] >> (7U - (k & 7U)), 1);
		if (UMTS_TURNS && i == MIB && wpos <= TURNS_MARK_AT) { wpos = TURNS_MARK_AT; put(TURNS_MARK, 12); put(TURNS_LOG2, 4); }   /* in the padding: silent by turns */
		return;
	}                               /* nothing scheduled: noSegment = 0, and padding 0 (12.1.3) */
}
