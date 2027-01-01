/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* `prio on`: the cell reselection priorities a cell broadcasts (TS 36.331 6.3.1), 0 to 7: SIB3 its own, SIB5 other 4G
 * frequencies, SIB6 3G, SIB7 2G. SIB1 tells which message carries them, and when; a message is a list of SIBs in UPER. */
#include <errno.h>

#include "lte_phy_internal.h"
#include "scan.h"
#include "sdr_os.h"

#define P sdr_console_printf

/* An open type (X.691 11.2): a length in octets, then that many octets. Skipped. */
static int skip_open_type(struct rrc_bits *in)
{
	size_t bytes = rrc_read(in, 8);
	if (bytes & 0x80) {
		if (bytes & 0x40) return -ENOTSUP; /* fragments of 16 K: no broadcast message is that long */
		bytes = (bytes & 0x3f) << 8 | rrc_read(in, 8);
	}
	if (in->truncated || bytes * 8 > in->bits - in->pos) {
		in->truncated = true;
		return -EBADMSG;
	}
	in->pos += bytes * 8;
	return 0;
}

/* The additions of an extensible SEQUENCE whose extension bit is set (X.691 19.7-19.9): they follow its own fields
 * as a count, a presence bitmap and one open type each. Real cells send them in SIB2, SIB3, SIB5... Skipped. */
static int skip_additions(struct rrc_bits *in)
{
	if (rrc_read(in, 1)) return -ENOTSUP; /* more than 64 additions */
	const unsigned n = rrc_read(in, 6) + 1;
	unsigned present = 0;
	for (unsigned i = 0; i < n; i++) present += rrc_read(in, 1);
	for (; present > 0; present--) {
		const int rc = skip_open_type(in);
		if (rc != 0) return rc;
	}
	return in->truncated ? -EBADMSG : 0;
}

/* The bodies: *in after the SIB's entry key, left past the SIB. *prio: 1 + the highest cellReselectionPriority, 0: none. */
static void read_priority(struct rrc_bits *in, unsigned *prio)
{
	const unsigned p = rrc_read(in, 3) + 1;
	if (p > *prio) *prio = p;
}

/* SIB2 has no priority, but SIB3 often follows it in the same message. */
static int sib2_body(struct rrc_bits *in)
{
	int rc;
	const bool ext = rrc_read(in, 1);
	const unsigned fields = rrc_read(in, 2);
	if (fields & 2) {
		const unsigned barring = rrc_read(in, 2);
		(void)rrc_read(in, 1); /* ac-BarringForEmergency */
		if (barring & 2) (void)rrc_read(in, 12);
		if (barring & 1) (void)rrc_read(in, 12);
	}
	const bool radio_ext = rrc_read(in, 1); /* RadioResourceConfigCommonSIB extension flag. */
	const bool rach_ext = rrc_read(in, 1); /* RACH-ConfigCommon extensions. */
	const bool group_a = rrc_read(in, 1);
	(void)rrc_read(in, 4); /* numberOfRA-Preambles */
	if (group_a) {
		const bool group_ext = rrc_read(in, 1);
		(void)rrc_read(in, 9); /* sizeOfRA-PreamblesGroupA, messageSizeGroupA and messagePowerOffsetGroupB. */
		if (group_ext && (rc = skip_additions(in)) != 0) return rc;
	}
	(void)rrc_read(in, 19); /* power ramping, preambleTransMax, ra-ResponseWindowSize, contention timer, maxHARQ-Msg3Tx */
	if (rach_ext && (rc = skip_additions(in)) != 0) return rc;
	(void)rrc_read(in, 7); /* BCCH modification period and paging configuration. */
	(void)rrc_read(in, 28); /* PRACH */
	(void)rrc_read(in, 30); /* PDSCH and PUSCH configuration. */
	(void)rrc_read(in, 23); /* PUCCH */
	if (rrc_read(in, 1)) (void)rrc_read(in, 9); /* SRS setup: srs-MaxUpPts's bit, bandwidth and subframe configuration, ackNackSRS */
	(void)rrc_read(in, 30); /* Common uplink power control, UL-CyclicPrefixLength. */
	if (radio_ext && (rc = skip_additions(in)) != 0) return rc;
	const bool timers_ext = rrc_read(in, 1);
	(void)rrc_read(in, 18); /* ue-TimersAndConstants: t300, t301, t310, n310, t311, n311 */
	if (timers_ext && (rc = skip_additions(in)) != 0) return rc;
	const unsigned fopt = rrc_read(in, 2); /* freqInfo optional bitmap */
	if (fopt & 2) (void)rrc_read(in, 16); /* ul-CarrierFreq (0..65535) */
	if (fopt & 1) (void)rrc_read(in, 3); /* ul-Bandwidth ENUM(0..5) */
	(void)rrc_read(in, 5); /* additionalSpectrumEmission (1..32) */
	if (fields & 1) { /* mbsfn-SubframeConfigList: 1..8 MBSFN-SubframeConfig (no extension marker) */
		for (unsigned m = rrc_read(in, 3) + 1; m > 0; m--) {
			(void)rrc_read(in, 6); /* radioframeAllocationPeriod, -Offset */
			(void)rrc_read(in, rrc_read(in, 1) ? 24 : 6); /* subframeAllocation: fourFrames or oneFrame */
		}
	}
	(void)rrc_read(in, 3); /* timeAlignmentTimerCommon */
	return ext ? skip_additions(in) : 0;
}

static int sib3_body(struct rrc_bits *in, unsigned *prio)
{
	const bool ext = rrc_read(in, 1) != 0; /* SIB3's own extension bit (the SEQUENCE has ...) */
	/* cellReselectionInfoCommon: non-extensible SEQUENCE whose optional bitmap (speedStateReselectionPars)
	 * comes before q-Hyst in UPER. */
	const bool speed = rrc_read(in, 1); /* speedStateReselectionPars, OPTIONAL */
	(void)rrc_read(in, 4); /* q-Hyst ENUMERATED(0..15) */
	if (speed) (void)rrc_read(in, 18); /* t-Evaluation, t-HystNormal, n-CellChangeMedium, -High, q-HystSF */
	/* cellReselectionServingFreqInfo: optional bitmap (s-NonIntraSearch) before the components. */
	const bool s_non_intra = rrc_read(in, 1);
	if (s_non_intra) (void)rrc_read(in, 5); /* s-NonIntraSearch ReselectionThreshold */
	(void)rrc_read(in, 5); /* threshServingLow */
	read_priority(in, prio);
	/* intraFreqCellReselectionInfo: the optional bitmap (p-Max, s-IntraSearch, allowedMeasBandwidth,
	 * t-ReselectionEUTRA-SF) comes first, then the components; it has no extension marker. */
	const unsigned opt = rrc_read(in, 4);
	(void)rrc_read(in, 6); /* q-RxLevMin(-70..-22) */
	if (opt & 8) (void)rrc_read(in, 6); /* p-Max(-30..33) */
	if (opt & 4) (void)rrc_read(in, 5); /* s-IntraSearch(0..31) */
	if (opt & 2) (void)rrc_read(in, 3); /* allowedMeasBandwidth ENUM(0..5) */
	(void)rrc_read(in, 6); /* presenceAntennaPort1, neighCellConfig, t-ReselectionEUTRA(0..7) */
	if (opt & 1) (void)rrc_read(in, 4); /* t-ReselectionEUTRA-SF: sf-Medium+sf-High, 2 bits each */
	return ext ? skip_additions(in) : 0;
}

static void skip_cell_range(struct rrc_bits *in) /* PhysCellIdRange (not extensible) */
{
	const bool range = rrc_read(in, 1);
	(void)rrc_read(in, 9); /* start */
	if (range) (void)rrc_read(in, 4); /* range ENUM(0..15) */
}

/* SIB4 has no priority either; SIB5 may follow it. */
static int sib4_body(struct rrc_bits *in)
{
	const bool ext = rrc_read(in, 1);
	const unsigned opt = rrc_read(in, 3); /* intraFreqNeighCellList, intraFreqBlackCellList, csg-PhysCellIdRange */
	for (unsigned n = opt & 4 ? rrc_read(in, 4) + 1 : 0; n > 0; n--) { /* unlike SIB5's, its entries are extensible */
		const bool cell_ext = rrc_read(in, 1);
		(void)rrc_read(in, 14); /* physCellId, q-OffsetCell */
		const int rc = cell_ext ? skip_additions(in) : 0;
		if (rc != 0) return rc;
	}
	for (unsigned n = opt & 2 ? rrc_read(in, 4) + 1 : 0; n > 0; n--) skip_cell_range(in);
	if (opt & 1) skip_cell_range(in);
	return ext ? skip_additions(in) : 0;
}

static int sib5_body(struct rrc_bits *in, unsigned *prio)
{
	const bool ext = rrc_read(in, 1); /* SIB5's own ext marker */
	for (unsigned count = rrc_read(in, 3) + 1; count > 0; count--) { /* InterFreqCarrierFreqList: 1..8 */
		const bool carrier_ext = rrc_read(in, 1); /* InterFreqCarrierFreqInfo ext marker */
		unsigned opt = rrc_read(in, 6); /* optional bitmap: p-Max, t-ReselectionEUTRA-SF,
						    cellReselectionPriority, q-OffsetFreq,
						    interFreqNeighCellList, interFreqBlackCellList */
		(void)rrc_read(in, 16); /* dl-CarrierFreq ARFCN(0..65535) */
		(void)rrc_read(in, 6); /* q-RxLevMin INTEGER(-70..-22) */
		if (opt & 0x20) (void)rrc_read(in, 6); /* p-Max(-30..33) */
		(void)rrc_read(in, 3); /* t-ReselectionEUTRA(0..7) */
		if (opt & 0x10) (void)rrc_read(in, 4); /* t-ReselectionEUTRA-SF: sf-Medium+sf-High, 2 bits each */
		(void)rrc_read(in, 14); /* threshX-High, threshX-Low, allowedMeasBandwidth, presenceAntennaPort1 */
		if (opt & 0x08) read_priority(in, prio);
		(void)rrc_read(in, 2); /* neighCellConfig BIT STRING(2) */
		if (opt & 0x04) (void)rrc_read(in, 5); /* q-OffsetFreq ENUM(0..30) */
		if (opt & 0x02) /* InterFreqNeighCellList: 1..16 entries of (physCellId 9, q-OffsetCell 5) */
			for (unsigned n = rrc_read(in, 4) + 1; n > 0; n--) (void)rrc_read(in, 14);
		if (opt & 0x01) /* InterFreqBlackCellList: 1..16 */
			for (unsigned n = rrc_read(in, 4) + 1; n > 0; n--) skip_cell_range(in);
		const int rc = carrier_ext ? skip_additions(in) : 0;
		if (rc != 0) return rc;
	}
	return ext ? skip_additions(in) : 0;
}

static int sib6_body(struct rrc_bits *in, unsigned *prio)
{
	const bool ext = rrc_read(in, 1); /* SIB6's own ext marker */
	unsigned opt = rrc_read(in, 3); /* optional bitmap: carrierFreqListUTRA-FDD,
					    carrierFreqListUTRA-TDD, t-ReselectionUTRA-SF */
	for (unsigned list = 4; list >= 2; list /= 2) { /* FDD, then TDD: 1..16 entries */
		for (unsigned count = opt & list ? rrc_read(in, 4) + 1 : 0; count > 0; count--) {
			const bool carrier_ext = rrc_read(in, 1); /* CarrierFreqUTRA-FDD, -TDD ext marker */
			const bool has_prio = rrc_read(in, 1); /* optional bitmap: cellReselectionPriority */
			(void)rrc_read(in, 14); /* carrierFreq ARFCN(0..16383) */
			if (has_prio) read_priority(in, prio);
			(void)rrc_read(in, 23); /* threshX-High, threshX-Low, q-RxLevMin(-60..-13), p-MaxUTRA(-50..33) */
			if (list == 4) (void)rrc_read(in, 5); /* q-QualMin(-24..0) */
			const int rc = carrier_ext ? skip_additions(in) : 0;
			if (rc != 0) return rc;
		}
	}
	(void)rrc_read(in, opt & 1 ? 7 : 3); /* t-ReselectionUTRA, t-ReselectionUTRA-SF */
	return ext ? skip_additions(in) : 0;
}

static int sib7_body(struct rrc_bits *in, unsigned *prio)
{
	const bool ext = rrc_read(in, 1); /* SIB7's own ext marker */
	unsigned opt = rrc_read(in, 2); /* optional bitmap: t-ReselectionGERAN-SF, carrierFreqsInfoList */
	(void)rrc_read(in, opt & 2 ? 7 : 3); /* t-ReselectionGERAN(0..7), t-ReselectionGERAN-SF */
	for (unsigned count = opt & 1 ? rrc_read(in, 4) + 1 : 0; count > 0; count--) { /* carrierFreqsInfoList: 1..16 */
		const bool carrier_ext = rrc_read(in, 1); /* CarrierFreqsInfoGERAN ext marker */
		(void)rrc_read(in, 11); /* startingARFCN(0..1023), bandIndicator ENUM(0..1) */
		unsigned following = rrc_read(in, 2); /* followingARFCNs CHOICE(0..2) */
		if (following == 0) /* explicitListOfARFCNs: 0..31 entries */
			for (unsigned n = rrc_read(in, 5); n > 0; n--) (void)rrc_read(in, 10);
		else if (following == 1) /* equallySpacedARFCNs: arfcn-Spacing(1..8), numberOfFollowingARFCNs(0..31) */
			(void)rrc_read(in, 8);
		else /* variableBitMapOfARFCNs: OCTET STRING(1..16) */
			for (unsigned n = rrc_read(in, 4) + 1; n > 0; n--) (void)rrc_read(in, 8);
		unsigned aopt = rrc_read(in, 2); /* commonInfo optional bitmap: prio, p-MaxGERAN */
		if (aopt & 0x02) read_priority(in, prio);
		(void)rrc_read(in, 14); /* ncc-Permitted BIT STRING(8), q-RxLevMin(0..45) */
		if (aopt & 0x01) (void)rrc_read(in, 6); /* p-MaxGERAN(0..39) */
		(void)rrc_read(in, 10); /* threshX-High, threshX-Low */
		const int rc = carrier_ext ? skip_additions(in) : 0;
		if (rc != 0) return rc;
	}
	return ext ? skip_additions(in) : 0;
}

/* The priorities of one SystemInformation message into prio (as struct cell's). The SIBs it read, a bit each, up to
 * the first one that cannot be walked; -ENOMSG: another message. */
static int si_message(const uint8_t *si, size_t size, uint8_t prio[4])
{
	struct rrc_bits in = {.bytes = si, .bits = size * 8};
	if (rrc_read(&in, 3) != 0) return -ENOMSG; /* SystemInformation-r8. */
	(void)rrc_read(&in, 1); /* nonCriticalExtension of the r8 IEs, OPTIONAL */
	int seen = 0;
	for (unsigned n = rrc_read(&in, 5) + 1; n > 0; n--) { /* sib-TypeAndInfo: SEQUENCE OF 1..32 */
		if (rrc_read(&in, 1)) { /* SIB12 and later: an index (0..63), then an open type */
			if (rrc_read(&in, 1)) break;
			(void)rrc_read(&in, 6);
			if (skip_open_type(&in) != 0) break;
			continue;
		}
		const unsigned key = rrc_read(&in, 4); /* 0 sib2, 1 sib3, 2 sib4, 3 sib5, 4 sib6, 5 sib7, ... */
		unsigned p = 0;
		const int rc = key == 0 ? sib2_body(&in) : key == 1 ? sib3_body(&in, &p) : key == 2 ? sib4_body(&in) :
			       key == 3 ? sib5_body(&in, &p) : key == 4 ? sib6_body(&in, &p) :
			       key == 5 ? sib7_body(&in, &p) : -ENOTSUP; /* a SIB without a reader here: cannot skip it */
		if (rc != 0 || in.truncated) break;
		seen |= 1 << (key + 2);
		if (key == 1 || key >= 3) prio[key == 1 ? 0 : key - 2] = (uint8_t)p;
	}
	return seen;
}

struct si_schedule {
	unsigned window;	/* ms */
	struct {
		unsigned period, wanted, tries;	/* ms; its SIBs 3, 5, 6 and 7 not read yet, a bit each */
	} msg[32];
};

/* SIB1's schedulingInfoList: each entry is a message with its own period. false: cannot be read. */
static bool si_schedule_read(const uint8_t *sib1, int size, const struct sib1_info *si, struct si_schedule *s)
{
	static const uint8_t windows[8] = {1, 2, 5, 10, 15, 20, 40};
	struct rrc_bits in = {.bytes = sib1, .bits = (size_t)size * 8, .pos = (size_t)si->schedule_at};
	*s = (struct si_schedule){0};
	const unsigned n = rrc_read(&in, 5) + 1;
	for (unsigned k = 0; k < n; k++) {
		const unsigned period = rrc_read(&in, 3);
		for (unsigned left = rrc_read(&in, 5); left > 0; left--) {
			const bool ext = rrc_read(&in, 1); /* SIB19 and newer: a normally small number */
			if (ext && rrc_read(&in, 1)) return false;
			const unsigned sib = rrc_read(&in, ext ? 6 : 4) + 3;
			if (!ext && period <= 6 && (sib == 3 || (sib >= 5 && sib <= 7))) s->msg[k].wanted |= 1U << sib;
		}
		s->msg[k].period = 80U << period;
	}
	if (si->tdd) (void)rrc_read(&in, 7);
	s->window = windows[rrc_read(&in, 3)];
	return !in.truncated && s->window != 0;
}

enum { si_tries = 40, si_limit_ms = 10000, si_busy_ms = 100 }; /* si_busy_ms: a try, with time to spare */

/* The next try from ms `now` on (ms 0: where frame sfn starts): its ms and message *k; 0: nothing left to read. */
static uint32_t si_next(struct si_schedule *s, unsigned sfn, uint32_t now, unsigned *k)
{
	uint32_t at[32], first = 0;
	for (unsigned i = 0; i < 32; i++) {
		at[i] = 0;
		while (s->msg[i].wanted && s->msg[i].tries < si_tries) {
			/* Message i's window starts i windows into its period, counted from SFN 0 (36.331 5.2.3); where in
			 * the window it is sent is open, so each try takes the next subframe. */
			const unsigned period = s->msg[i].period, want = i * s->window + s->msg[i].tries % s->window;
			at[i] = now + (want % period + period - (sfn * 10U + now) % period) % period;
			if ((sfn * 10U + at[i]) % 20U != 5U) break; /* there is SIB1 */
			s->msg[i].tries++;
			at[i] = 0;
		}
		if (at[i] && (!first || at[i] < first)) first = at[i], *k = i;
	}
	/* One that cannot be read must not keep the radio from another that comes right after it. */
	for (unsigned i = 0; i < 32; i++)
		if (at[i] && at[i] < first + si_busy_ms && s->msg[i].tries < s->msg[*k].tries) *k = i;
	return first ? at[*k] : 0;
}

bool si_prio_read(struct cell *c, const uint8_t *sib1, int size, const struct scan_clock *clock)
{
	struct si_schedule s;
	if (!si_schedule_read(sib1, size, &c->si, &s)) return false;
	const uint64_t start = sdr_cycles64();
	for (;;) {
		unsigned k = 0;
		const uint32_t at = si_next(&s, (unsigned)c->sfn, (uint32_t)((sdr_cycles64() - clock->frame_start) / 240000U) + 4U, &k);
		const uint64_t cycle = clock->frame_start + at * 240000ULL;
		if (!at || cycle > start + si_limit_ms * 240000ULL) return false;
		for (;; sdr_sleep_ms(10)) {
			if (sdr_console_getc() >= 0) return true;
			if (cycle < sdr_cycles64() + 15U * 240000U) break;
		}
		uint8_t payload[320]; /* real SIB5 messages have 97 to 141 bytes */
		const int len = scan_si(clock, at, payload, sizeof(payload));
		const int seen = len > 0 ? si_message(payload, (size_t)len, c->prio) : 0;
		s.msg[k].tries++;
		if (scan_diag) {
			P("diag   SI message %u try %u: %d, SIBs 0x%x ", k, s.msg[k].tries, len, seen > 0 ? (unsigned)seen : 0U);
			for (int m = 0; m < len; m++) P("%02x", payload[m]);
			P("\n");
		}
		if (len > 0 && seen >= 0) s.msg[k].wanted = 0;
		for (unsigned i = 0; i < 32 && seen > 0; i++) s.msg[i].wanted &= ~(unsigned)seen;
	}
}
