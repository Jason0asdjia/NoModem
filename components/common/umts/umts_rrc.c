/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts_rrc.h"

#include <errno.h>
#include <string.h>

#include "dch.h"
#include "lte_phy_internal.h"	/* rrc_read() */
#include "s3_lte_dl.h"		/* write_bits() */

/* Unaligned PER, field by field in the order of 25.331 clause 11. x->out set: f() writes v and returns it; else it returns what it reads. So every
 * function below is writer and reader at once; "if (x->out)" marks what only the cell or only the phone needs to say. */
struct walk { struct rrc_bits in; uint8_t *out; };

static unsigned f(struct walk *x, unsigned bits, unsigned v)
{
	if (!x->out) return rrc_read(&x->in, bits);
	if (bits > x->in.bits - x->in.pos) return x->in.truncated = true, v;
	write_bits(x->out, &x->in.pos, v, bits);
	return v;
}

static void skip(struct walk *x, unsigned bits)
{
	if (bits > x->in.bits - x->in.pos) x->in.truncated = true;
	else x->in.pos += bits;
}

/* InitialUE-Identity: its bits, whatever they say. */
static void identity(struct walk *x, struct umts_identity *id)
{
	if (x->out) {
		for (unsigned i = 0; i < id->bits; i++) (void)f(x, 1, id->raw[i / 8] >> (7 - i % 8) & 1U);
		return;
	}
	const size_t from = x->in.pos;
	const unsigned type = f(x, 3, 0);
	if (type == 0) skip(x, 4 * (f(x, 4, 0) + 6));			/* imsi: 6 to 21 digits */
	else if (type < 3) {						/* tmsi and location area; p-tmsi and routing area */
		skip(x, 32 + 12);
		skip(x, (f(x, 1, 0) ? 12 : 8) + 16 + (type == 2 ? 8 : 0));
	} else if (type == 3) skip(x, 60);				/* imei */
	else x->in.truncated = true;					/* North American systems */
	const size_t to = x->in.pos;
	if (x->in.truncated || to - from > 8 * sizeof(id->raw)) { x->in.truncated = true; return; }
	id->bits = (uint8_t)(to - from);
	x->in.pos = from;
	for (size_t at = 0; at < id->bits;) write_bits(id->raw, &at, f(x, 1, 0), 1);
}

static void urnti(struct walk *x, struct umts_rrc *r) { r->urnti = f(x, 32, r->urnti); }	/* SRNC identity 12, S-RNTI 20 */

static void nas(struct walk *x, struct umts_rrc *r)
{
	r->nas_size = (uint16_t)(f(x, 12, r->nas_size - 1U) + 1);
	if (x->out) for (unsigned i = 0; i < r->nas_size; i++) (void)f(x, 8, r->nas[i]);
	else r->nas_bit = (uint16_t)x->in.pos, skip(x, 8U * r->nas_size);
}

static void start_list(struct walk *x, struct umts_rrc *r)
{
	const unsigned n = f(x, 2, 1) + 1;
	for (unsigned i = 0; i < n; i++) {
		const unsigned domain = f(x, 1, i & 1);
		r->start[domain] = f(x, 20, r->start[domain]);
	}
}

/* UE-RadioAccessCapability up to the ciphers, which the security command must name again. Ours when written: a small release 99 phone, FDD only. */
static void capability(struct walk *x, struct umts_rrc *r)
{
	(void)f(x, 1, 0);						/* no measurementCapability */
	(void)f(x, 1, 0); if (f(x, 1, 0)) skip(x, 3);			/* PDCP: no lossless relocation, no header compression */
	(void)f(x, 3, 1); (void)f(x, 1, 0); (void)f(x, 3, 1);		/* RLC: 10 kbyte, window 2047, 4 entities */
	(void)f(x, 4, 0); (void)f(x, 4, 0); if (f(x, 1, 0)) skip(x, 4);	/* down: 640 bits, no turbo code */
	(void)f(x, 2, 0); (void)f(x, 3, 0); (void)f(x, 4, 0); (void)f(x, 4, 0); (void)f(x, 3, 0);	/* 4 channels, 1 group, 4 blocks, 16 combinations */
	(void)f(x, 4, 0); (void)f(x, 4, 0); if (f(x, 1, 0)) skip(x, 4);	/* up: the same */
	(void)f(x, 3, 1); if (f(x, 1, 0)) skip(x, 3);
	(void)f(x, 4, 1); (void)f(x, 4, 2); (void)f(x, 3, 0);
	unsigned have = f(x, 2, 2);					/* radio: FDD, TDD */
	if (have & 2) (void)f(x, 2, 3), (void)f(x, 2, 0);		/* power class 4 */
	if (have & 1) skip(x, 6);
	have = f(x, 2, 2);						/* physical channels: FDD, TDD */
	if (have & 2) {
		(void)f(x, 3, 0); (void)f(x, 4, 1); (void)f(x, 1, 0); (void)f(x, 1, 0);
		if (f(x, 1, 0)) skip(x, 1);				/* S-CCPCH beside a dedicated channel */
		(void)f(x, 4, 0); (void)f(x, 1, 0);
	}
	if (have & 1) skip(x, 4 + 8 + 1 + 1 + 4 + 4 + 1 + 3 + 1);
	(void)f(x, 2, 0); (void)f(x, 2, 1);				/* no GSM, no multicarrier; fdd */
	r->security = f(x, 32, r->security);
	if (x->out) (void)f(x, 1, 0), (void)f(x, 1, 0), (void)f(x, 2, 3), (void)f(x, 2, 0);	/* no positioning */
}

/* RB-MappingOption: the bearer on dedicated channel dch, both ways; channel: its logical channel's number there, 0: it has the channel for itself. */
static void on_dch(struct walk *x, unsigned channel, unsigned priority, unsigned dch)
{
	(void)f(x, 2, 3); (void)f(x, 1, 0); (void)f(x, 1, channel > 0);	/* up and down; one channel, numbered */
	(void)f(x, 2, 0); (void)f(x, 5, dch - 1);
	if (channel) (void)f(x, 4, channel - 1);
	(void)f(x, 2, 1); (void)f(x, 3, priority - 1);			/* the sizes the channel's formats have */
	(void)f(x, 1, 0); (void)f(x, 1, channel > 0); (void)f(x, 2, 0); (void)f(x, 5, dch - 1);
	if (channel) (void)f(x, 4, channel - 1);
}

/* RB-MappingInfo: the bearer on RACH and FACH, as this logical channel; dch: before that, as the first choice, on the dedicated one
 * (the state says which holds: 8.6.4.8). */
static unsigned mapping(struct walk *x, unsigned channel, unsigned priority, unsigned size, unsigned dch /* its number; 0: RACH and FACH alone */)
{
	if (f(x, 3, dch != 0)) on_dch(x, channel, priority, dch);	/* options - 1 */
	(void)f(x, 2, 3);						/* up and down */
	(void)f(x, 1, 0); (void)f(x, 1, 1); (void)f(x, 2, 1); (void)f(x, 4, channel - 1);	/* one channel, numbered, on the RACH */
	(void)f(x, 2, 2); (void)f(x, 5, 0); size = f(x, 5, size);	/* a list of one size, by its place in SIB5: on the RACH nothing else is allowed (8.6.4.8) */
	(void)f(x, 3, priority - 1);
	(void)f(x, 1, 0); (void)f(x, 1, 1); (void)f(x, 2, 1); (void)f(x, 4, channel - 1);	/* down: on the FACH */
	return size;
}

/* UL- and DL-RLC-Mode with acknowledgements. discard: a packet after 40 tries; else never, but a reset. fast: on a dedicated channel. */
static void acknowledged(struct walk *x, bool discard, bool fast)
{
	(void)f(x, 2, 0); (void)f(x, 1, 1);				/* AM, polling */
	(void)f(x, 2, discard ? 2 : 3); (void)f(x, 4, 15);		/* noDiscard, dat40; or maxDAT, dat40, te500, mm8 */
	if (discard) (void)f(x, 4, 13), (void)f(x, 3, 3);
	(void)f(x, 4, 3); (void)f(x, 4, 9); (void)f(x, 3, discard);	/* tw32, tr500, rst1 (no reset, the connection ends); or rst4: three */
	(void)f(x, 6, fast ? 0x18 : 0x10); (void)f(x, 6, UMTS_POLL_MS / 10 - 1);	/* tp300 = 29 */
	if (fast) (void)f(x, 3, 3);					/* with each 8th block */
	(void)f(x, 2, 3);						/* with the last one, and the last again */
	(void)f(x, 2, 0); (void)f(x, 1, 1); (void)f(x, 4, fast ? 6 : 3);	/* AM, in order, rw256 or rw32 */
	(void)f(x, 3, 4); (void)f(x, 6, (fast ? UMTS_FAST_STATUS_MS : UMTS_STATUS_MS) / 10 - 1); (void)f(x, 1, 1);	/* tsp50 or tsp200, tell of a hole */
}

/* SRB-InformationSetup of bearers 1 to 4. */
static void signalling(struct walk *x)
{
	_Static_assert(UMTS_WINDOW == 32 && UMTS_FAST_WINDOW == 256 && UMTS_POLL_MS % 10 == 0 && UMTS_POLL_MS <= 550 && UMTS_STATUS_MS % 10 == 0 && UMTS_STATUS_MS <= 550 && UMTS_TRIES == 40, "the numbers below");
	(void)f(x, 1, 1);						/* four */
	for (unsigned rb = 1; rb <= 4; rb++) {
		(void)f(x, 1, 0);					/* the next number */
		(void)f(x, 1, rb > 2);
		if (rb > 2) (void)f(x, 5, 2 - 1);			/* same as bearer 2 */
		else {
			(void)f(x, 2, 3);				/* up and down */
			if (rb == 1) (void)f(x, 2, 1), (void)f(x, 1, 0), (void)f(x, 2, 1);	/* UM, nothing discarded; UM */
			else acknowledged(x, false, false);
		}
		(void)mapping(x, rb, rb, 0, 0);
	}
}

/* One transport channel's formats (TransportFormatSet). mac: bits of a block that are the MAC's, not the RLC's. */
static void formats(struct walk *x, const struct dch_trch *t, unsigned mac)
{
	const bool each = t->tfs == 3 && !t->turbo;			/* class A: three sizes with one format each; else one size, with 0, 1, .. blocks */
	(void)f(x, 1, 0); (void)f(x, 3, t->frames / 2); (void)f(x, 5, each ? 2 : 0);	/* dedicated; 10, 20, 40 ms */
	for (unsigned i = each ? 0 : 1; i < (each ? 3U : 2U); i++) {
		const unsigned bits = (unsigned)(t->bits[i] < 0 ? t->bits[2] : t->bits[i]) - mac, n = each ? 1 : t->tfs;
		(void)f(x, 1, 0);					/* in bits: below 128 as they are; else 128 + 8 x, 256 + 16 x */
		if (bits < 128) (void)f(x, 2, 0), (void)f(x, 7, bits);
		else if (bits < 256) (void)f(x, 2, 1), (void)f(x, 1, 0), (void)f(x, 4, (bits - 128) / 8);
		else (void)f(x, 2, 2), (void)f(x, 1, 0), (void)f(x, 6, (bits - 256) / 16);
		(void)f(x, 5, n - 1);
		for (unsigned k = 0; k < n; k++) {
			const unsigned blocks = each ? t->bits[i] >= 0 : k;
			(void)f(x, 2, blocks < 2 ? blocks : 2);
			if (blocks >= 2) (void)f(x, 4, blocks - 2);
		}
		(void)f(x, 2, 0);					/* all channels */
	}
	(void)f(x, 2, 1U + t->turbo);					/* convolutional: its rate; or turbo */
	if (!t->turbo) (void)f(x, 1, t->rate == 3);
	(void)f(x, 8, t->rm - 1U); (void)f(x, 3, t->crc / 4U - (t->crc > 8));
}

/* The combinations (TFCS), each by its number (CTFC). up: with gain factors: the last one's are given, and are reference 0; the others worked out from it. */
static void combinations(struct walk *x, const struct dch_cfg *c, bool up)
{
	(void)f(x, 1, 0); (void)f(x, 2, 0); (void)f(x, 3, 2); (void)f(x, 10, c->tfcs - 1U);	/* complete, numbers of 6 bits */
	for (unsigned j = 0; j < c->tfcs; j++) {
		unsigned ctfc = up ? 0 : j, weight = 1;
		for (unsigned i = 0; up && i < DCH_TRCHS; i++) if (c->t[i].tfs) ctfc += weight * c->tfc[j][i], weight *= c->t[i].tfs;
		(void)f(x, 1, up); (void)f(x, 6, ctfc);
		if (!up) continue;
		(void)f(x, 1, 0); (void)f(x, 1, j < c->tfcs - 1U);
		if (j == c->tfcs - 1U) (void)f(x, 1, 1), (void)f(x, 1, 0), (void)f(x, 4, c->control), (void)f(x, 4, 15);
		(void)f(x, 2, 0);
	}
}

/* The dedicated channel, both ways, in the message's words: dch.h's tables. The transport channels have their places there + 1 as numbers. */
static void dedicated(struct walk *x, unsigned config)
{
	const struct dch_cfg *const up = &dch_up[config], *const down = &dch_down[config];
	unsigned n = 0, sf = 0, down_sf = 0;
	for (unsigned i = 0; i < DCH_TRCHS; i++) n += up->t[i].tfs > 0;
	while (4U << sf < up->sf) sf++;
	while (4U << down_sf < down->sf) down_sf++;
	(void)f(x, 3, 1); (void)f(x, 1, 0); combinations(x, up, true);	/* ul-CommonTransChInfo: fdd */
	(void)f(x, 5, n - 1);						/* up: the channels, dch */
	for (unsigned i = 0; i < DCH_TRCHS; i++) if (up->t[i].tfs) (void)f(x, 1, 0), (void)f(x, 5, i), formats(x, &up->t[i], i == DCH_SIGNALLING ? 4 : 0);
	(void)f(x, 1, 0); (void)f(x, 1, 0); (void)f(x, 1, 1);		/* dl-CommonTransChInfo: fdd; the combinations of a call as up */
	(void)f(x, 1, config == DCH_CALL);
	if (config != DCH_CALL) combinations(x, down, false);
	(void)f(x, 5, n - 1);						/* down: the first with a quality target, the others as up where they are */
	(void)f(x, 2, 2); (void)f(x, 1, 0); (void)f(x, 5, 0);
	/* in class A "no speech" is a block of no bits with its CRC there: the phone knows the format by it (no TFCI) */
	(void)f(x, 1, 0), formats(x, &down->t[0], 0);
	(void)f(x, 6, 63 - 20);						/* 1 block in 100 wrong: what its power commands aim at (we do not follow them) */
	for (unsigned i = 1; i < DCH_TRCHS; i++) if (down->t[i].tfs) {
		(void)f(x, 2, 0); (void)f(x, 1, 0); (void)f(x, 5, i);
		if (f(x, 1, !memcmp(&down->t[i], &up->t[i], sizeof(down->t[i])))) (void)f(x, 1, 0), (void)f(x, 5, i);
		else formats(x, &down->t[i], i == DCH_SIGNALLING ? 4 : 0);
	}
	/* ul-ChannelRequirement: DPCCH and one DPDCH. First power: -40 dB - the pilot as received (8.5.3; the RACH's first preamble has the same); 7 frames of
	 * DPCCH alone, 7 more before bearers 1 to 4 send; power commands by algorithm 2 (25.214 5.1.2.2.3: five alike move it 1 dB, anything else nothing). */
	(void)f(x, 1, 0); (void)f(x, 1, 1); (void)f(x, 1, 0);
	(void)f(x, 7, 82 - 20); (void)f(x, 3, 7); (void)f(x, 3, 7); (void)f(x, 1, 1);
	(void)f(x, 1, 0); (void)f(x, 2, 0); (void)f(x, 1, 1); (void)f(x, 24, UMTS_UL_CODE);	/* fdd: long scrambling code */
	(void)f(x, 3, sf); (void)f(x, 1, 1); (void)f(x, 4, 12);		/* the smallest spreading factor, TFCI, puncturing to 0.88 */
	(void)f(x, 2, 0);						/* fdd, nothing */
	/* dl-CommonInformation: the frame count stays; no power offsets; the spreading factor (128: with 4 pilot bits), fixed positions, TFCI */
	(void)f(x, 1, 1); (void)f(x, 1, 0); (void)f(x, 1, 0); (void)f(x, 2, 2); (void)f(x, 1, 0); (void)f(x, 1, 0);
	(void)f(x, 5, 0); (void)f(x, 3, down_sf);
	if (down->sf == 128) (void)f(x, 1, 0);
	(void)f(x, 1, 0); (void)f(x, 1, down->tfci > 0);
	(void)f(x, 1, 0); (void)f(x, 4, 8); (void)f(x, 10, 0);		/* fdd: DOFF 0, so the frame number is the cell's (8.5.15.1); no compressed mode */
	/* dl-InformationPerRL-List: our cell; frame offset 0 (the DPCH's frames begin with the P-CCPCH's); the code; TPC combination 0 */
	(void)f(x, 3, 0); (void)f(x, 2, 2); (void)f(x, 1, 0); (void)f(x, 2, 0); (void)f(x, 9, UMTS_PSC);
	(void)f(x, 1, 0); (void)f(x, 3, 0); (void)f(x, 1, 0); (void)f(x, 8, 0);
	(void)f(x, 3, 0); (void)f(x, 2, 0); (void)f(x, 3, down_sf); (void)f(x, down_sf + 2, down->code); (void)f(x, 3, 0);
}

/* Release 99 wants a transport channel in the setup, even one that nobody uses: "a DCH with a single zero size transport format" (8.1.3.4). */
static void no_dch(struct walk *x)
{
	(void)f(x, 5, 0); (void)f(x, 1, 0); (void)f(x, 5, 0);		/* up: one, dch, number 1 */
	(void)f(x, 1, 0); (void)f(x, 3, 0); (void)f(x, 5, 0);		/* dedicated, 10 ms, one format */
	(void)f(x, 1, 0); (void)f(x, 2, 0); (void)f(x, 7, 0);		/* 0 bits */
	(void)f(x, 5, 0); (void)f(x, 2, 0); (void)f(x, 2, 0);		/* no block; all channels */
	(void)f(x, 2, 0); (void)f(x, 8, 0); (void)f(x, 3, 0);		/* no coding, rate matching 1, no CRC */
	(void)f(x, 5, 0); (void)f(x, 2, 0);
	(void)f(x, 1, 0); (void)f(x, 5, 0); (void)f(x, 1, 1); (void)f(x, 1, 0); (void)f(x, 5, 0);	/* down: as up */
}

/* RB-ActivationTimeInfoList */
static void cipher_times(struct walk *x, struct umts_rrc *r)
{
	unsigned n = 0, rb = 0;
	for (unsigned left = r->bearers; left; left &= left - 1) n++;
	for (n = f(x, 5, n - 1) + 1; n; n--) {
		do rb++; while (x->out && !(r->bearers >> rb & 1));
		rb = f(x, 5, rb - 1) + 1;
		const bool ours = rb <= UMTS_RB_DATA && (x->out || !(r->bearers >> rb & 1));
		const unsigned sn = f(x, 12, ours ? r->cipher_at[rb] : 0);
		r->bearers |= (uint8_t)(ours ? 1U << rb : 1);
		if (ours) r->cipher_at[rb] = (uint16_t)sn;
	}
}

static void security_command(struct walk *x, struct umts_rrc *r)
{
	const unsigned have = f(x, 3, (r->ciphering ? 4 : 0) + 2U * r->integrity);	/* ciphering, integrity, GSM's */
	r->transaction = (uint8_t)f(x, 2, r->transaction);
	r->security = f(x, 32, r->security);
	r->integrity = have & 2;
	if (have & 4) {
		const unsigned times = f(x, 2, 1);			/* a dedicated channel's, the bearers' */
		r->ciphering = (uint8_t)(f(x, 1, 0) ? 255 : 1 + f(x, 1, r->ciphering - 1U));	/* start or restart; or a dummy */
		if (times & 2) skip(x, 8);
		if (times & 1) cipher_times(x, r);
	}
	if (r->integrity) {
		(void)f(x, 1, 1);					/* the algorithm: UIA1, the only one of this form (no bits) */
		r->modify = f(x, 1, r->modify);
		if (!r->modify) r->fresh = f(x, 32, r->fresh);
		else for (unsigned i = 0, n = 4 + f(x, 1, 1); i < n; i++) r->at[i] = (uint8_t)f(x, 4, r->at[i]);
	}
	r->domain = (uint8_t)f(x, 1, r->domain);
}

/* Bearers 1 to 4 move to transport channel 4 with those that come, or that one here. */
static void moved(struct walk *x, unsigned config)
{
	(void)f(x, 5, 3);
	for (unsigned rb = 1; rb <= 4; rb++) (void)f(x, 5, rb - 1), (void)mapping(x, rb, rb, 0, DCH_SIGNALLING + 1);
	dedicated(x, config);
}

/* RadioBearerSetup: one packet bearer, bearer 5, on RACH and FACH or on a dedicated channel, acknowledged as bearer 3; or a call's three. Read: only such a one. */
static int bearer_setup(struct walk *x, struct umts_rrc *r)
{
	enum { rab_list = 1 << 14, whole = 0x6aa7 };			/* of 24 optional fields; whole: the bearers of before, the transport and physical channels too */
	const unsigned have = f(x, 24, r->speech || r->fast ? whole : rab_list);
	r->transaction = (uint8_t)f(x, 2, r->transaction);
	if (have >> 15 || !(have & rab_list)) return -ENOTSUP;
	r->state = (uint8_t)f(x, 2, r->speech || r->fast ? UMTS_CELL_DCH : UMTS_CELL_FACH);
	(void)f(x, 4, 0);
	const unsigned sync = f(x, 1, 0);
	(void)f(x, 1, 0);
	r->rab = (uint8_t)f(x, 8, r->rab);
	r->domain = (uint8_t)f(x, 1, r->speech ? UMTS_CS : UMTS_PS);
	if (!x->out) r->speech = r->domain == UMTS_CS, r->fast = r->state == UMTS_CELL_DCH && !r->speech;
	if (r->speech) {					/* speech: three bearers without RLC or MAC header, one for each class; bearers 1 to 4 move to channel 4 */
		if (!x->out) return 0;					/* (read: the made-up phone takes the rest as it is in dch.h) */
		(void)f(x, 1, 0); (void)f(x, 3, 2);			/* T314; three */
		for (unsigned i = 0; i < 3; i++) {
			(void)f(x, 1, 0); (void)f(x, 5, UMTS_RB_DATA - 1 + i); (void)f(x, 1, 0); (void)f(x, 2, 3);
			(void)f(x, 2, 2); (void)f(x, 2, 0); (void)f(x, 2, 2); (void)f(x, 1, 0);	/* TM, not segmented, both ways */
			(void)f(x, 3, 0); (void)f(x, 2, 3); (void)f(x, 1, 0); (void)f(x, 1, 0); (void)f(x, 2, 0); (void)f(x, 5, i);	/* on channel i + 1 alone */
			(void)f(x, 2, 1); (void)f(x, 3, 5 - 1); (void)f(x, 1, 0); (void)f(x, 1, 0); (void)f(x, 2, 0); (void)f(x, 5, i);
		}
		moved(x, DCH_CALL);
		return 0;
	}
	if (sync) skip(x, 4);
	(void)f(x, 1, 1);						/* T315, the packets' timer */
	(void)f(x, 3, 0);
	r->deaf = !f(x, 1, 1);
	(void)f(x, 5, UMTS_RB_DATA - 1);
	if (!r->deaf) {
		r->deaf = !(f(x, 2, 2) & 2);				/* lossless relocation is there: a must for a bearer in order without discard (10.3.4.2); no compression */
		if (!r->deaf && !f(x, 1, 1)) skip(x, 1);		/* not supported */
		(void)f(x, 1, 1);					/* no PDCP header */
	}
	/* RLC values of its own, with discard. "Same as bearer 3" is allowed, and the phone (Samsung, 27 December 2026) acknowledged every block, but gave no packet on.
	 * Which of the two it minds, the reference or "no discard", is not known. */
	r->deaf |= f(x, 1, 0);
	struct walk ahead = *x, *const y = x->out ? x : &ahead;		/* read: a bearer of another form than ours is no error */
	(void)f(y, 2, 3), acknowledged(y, true, r->fast);		/* up and down */
	if (r->fast) {							/* (read: as above) */
		if (x->out) (void)f(x, 3, 0), on_dch(x, 0, UMTS_RB_DATA, DCH_DATA + 1), moved(x, DCH_PACKETS);
		return 0;
	}
	r->big = (uint8_t)mapping(y, UMTS_RB_DATA, UMTS_RB_DATA, r->big, 0);
	if (r->big > 2) r->big = 0;
	if (!x->out) return 0;
	(void)f(x, 2, 0);						/* fdd, nothing */
	return 0;
}

static int message(struct walk *x, struct umts_rrc *r)
{
	/* Downlink messages, but for these four kinds of a choice: "r3", then "no later additions" (or some, behind what we read). */
	if (r->kind >= UMTS_DL_DCCH || (r->kind >= UMTS_DL_CCCH && r->kind < UMTS_UL_DCCH)) {
		if (r->kind != UMTS_PAGING2 && f(x, 1, 0)) return -ENOTSUP;
		(void)f(x, 1, 0);
	}
	switch (r->kind) {
	case UMTS_REQUEST:
		(void)f(x, 2, 0);
		identity(x, &r->who);
		r->cause = (uint8_t)f(x, 5, r->cause);
		(void)f(x, 1, 0);					/* noError */
		return 0;
	case UMTS_CELL_UPDATE: {
		(void)f(x, 3, 0);
		urnti(x, r);
		start_list(x, r);
		r->rlc_error = f(x, 1, r->rlc_error);
		(void)f(x, 1, 0);
		r->cause = (uint8_t)f(x, 3, r->cause);
		if (x->out) (void)f(x, 2, 0);				/* rb-timer-indicator */
		return 0;
	}
	case UMTS_REJECT:
		(void)f(x, 1, 0);
		identity(x, &r->who);
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		(void)f(x, 1, 0);					/* congestion */
		r->wait_s = (uint8_t)f(x, 4, r->wait_s);
		return 0;
	case UMTS_SETUP: {
		const unsigned have = f(x, 10, 0x180);			/* new-c-RNTI, capabilityUpdateRequirement */
		identity(x, &r->who);
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		if (have & 0x200) skip(x, 8);
		urnti(x, r);
		if (have & 0x100) r->crnti = (uint16_t)f(x, 16, r->crnti);
		r->state = (uint8_t)f(x, 2, UMTS_CELL_FACH);
		if (x->out) {
			(void)f(x, 3, 0);				/* paging cycle: not used in this state */
			(void)f(x, 1, 0); (void)f(x, 2, 2);		/* what it can do: FDD please, GSM not */
			signalling(x);
			no_dch(x);
		}
		return 0;
	}
	case UMTS_RELEASE_CCCH: urnti(x, r); /* fall through */
	case UMTS_RELEASE: {
		const unsigned have = f(x, 2, r->fast ? 2 : 0);		/* on a dedicated channel: N308, it confirms four times */
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		if (have & 2) (void)f(x, 3, 3);
		r->cause = (uint8_t)f(x, 3, r->cause);
		return 0;
	}
	case UMTS_SETUP_COMPLETE: {
		const unsigned have = f(x, 3, 4);
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		start_list(x, r);
		if (have & 4) capability(x, r);
		return 0;
	}
	case UMTS_INITIAL_TRANSFER: {
		const unsigned have = f(x, 2, 1);			/* no measurements; an addition: START */
		r->domain = (uint8_t)f(x, 1, r->domain);
		(void)f(x, 2, 0); (void)f(x, 3, 4);			/* release 99, GSM-MAP; by the card's number */
		r->route = (uint16_t)f(x, 10, r->route);
		(void)f(x, 1, 0);
		nas(x, r);
		if (have == 1) {
			(void)f(x, 1, 0);
			if (f(x, 1, 1)) r->start[r->domain] = f(x, 20, r->start[r->domain]);
		}
		return 0;
	}
	case UMTS_UPLINK_TRANSFER: (void)f(x, 2, 0); goto transfer;
	case UMTS_DOWNLINK_TRANSFER: r->transaction = (uint8_t)f(x, 2, r->transaction);
	transfer:
		r->domain = (uint8_t)f(x, 1, r->domain);
		nas(x, r);
		return 0;
	case UMTS_SECURITY_COMMAND: security_command(x, r); return 0;
	case UMTS_PAGING2:
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		r->cause = (uint8_t)f(x, 3, r->cause);
		r->domain = (uint8_t)f(x, 1, r->domain);
		(void)f(x, 2, 1);					/* by its temporary number */
		return 0;
	case UMTS_SIDE_RELEASE:
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		r->domain = (uint8_t)f(x, 1, r->domain);
		return 0;
	case UMTS_SECURITY_COMPLETE:
	{
		const unsigned have = f(x, 3, r->bearers ? 6 : 4);
		r->integrity = have & 4;
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		if (r->integrity) for (unsigned i = 0, n = 4 + f(x, 1, 1); i < n; i++) r->at[i] = (uint8_t)f(x, 4, r->at[i]);
		if (have & 2) cipher_times(x, r);
		return 0;
	}
	case UMTS_SECURITY_FAILURE:
		(void)f(x, 1, 0);
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		r->cause = (uint8_t)f(x, 4, r->cause);
		return 0;
	case UMTS_BEARER_SETUP: return bearer_setup(x, r);
	case UMTS_BEARER_COMPLETE: {
		const unsigned have = f(x, 7, 0x10);			/* START; before it what only other procedures and TDD bring */
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		if (have & 0x40) skip(x, 4 * (4 + f(x, 1, 0)));
		if (have & 0x20) skip(x, 6);
		if (have & 0x10) r->start[UMTS_PS] = f(x, 20, r->start[UMTS_PS]);
		return 0;
	}
	case UMTS_MOBILITY_CONFIRM: (void)f(x, 5, 0); goto confirm;
	case UMTS_RELEASE_COMPLETE: case UMTS_BEARER_FAILURE: (void)f(x, 2, 0);
	confirm:
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		if (r->kind == UMTS_BEARER_FAILURE) r->cause = (uint8_t)f(x, 4, r->cause);
		return 0;
	case UMTS_CELL_UPDATE_CONFIRM: {
		const unsigned have = f(x, 23, 1 << 18);		/* new-C-RNTI */
		r->transaction = (uint8_t)f(x, 2, r->transaction);
		if (have >> 19) return -ENOTSUP;
		if (have & 1 << 18) r->crnti = (uint16_t)f(x, 16, r->crnti);
		r->state = (uint8_t)f(x, 2, UMTS_CELL_FACH);
		if (x->out) (void)f(x, 2, 0), (void)f(x, 3, 0), (void)f(x, 2, 0);
		return 0;
	}
	default: return -ENOTSUP;
	}
}

static unsigned kind_bits(unsigned channel) { return channel == UMTS_UL_CCCH ? 2 : channel == UMTS_DL_CCCH ? 3 : 5; }

int umts_rrc_write(const struct umts_rrc *r, bool sealed, uint8_t *out, size_t capacity)
{
	struct walk x = {.in.bits = 8 * capacity, .out = out};
	struct umts_rrc copy = *r;
	memset(out, 0, capacity);
	(void)f(&x, 1, sealed);
	if (sealed) (void)f(&x, 32, 0), (void)f(&x, 4, 0);
	(void)f(&x, kind_bits(r->kind & 0x60U), r->kind & 31U);
	const int rc = message(&x, &copy);
	return rc ? rc : x.in.truncated ? -ENOSPC : (int)((x.in.pos + 7) / 8);
}

int umts_rrc_read(unsigned channel, const uint8_t *msg, size_t bits, struct umts_rrc *r)
{
	struct walk x = {.in = {.bytes = msg, .bits = bits}};
	memset(r, 0, sizeof(*r));
	if (f(&x, 1, 0)) skip(&x, 36);
	r->kind = (uint8_t)(channel + f(&x, kind_bits(channel), 0));
	const int rc = message(&x, r);
	return x.in.truncated ? -EBADMSG : rc;
}

uint8_t *umts_rrc_nas(uint8_t *msg, const struct umts_rrc *r)
{
	uint8_t *const to = msg + r->nas_bit / 8;
	const unsigned shift = r->nas_bit % 8;
	if (shift) for (unsigned i = 0; i < r->nas_size; i++) to[i] = (uint8_t)(to[i] << shift | to[i + 1] >> (8 - shift));
	return to;
}

void umts_rrc_imsi(const char *imsi, struct umts_identity *who, uint16_t *route)
{
	const size_t n = strlen(imsi);
	size_t at = 0;
	memset(who, 0, sizeof(*who));
	if (n < 6 || n > 15) return;
	write_bits(who->raw, &at, (unsigned)n - 6, 7);
	for (size_t i = 0; i < n; i++) write_bits(who->raw, &at, imsi[i] & 15U, 4);
	who->bits = (uint8_t)at;
	*route = (uint16_t)((imsi[n - 4] & 15) * 100 + (imsi[n - 3] & 15) * 10 + (imsi[n - 2] & 15));	/* 10.3.1.6: (IMSI div 10) mod 1000 */
}
