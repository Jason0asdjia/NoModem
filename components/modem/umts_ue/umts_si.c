/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_si.h. Unaligned PER, field by field in the order of 25.331 clause 11: a SEQUENCE begins with a bit for each OPTIONAL or DEFAULT field, a number
 * in a..b is sent as value - a. Later releases' additions stand behind all that is read here. */
#include "umts_si.h"

#include <errno.h>
#include <string.h>

#include "lte_phy_internal.h"	/* rrc_read() */
#include "wcdma.h"

static const uint8_t kinds[UMTS_SI_KINDS] = {0, 1, 3, 5, 7};			/* SIB-Type: the master block, 1, 3, 5, 7 */
static const uint16_t room[UMTS_SI_KINDS + 1] = {0, 64, 128, 192, 624, 640};	/* their places in the store, in bytes; what does not fit is a later release's */
enum { MIB, SIB1, SIB3, SIB5, SIB7 };

#define F(n) rrc_read(in, n)
static void skip(struct rrc_bits *in, unsigned n) { for (; n; n -= n < 32 ? n : 32) (void)F(n < 32 ? n : 32); }
static struct rrc_bits block(const struct umts_si *s, int k)
{
	const unsigned most = 8U * (room[k + 1] - room[k]);
	return (struct rrc_bits){.bytes = s->store + room[k], .bits = s->bits[k] < most ? s->bits[k] : most};
}

static void mib(struct umts_si *s, struct rrc_bits *in)
{
	skip(in, 4);
	if (F(2)) return;					/* not a GSM-MAP network: it stays 000-00 */
	s->mcc = (uint16_t)(100 * F(4)), s->mcc = (uint16_t)(s->mcc + 10 * F(4)), s->mcc = (uint16_t)(s->mcc + F(4));
	s->mnc_digits = (uint8_t)(2 + F(1)), s->mnc = 0;
	for (unsigned i = 0; i < s->mnc_digits; i++) s->mnc = (uint16_t)(10 * s->mnc + F(4));
}

static void sib1(struct umts_si *s, struct rrc_bits *in)
{
	skip(in, 3);
	unsigned n = F(3) + 1;
	s->cycle = 9, s->area[0] = (uint8_t)F(8), s->area[1] = (uint8_t)F(8), skip(in, n > 2 ? 8 * (n - 2) : 0);
	for (unsigned left = F(2) + 1; left; left--) {
		const bool packets = F(1);
		(void)F(1), n = F(3) + 1;
		const uint8_t first = (uint8_t)F(8);
		if (packets) s->routing = first;
		skip(in, 8 * (n - 1));
		const uint8_t cycle = (uint8_t)(6 + F(2));
		if (cycle < s->cycle) s->cycle = cycle;
	}
}

static void sib3(struct umts_si *s, struct rrc_bits *in)
{
	s->barred = false, s->closed = 0;
	skip(in, 1 + 1 + 28);
	if (F(2)) return;					/* values for other systems or for layers of cells stand before the bar: taken as open */
	if (!F(1) && F(1)) skip(in, 5);
	(void)F(1);
	const unsigned have = F(4);
	skip(in, (have & 8 ? 5 : 0) + (have & 4 ? 5 : 0) + (have & 2 ? 7 : 0));
	for (unsigned n = have & 1 ? F(4) + 1 : 0; n; n--) skip(in, F(1) ? 1 + 5 + 7 + 5 : 1 + 5 + 5);
	skip(in, 5 + 6 + 5 + 5 + 7);
	const bool list = F(1);
	if (!F(1)) s->barred = true, skip(in, 4);
	if (F(2) != 3) s->barred = true;			/* reserved: for our kind of card the same */
	if (list) for (unsigned c = 0; c < 16; c++) s->closed |= (uint16_t)(!F(1) << c);
}

/* TransportFormatSet. Formats that we cannot use stay in their places with no blocks of an odd size. */
static bool formats(struct rrc_bits *in, struct umts_trch *t)
{
	memset(t, 0, sizeof(*t));
	const bool common = F(1);
	const unsigned tti = F(3);
	unsigned n = F(5) + 1, all = 0;
	if (!common || tti > 3) return false;
	for (t->frames = (uint8_t)(1U << tti); n; n--) {
		(void)F(1);
		const unsigned type = F(2), size = type == 0 ? 48 + 8 * F(5) : type == 1 ? 312 + 16 * F(6) : 1384 + 64 * F(6);
		for (unsigned k = F(5) + 1; k; k--, all++) {
			const unsigned blocks = F(2);
			const unsigned many = blocks < 2 ? blocks : blocks == 2 ? 2 + F(4) : 18 + F(9);
			if (all < UMTS_TFS) t->tf[all].bits = (uint16_t)size, t->tf[all].blocks = (uint8_t)(many > 255 ? 255 : many);
		}
		if (F(2) == 2) for (unsigned k = F(4) + 1; k; k--) skip(in, F(1) ? 6 : 5);
	}
	const unsigned coding = F(2);
	t->rate = coding == 1 ? (uint8_t)(2 + F(1)) : 0;
	t->rm = (uint16_t)(F(8) + 1), t->crc = (const uint8_t[8]){0, 8, 12, 16, 24}[F(3)];
	t->tfs = (uint8_t)all;
	return coding && all <= UMTS_TFS && !in->truncated;
}

/* TFCS: the numbers (CTFC) of the combinations; gain: the access channel's gain factors, where they are given. Their count; 0: not understood. */
static unsigned combinations(struct rrc_bits *in, uint16_t ctfc[UMTS_TFCS], uint8_t gain[DCH_TFCS][2])
{
	static const uint8_t width[8] = {2, 4, 6, 8, 12, 16, 24};
	if (F(3)) return 0;					/* the whole list, one TFCI */
	const unsigned bits = width[F(3)], n = F(10) + 1;
	if (!bits) return 0;
	for (unsigned j = 0; j < n; j++) {
		const bool power = F(1);
		const unsigned v = F(bits);
		if (j < UMTS_TFCS) ctfc[j] = (uint16_t)v;
		if (!power) continue;
		const bool offset = F(1);			/* (of the message against the knock: ours have the same power) */
		if (F(1)) (void)F(2);				/* to be worked out from another combination's: the usual ones will do */
		else {
			const bool reference = F(1);
			(void)F(1);
			const uint8_t c = (uint8_t)F(4), d = (uint8_t)F(4);
			if (gain && j < DCH_TFCS && d) gain[j][0] = c, gain[j][1] = d;
			if (reference) (void)F(2);
		}
		if (offset) (void)F(4);
	}
	return in->truncated || n > UMTS_TFCS ? 0 : n;
}

/* The random access channels; the first that we can use into *r (NULL: none is wanted). What one of them leaves out is as in the one before it. */
static bool access(struct rrc_bits *in, struct umts_rach *r)
{
	struct umts_rach now;
	struct umts_trch t = {0};
	uint16_t ctfc[UMTS_TFCS] = {0};
	bool found = false;
	memset(&now, 0, sizeof(now));
	for (unsigned n = F(4) + 1; n; n--) {
		const unsigned have = F(5);
		(void)F(1);
		const uint16_t all = (uint16_t)F(16);		/* signature 15 is the first bit, sub-channel 11 too */
		now.c.sf = (uint16_t)(32U << F(2));
		now.word = (uint8_t)F(4), (void)F(4);
		now.places = (uint16_t)F(12);
		skip(in, 5);
		if (have & 16 && !formats(in, &t)) return false;
		if (have & 8) {
			for (unsigned j = 0; j < DCH_TFCS; j++) now.gain[j][0] = 11, now.gain[j][1] = 15;
			const unsigned combos = combinations(in, ctfc, now.gain);
			if (!combos) return false;
			now.c.tfcs = (uint8_t)(combos < DCH_TFCS ? combos : DCH_TFCS);
		}
		/* The access service classes, and which of them is an ordinary card's (class 0 to 9: the table's first). */
		struct { bool own; uint8_t from, to, place; } asc[8] = {{0}};
		unsigned classes = 0, ours = 0;
		if (have & 4) for ((void)F(1), classes = F(3) + 1; ours < classes; ours++) {
			if (ours) asc[ours] = asc[ours - 1];
			if (F(1)) asc[ours].own = true, asc[ours].from = (uint8_t)F(4), asc[ours].to = (uint8_t)F(4), asc[ours].place = (uint8_t)F(4);
		}
		if (have & 2) skip(in, 3 * (F(3) + 1));
		ours = 0;
		if (have & 1) ours = F(3), skip(in, 6 * 3);
		(void)F(1);
		const unsigned more = F(5);
		skip(in, (more & 16 ? 6 : 0) + (more & 8 ? 5 : 0));
		if (more & 4) (void)F(3), now.tries = (uint8_t)(F(6) + 1);
		if (more & 2) skip(in, 5 + 6 + 6);
		if (more & 1) now.aich = (uint8_t)F(8), (void)F(1), now.late = (uint8_t)F(1);
		if (in->truncated) return false;
		now.signatures = all;
		if (ours < classes && asc[ours].own) {
			unsigned k = 0;
			for (unsigned b = 0; b < 16; b++) if (all >> b & 1U && (k++ < asc[ours].from || k > asc[ours].to + 1U)) now.signatures &= (uint16_t)~(1U << b);
			const unsigned p = asc[ours].place;	/* 25.331 8.6.6.29: its bits again and again */
			now.places &= (uint16_t)(now.late ? p * 0x111U : (p & 7U) * 0x249U);
		}
		if (found || t.frames > 2 || !t.rate || t.crc != 16 || !t.tfs || !now.signatures || !now.places || now.aich > 15) continue;
		struct dch_trch *const c = &now.c.t[0];
		*c = (struct dch_trch){.frames = t.frames, .crc = t.crc, .rate = t.rate, .rm = t.rm, .tfs = t.tfs < DCH_TFS ? t.tfs : DCH_TFS};
		for (unsigned k = 0; k < DCH_TFS; k++) c->bits[k] = (int16_t)(k < t.tfs && t.tf[k].blocks == 1 ? t.tf[k].bits : -1);
		for (unsigned i = 1; i < DCH_TRCHS; i++) now.c.t[i] = (struct dch_trch){.frames = 1, .rm = 256, .bits = {-1}};
		for (unsigned j = 0; j < now.c.tfcs; j++) now.c.tfc[j][0] = (uint8_t)(ctfc[j] < DCH_TFS ? ctfc[j] : 0);
		found = true;
		if (r) *r = now;
	}
	return found;
}

/* Type 5 up to its first S-CCPCH. */
static bool sib5(struct rrc_bits *in, struct umts_rach *r)
{
	const unsigned have = F(3);
	skip(in, 1 + 4);
	if (F(1)) return false;					/* TDD */
	const int aich = (int)F(5) - 22;
	if (have & 4) skip(in, 2);
	const bool good = access(in, r);
	if (r && good) r->aich_db = (int8_t)aich;
	return good;
}

/* One S-CCPCH. Which of them carry what is known behind it. */
static bool common(struct rrc_bits *in, struct umts_sccpch *c, bool *fach, bool *fits)
{
	static struct umts_trch none;
	uint16_t ctfc[UMTS_TFCS];
	const unsigned have = F(3);
	(void)F(1);
	const unsigned more = F(3);
	(void)F(1);
	if (more & 4) skip(in, F(1) ? 4 + 8 : 8);
	const bool other = more & 2;				/* a scrambling code of its own */
	if (other) (void)F(4);
	const bool twice = F(1);				/* transmit diversity */
	const unsigned sf = F(3);
	c->log2sf = (uint8_t)(2 + sf), c->code = (uint8_t)F(2 + sf);
	const bool pilot = F(1), tfci = F(1);
	c->flexible = F(1);
	c->offset = more & 1 ? (uint8_t)F(8) : 0;
	c->pilot = pilot ? 8 : 0, c->tfci = c->log2sf < 7 ? 8 : tfci ? 2 : 0;	/* 25.211 Table 18 */
	*fits = !other && !twice && c->log2sf >= 6 && c->log2sf <= 8 && c->code < 1U << (c->log2sf - 4);
	if (have & 4) c->tfcs = (uint8_t)combinations(in, ctfc, NULL);
	if (have & 2) {
		c->trchs = (uint8_t)(F(3) + 1);
		for (unsigned i = 0; i < c->trchs; i++, skip(in, 5 + 1)) if (!formats(in, i < UMTS_TRCHS ? &c->t[i] : &none)) *fits = false;
	}
	c->pch = have & 1;
	if (c->pch) skip(in, 1 + 8 + 2 + 1);
	*fach = c->trchs > c->pch;
	*fits &= c->tfcs && c->trchs <= UMTS_TRCHS && (tfci || c->tfcs == 1);
	for (unsigned j = 0; j < c->tfcs && *fits; j++) for (unsigned i = 0, v = ctfc[j]; i < c->trchs; v /= c->t[i++].tfs) c->tfc[j][i] = (uint8_t)(v % c->t[i].tfs);
	return !in->truncated;
}

int umts_si_sccpch(const struct umts_si *s, bool pch, uint64_t who, struct umts_sccpch *out)
{
	struct rrc_bits all = block(s, SIB5), *const in = &all;
	if (!sib5(in, NULL)) return -EBADMSG;
	const unsigned listed = F(4) + 1;
	const size_t first = in->pos;
	bool fach, fits;
	for (unsigned round = 0, k = 0, want = 0; round < 2; round++, in->pos = first) {	/* first how many there are; what one leaves out is as in the one before */
		memset(out, 0, sizeof(*out));
		for (unsigned n = 0, at = 0; n < listed; n++) {
			if (!common(in, out, &fach, &fits)) return -EBADMSG;
			if (!(pch ? out->pch : fach)) continue;
			if (round && at++ == want) return out->of = (uint8_t)k, fits ? 0 : -ENOTSUP;
			k += !round;
		}
		if (!k) return -EBADMSG;
		want = (unsigned)(who % k);
	}
	return -EBADMSG;
}

/* A whole block of kind k is in the store. */
static void whole(struct umts_si *s, int k)
{
	struct rrc_bits all = block(s, k), *const in = &all;
	if (k == MIB) {
		const uint8_t tag = (uint8_t)(1 + ((unsigned)s->store[0] >> 4 & 7U));
		if (tag != s->tag) s->have = 0, s->tag = tag, memset(s->next + 1, 0, UMTS_SI_KINDS - 1);	/* something has changed: all anew */
		mib(s, in);
	} else if (k == SIB1) sib1(s, in);
	else if (k == SIB3) sib3(s, in);
	else if (k == SIB5) { if ((s->strange = !sib5(in, &s->rach))) return; }
	else {
		skip(in, 3 + 1 + 6 + 4), s->persistence = (uint8_t)(F(3) + 1);
	}
	s->have |= (uint8_t)(1U << k);
}

/* size bits of a block's segment `index` (0: the first, of `count`). */
static bool segment(struct umts_si *s, unsigned type, unsigned index, unsigned count, const uint8_t *bits, unsigned size)
{
	int k = 0;
	while (k < UMTS_SI_KINDS && kinds[k] != type) k++;
	if (k == UMTS_SI_KINDS || (k && !(s->have & 1U)) || (s->have >> k & 1U && k != MIB)) return false;	/* the master block first: its tag says whose the others are */
	if (!index) s->next[k] = 0, s->of[k] = (uint8_t)count, s->bits[k] = 0, memset(s->store + room[k], 0, room[k + 1] - room[k]);
	if (index != s->next[k] || (index && index >= s->of[k])) return s->next[k] = 0, s->of[k] = 0, false;		/* one was lost: from the first again */
	for (unsigned i = 0, at = s->bits[k]; i < size; i++, at++) if (at < 8U * (room[k + 1] - room[k])) s->store[room[k] + at / 8] |= (uint8_t)(bits[i] << (7 - at % 8));
	s->bits[k] = (uint16_t)(s->bits[k] + size);
	if (++s->next[k] < s->of[k]) return false;
	s->next[k] = 0, s->of[k] = 0;
	const uint8_t before = s->have;
	whole(s, k);
	return s->have != before;
}

bool umts_si_block(struct umts_si *s, const uint8_t bits[246])
{
	/* What a block holds, by its number: ends of a block, whole ones, the beginning of one; their data has its length before it, but for the four whose data fills it */
	static const uint8_t parts[11] = {0, 4, 2, 1, 1 | 4, 1 | 8, 1 | 8 | 4, 8, 8 | 4, 8, 1};
	unsigned at = 11;
	bool news = false;
#define N(n) ({ unsigned v = 0; for (unsigned i = 0; i < (n) && at < 246; i++) v = v << 1 | bits[at++]; v; })
	const unsigned form = N(4), what = form < 11 ? parts[form] : 0, filled = form == 9 ? 226 : form == 1 || form == 2 || form == 10 ? 222 : 0;
	for (unsigned part = 1; part <= 8; part = part == 1 ? 2 : part == 2 ? 8 : part == 8 ? 4 : 16) {		/* in this order in the message */
		for (unsigned n = !(what & part) ? 0 : part == 8 && !filled ? N(4) + 1 : 1; n; n--) {
			const unsigned type = N(5), number = part == 8 ? 0 : N(4), size = filled ? filled : N(8) + 1;
			if (at + size > 246) return news;
			news |= segment(s, type, part & 3 ? number + 1 : 0, part == 4 ? number + 1 : 1, bits + at, size);
			at += size;
		}
	}
#undef N
	return news;
}
