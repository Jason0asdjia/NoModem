/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_connect.h. 38.213 9.2.1, 10.1, 38.214 6.1, 38.321 5.4. */
#include "sdkconfig.h"
#if CONFIG_LTE_NETIF_ALLOW_TX
#include <errno.h>
#include <math.h>
#include <string.h>

#include <esp_sdr/esp_sdr.h>

#include "nr_connect.h"
#include "sdr_os.h"

enum { fix_slots = 50, idle_slots = 500, ask_slots = 100, beg_slots = 20, lost_slots = 3000, tick_slots = 10, most_calls = 10 };

static int first_message(void *context, uint8_t *mac, size_t size)
{
	uint8_t dice[5];
	sdr_random_fill(dice, sizeof(dice));
	return nr_ue_msg3(context, dice, mac, size);
}
static int here_i_am(void *context, uint8_t *mac, size_t size)
{
	const struct nr_connection *c = context;
	return nr_ue_crnti(mac, size, c->crnti);
}

/* The next answer, request (r NULL) or report with the power the cell wants. */
static void loud(const struct nr_connection *c, const struct nr_place *o, const struct nr_periodic *r)
{
	const struct nr_air *l = c->air;
	const struct nr_ded *d = &c->ue->ded;
	nr_send_with(l, d, c->most, c->answer_db + (r ? nr_camp_report_dbm(&l->camp, d, r, l->dbm) : nr_camp_answer_dbm(&l->camp, d, o, l->dbm)));
}

/* A power command (38.213 tables 7.1.1-1, 7.2.1-1); at the limit it goes no higher. */
static void command(float *sum, int tpc, bool full)
{
	static const int8_t step[4] = {-1, 0, 1, 3};
	if (!full || tpc < 2) *sum += step[tpc & 3];
}

static bool asks_in(const struct nr_connection *c, int n) { return c->own.every && (c->air->sfn0 * 10 + n) % c->own.every == c->own.offset; }

/* A scheduling request in slot n. */
static void beg(struct nr_connection *c, int n)
{
	static const size_t whole[3] = NR_FRAME_WORDS;
	struct nr_air *l = c->air;
	nr_answer_for(l);
	nr_radio_answer.slot = n % 10, nr_radio_answer.own = &c->own.place[c->own.places], nr_radio_answer.ack = false;
	nr_radio_request();
	loud(c, nr_radio_answer.own, NULL);
	if (nr_send(l, l->camp.up_lo_mhz, whole, nr_send_cycle(l, n, c->advance))) c->n.late++;
	c->n.requests++, c->begged++, c->ordered = n;
}

/* Channel report i in slot n. */
static void report(struct nr_connection *c, int n, const struct nr_periodic *r)
{
	struct nr_air *l = c->air;
	const struct nr_sib1 *s = &l->camp.sib;
	const struct nr_ded *d = &c->ue->ded;
	const struct nr_pusch p = {.report = true, .pci = l->camp.pci, .slot = n % 10, .prb = r->prb, .prbs = r->prbs, .symbol = r->symbol, .symbols = r->symbols, .tbs = r->bits,
				   .base = s->up_carrier + s->up.prb, .rnti = c->crnti, .data = d->pusch.id + 1, .pilots = d->pusch.a.id[0] + 1};
	const uint16_t says = nr_camp_report(r, l->noise_db, l->dbm, l->camp.ssb);
	const uint8_t value[2] = {(uint8_t)(says >> 8), (uint8_t)says};
	const int mhz = nr_send_lo(l, &p);
	size_t counts[3];
	if (nr_radio_msg3(&p, value, 1000 * mhz, l->camp.up_khz, nr_air_up_hz(l, mhz), counts)) return;
	loud(c, NULL, r);
	if (nr_send(l, mhz, counts, nr_send_cycle(l, n, c->advance))) c->n.late++;
	c->n.told++;
}

/* What the radio makes of the settings: its places and control region, or the look over a wide carrier. 0, or -1: more than it can do. */
static int settle(const struct nr_ded *d, const struct nr_sib1 *s, struct nr_own *own, struct nr_look *look, bool *wide)
{
	const int rc = nr_camp_own(d, own);
	*wide = !rc && d->there && own->region < 0 && !nr_look_set(look, d, s);
	return rc || (d->there && own->region < 0 && !*wide) ? -1 : 0;
}
static bool can(void *context, const struct nr_ded *d)	/* only a proposal yet: nothing changes */
{
	const struct nr_connection *c = context;
	struct nr_own own;
	struct nr_look look;
	bool wide;
	return !settle(d, &c->air->camp.sib, &own, &look, &wide);
}

/* SIB1's order keeps the time while nothing comes for us, and the frequency also while much does: 20 to 40 Hz a second, 500 are too many. True: slot n
 * went by for it. */
static bool follow(struct nr_air *l, int n, int slots)
{
	static uint8_t block[NR_BLOCK];
	struct nr_run r = {0};
	if ((n - l->fixed <= slots && n - l->tuned <= 4 * slots) || (l->sfn0 * 10 + n) % 20 != l->camp.sib1_slot) return false;
	nr_camp_region(&l->camp, -1);
	(void)nr_air_slot(l, n, 0xffff, NR_SI, NULL, NULL, &r, block);
	return true;
}

int nr_connection_idle(struct nr_connection *c)
{
	enum { ahead = 4 };	/* slots: a sleep takes 1 to 2 */
	struct nr_air *l = c->air;
	static uint8_t block[NR_BLOCK];
	struct nr_run r = {0};
	nr_camp_region(&l->camp, -1);
	for (int n = nr_air_next(l, 110), end = n + ahead; n < end; n++) {
		if (n - l->fixed > lost_slots) return -ETIMEDOUT;
		if (nr_camp_page_here(&l->camp, nr_ue_id(c->ue), (l->sfn0 + n / 10) % 1024)) {	/* any slot of the frame: which one is this beam's the phone need not know */
			memset(nr_radio_soft, 0, NR_SOFT);
			return nr_air_slot(l, n, 0xfffe, NR_PG, nr_radio_soft, NULL, &r, block) > 0 && nr_ue_paged(c->ue, block, (size_t)r.d.tbs / 8);
		}
		if (follow(l, n, idle_slots)) return 0;
	}
	sdr_sleep_ms(1);
	return 0;
}

int nr_connect(struct nr_connection *c, int tries)
{
	int rc = -ETIMEDOUT;
	c->ue->can = can, c->ue->context = c;
	c->own = (struct nr_own){.region = -1};
	nr_camp_region(&c->air->camp, -1);
	for (int before = 0; before < tries; before++) {
		c->n.accesses++;
		c->access = (struct nr_access){.before = before, .most = c->most, .fill = first_message, .context = c->ue};
		nr_access(c->air, &c->access);
		c->slot = nr_air_next(c->air, 0);
		if (c->access.step != NR_AT_ANSWER) {
			if (c->access.error) rc = c->access.error;
			continue;
		}
		rc = nr_ue_msg4(c->ue, c->access.block, (size_t)c->access.bytes, (uint32_t)c->slot);
		if (rc != 1) {
			rc = rc ? rc : -EAGAIN;
			continue;
		}
		c->crnti = (uint16_t)c->access.rar.tc_rnti, c->advance = c->access.rar.advance;
		c->down_any = (uint16_t)(1U << c->access.dci.harq), c->down_ndi = (uint16_t)(c->access.dci.ndi << c->access.dci.harq), c->up_any = 0, c->wide = false, c->held = 0, c->vain = c->begged = 0, c->ordered = c->timed = c->slot, c->called = false;
		c->changes = (uint8_t)(c->ue->ded_changes + 1U);	/* look at them */
		c->up_db = c->answer_db = c->access.more_db;
		return 0;
	}
	return rc;
}

static int since_us(const struct nr_connection *c, int n) { return (int)((int64_t)(sdr_cycles64() - nr_air_cycle(c->air, n + 1)) / 240); }

/* An uplink order of slot n: a new block, or the last one again. */
static void send_block(struct nr_connection *c, int n, const struct nr_dci *d)
{
	struct nr_air *l = c->air;
	const struct nr_sib1 *s = &l->camp.sib;
	const struct nr_ded *e = &c->ue->ded;
	const struct nr_order *o = c->wide ? &c->look.order : NULL;	/* else DCI 0_0: the first pilots' identity, two additional pilots */
	const struct nr_time *t = e->pusch.times ? e->pusch.time : s->pusch;
	if (d->row >= (e->pusch.times ? e->pusch.times : s->npusch)) return (void)c->n.odd++;
	t += d->row;
	const struct nr_dmrs *m = t->type_b ? &e->pusch.b : &e->pusch.a;
	const int at = n + t->k;
	struct nr_pusch p = {.pci = l->camp.pci, .slot = at % 10, .prb = d->prb, .prbs = d->prbs, .symbol = t->symbol, .symbols = t->symbols, .first_pilot = l->camp.first_pilot, .mcs = d->mcs, .rv = d->rv,
			     .base = s->up_carrier + s->up.prb, .type_b = t->type_b, .rnti = c->crnti, .seed = o ? o->seed : 0, .fewer = o ? 2 - m->pos : 0, .data = e->pusch.id + 1};
	p.pilots = m->id[p.seed] + 1;
	if (o ? o->data && !o->csi && o->ports == 2 /* port 0, no data between the pilots */ : !d->hop && !s->transform_precoding) p.tbs = d->mcs == 29 || d->mcs == 30 ? 8 * c->up_bytes : nr_pusch_size(&p);
	const int bytes = p.tbs / 8, mhz = nr_send_lo(l, &p);
	const uint16_t bit = (uint16_t)(1U << d->harq);
	size_t counts[3];
	c->ordered = n, c->vain = c->begged = 0;
	const bool again = (c->up_any & bit) && d->ndi == !!(c->up_ndi & bit);
	if (!nr_pusch_fits(&p) || bytes > (int)sizeof(c->up) - 2 || (!again && d->mcs > 28) || (again && (d->harq != c->up_harq || bytes != c->up_bytes))) {	/* only the last block is kept */
		c->n.odd++, c->n.reports += c->wide && c->look.order.csi;
		return;
	}
	const float most = nr_send_most(l, e, c->most), plain = nr_camp_block_dbm(&l->camp, e, p.prbs, l->dbm);
	command(&c->up_db, d->tpc, plain + c->up_db >= most);
	const float room = most - plain - c->up_db;
	c->ue->link.most_dbm = (int8_t)most, c->ue->link.headroom_db = (int8_t)fmaxf(-40, fminf(60, floorf(room)));
	if (!again) (void)nr_ue_ul(c->ue, c->up, (size_t)bytes, (uint32_t)n);
	c->up_any |= bit, c->up_ndi = (uint16_t)((c->up_ndi & ~bit) | (d->ndi ? bit : 0)), c->up_harq = (uint8_t)d->harq, c->up_bytes = bytes;
	*(again ? &c->n.again : &c->n.orders) += 1;
	if (nr_radio_msg3(&p, c->up, 1000 * mhz, l->camp.up_khz, nr_air_up_hz(l, mhz), counts)) return;
	const int us = since_us(c, n);
	if (us > c->n.up_us) c->n.up_us = us;
	nr_send_with(l, e, c->most, most - room);
	if (nr_send(l, mhz, counts, nr_send_cycle(l, at, c->advance))) c->n.late++;
}

int nr_connection_step(struct nr_connection *c)
{
	static const size_t whole[3] = NR_FRAME_WORDS;
	static uint8_t block[NR_BLOCK];
	struct nr_air *l = c->air;
	const struct nr_sib1 *s = &l->camp.sib;
	const int up = l->camp.up_lo_mhz;
	struct nr_run r = {.held = c->held};
	int n = nr_air_next(l, 110);
	if (n / tick_slots != c->slot / tick_slots) nr_ue_tick(c->ue, (uint32_t)n);
	c->slot = n;
	if (c->changes != c->ue->ded_changes) {
		c->changes = c->ue->ded_changes;
		if (settle(&c->ue->ded, s, &c->own, &c->look, &c->wide)) c->own = (struct nr_own){.region = -1}, c->n.error = -ENOTSUP;	/* can() has said so before */
	}
	nr_camp_region(&l->camp, c->own.region);
	if (c->ue->released || c->ue->state == NR_UE_IDLE) return -ECONNRESET;
	if (n - l->fixed > lost_slots) return -ETIMEDOUT;
	if (follow(l, n, fix_slots)) return 0;
	const bool waiting = c->ue->state != NR_UE_REFUSED && nr_ue_waiting(c->ue);	/* refused: only what the cell orders */
	const bool timed = !c->ue->ded.timing_ms || n - c->timed < c->ue->ded.timing_ms;	/* else only a random access may go out (38.321 5.2) */
	const bool begs = c->own.every && c->begged < c->own.tries && timed && !c->called;	/* used up: a random access (38.321 5.4.4) */
	for (int k = 2; waiting && begs && k < 4; k++)
		if (asks_in(c, n + k) && n + k - c->ordered >= beg_slots) {
			beg(c, n + k);
			return 0;
		}
	for (int k = 2; k < 4; k++)
		for (const struct nr_periodic *t = c->own.report; t < c->own.report + 2; t++)
			if (timed && t->every && (l->sfn0 * 10 + n + k) % t->every == t->offset) {
				report(c, n + k, t);
				return 0;
			}
	if (c->called || (waiting && !begs && n - c->ordered > ask_slots)) {
		nr_camp_region(&l->camp, -1);
		/* The cell answered the last one but had no order for our number: it has let it go. */
		if (c->vain++ == most_calls || (c->vain > 1 && c->access.step == NR_AT_MSG3)) return -ETIMEDOUT;
		c->n.asked++;
		c->access = (struct nr_access){.before = c->vain - 1, .most = c->most, .fill = here_i_am, .context = c, .connected = true};
		nr_access(l, &c->access);
		if (c->access.step == NR_AT_MSG3) c->up_db = c->answer_db = c->access.more_db, c->advance = c->access.rar.advance, c->timed = n, c->called = false;
		c->ordered = nr_air_next(l, 0);
		return 0;
	}
	if (c->own.region >= 0) nr_look_plain(&c->look, &c->ue->ded, &l->camp.rx);
	if (c->wide) r.look = nr_look, r.user = &c->look, l->camp.rx.sch = &c->look.sch;
	nr_answer_for(l);
	nr_radio_answer.set = c->own.place, nr_radio_answer.sets = c->own.places;
	for (int k = 1; waiting && k <= 8; k++) nr_radio_answer.request |= (unsigned)asks_in(c, n + k) << k;
	const int rounds = nr_air_slot(l, n, c->crnti, NR_TC, nr_radio_soft, &nr_radio_answer, &r, block);
	if (rounds < 0 || !r.found) return 0;
	if (r.d.call) return c->called = true, 0;
	if (r.d.uplink) {
		send_block(c, n, &r.d);
		return 0;
	}
	command(&c->answer_db, r.d.tpc, nr_camp_answer_dbm(&l->camp, &c->ue->ded, nr_radio_answer.own, l->dbm) + c->answer_db >= nr_send_most(l, &c->ue->ded, c->most));
	loud(c, nr_radio_answer.own, NULL);
	if (rounds == 0) {	/* kept for the next copy; a "no", if the answer's place leaves the time to know */
		c->n.unread++;
		c->held = 1 + r.d.ndi + 2 * r.d.harq;
		if (nr_radio_answer.own && nr_radio_answer.own->start >= 10) (void)nr_send(l, up, whole, nr_send_cycle(l, n + r.d.k1, c->advance));
		return 0;
	}
	memset(nr_radio_soft, 0, NR_SOFT);
	c->held = 0;
	const int us = since_us(c, n);
	if (us > c->n.answer_us) c->n.answer_us = us;
	if (nr_send(l, up, whole, nr_send_cycle(l, n + r.d.k1, c->advance))) c->n.late++;
	const uint16_t bit = (uint16_t)(1U << r.d.harq);
	if ((c->down_any & bit) && r.d.ndi == !!(c->down_ndi & bit)) {	/* the cell did not hear the last answer */
		c->n.repeats++;
		return 0;
	}
	c->down_any |= bit, c->down_ndi = (uint16_t)((c->down_ndi & ~bit) | (r.d.ndi ? bit : 0));
	c->n.blocks++;
	struct nr_mac_in in;
	if (nr_mac_read(true, block, (size_t)r.d.tbs / 8, &in) == 0 && in.ta >= 0) c->advance += (in.ta & 63) - 31, c->timed = n;	/* 38.213 4.2 */
	const int rc = nr_ue_dl(c->ue, block, (size_t)r.d.tbs / 8, (uint32_t)n);
	if (rc) c->n.error = rc;
	return 0;
}
#endif
