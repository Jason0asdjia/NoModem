/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See dect_link.h. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "dect_link.h"
#include "lte_phy_internal.h"
#include "sdr_os.h"

#define P sdr_console_printf
enum {
	subslot = 50000, frame_subslots = 48, us = 240, second = 100 /* frames */,
	ours = 2,		/* the length of what we send, but data */
	place = 20000,		/* 5.3.1: a random access begins at a multiple of STF and GI */
	capture = 16380, around = 45 /* us before and behind a packet */, turn = 150 /* us to turn and arm; measured: 36 to 39 for the turn */,
	/* The fixed side's places: up and down in an even frame, the random access in the odd one. Measured on the chip: 3 to 5 ms to read a packet,
	 * 1 to 3 to build one. So what one side sends is answered in the other's next packet, and both know what to repeat before they build the
	 * next one. */
	up_at = 3, down_at = 45, access_at = 8, access_length = 5, pair = 2, beacon_every = 10,
	answer_after = 24 + 7,		/* from a request's start, in subslots */
	off_most = 500,			/* Hz: a longer drift from the other's carrier sets our LO anew */
	lost_after = 2 * second,
};
static const float way_us = 8.3f;	/* from one board's DAC to another's capture, as in the 4G cell: the portable side sends that much early */

static uint64_t at(const struct dect_link *l, uint32_t frame, int place)
{
	const int64_t t = ((int64_t)(int32_t)(frame - l->base) * frame_subslots + place) * subslot;
	return l->t0 + (uint64_t)(t + t * l->slip / 1000000000);
}

/* Every second symbol of what l->out holds, on either core. */
struct half { struct dect_link *l; int first, symbols, bank; };
static void half(void *arg)
{
	const struct half *const h = arg;
	uint32_t *const banks[3] = {dect_air_bank(h->bank), dect_air_bank(2)};	/* data goes on in bank 2 */
	for (int s = h->first; s < h->symbols; s += 2) dect_send_symbol(&h->l->out, s, banks, DECT_AIR_HOLE, h->l->room + h->first * DECT_ROOM);
}
/* The packet of a kind into a bank. */
static void build(struct dect_link *l, enum dect_what what, int bank)
{
	uint8_t control[10], block[DECT_BYTES];
	const int type = dect_mac_make(&l->mac, what, control, block);
	if (bank == 1) l->piece = what == DECT_DATA && !(control[0] >> 5);
	const int n = dect_send(&l->out, control, type, l->mac.network, block, l->mac.fixed ? -l->residual_hz : l->hz, l->work);
	struct half here = {l, 0, n, bank}, there = {l, 1, n, bank};
	const bool both = sdr_phy_worker_start() == 0 && sdr_phy_worker_submit_if_idle(half, &there);
	half(&here);
	both ? sdr_phy_worker_join() : half(&there);
	l->words[bank] = dect_send_words(n, 0, DECT_AIR_HOLE), l->tail = dect_send_words(n, 1, DECT_AIR_HOLE);
}
static bool fire(struct dect_link *l, int bank, uint64_t when)
{
	const int words = l->words[bank];
	l->words[bank] = 0;
	if (!l->mac.fixed) when -= (uint64_t)(way_us * us);
	const bool good = words && dect_air_send(bank, words, bank == 1 ? l->tail : 0, when) == 0;
	l->n.sent += good, l->n.late += words && !good;
	if (good && bank == 1 && l->piece) l->mac.held = true;
	/* No time to read and build all this: shorter ones for a while, and next something that only asks the other side for less. What was never sent is
	 * cut anew. */
	if (words && !good && bank == 1 && l->piece) l->mac.brief = true, l->mac.tight = 50, l->doubt += 1.5f, l->mac.on_way &= l->mac.tries > 1;
	return good;
}

/* A capture for a packet of `length` subslots that begins at `when`, up to `more` us later. */
static bool hear(struct dect_link *l, uint64_t when, int length, int more, uint64_t *first)
{
	int count = 16 * (2 * around + more) + length * (subslot * 16 / us);
	if (count > capture) count = capture;
	l->latest = count - length * (subslot * 16 / us) + 1300;	/* where it can begin, and its first symbol */
	l->in = (struct dect_heard){.count = count};
	return dect_air_hear(when - around * us, count, &l->in.words, first) == 0;
}
/* 6.2.2: the fastest MCS we read with less than 10 % of errors, from the SNR and from what became of the last packets. */
static void judge(struct dect_link *l, float snr, bool good)
{
	static const float needs[] = {3, 5, 8, 11, 14};	/* dB, measured on a PC with 1.5 to spare */
	l->usual = l->usual ? l->usual + 0.1f * (snr - l->usual) : snr;
	l->doubt = fmaxf(-2, fminf(12, l->doubt + (good ? -0.1f : 0.9f)));
	l->mac.cqi = 1;		/* never less: the most robust one is the last to try */
	for (int k = 1; k < 5; k++) l->mac.cqi += l->usual - l->doubt > needs[k];
}
/* What is in it. *begins: the packet's first sample. looks: at how many places that look like a beginning; but: not this kind; one where a packet is due, the time is short. */
static enum dect_what read(struct dect_link *l, uint64_t first, uint64_t *begins, int looks, enum dect_what but)
{
	struct dect_heard *const h = &l->in;
	uint8_t block[DECT_BYTES];
	for (int from = 0; looks-- && dect_find(h, from, l->latest, l->work); from = (int)h->start + 1000) {
		l->saw |= 1;
		const int type = dect_control(h, l->work, l->room);
		if (!type || (l->mac.network && h->control[1] != (uint8_t)l->mac.network) || (type == 2 && !l->mac.network)) continue;
		l->saw |= 2;
		const int size = dect_block(h, type == 1 ? h->control[1] : l->mac.network, block, l->work, l->room);
		l->n.bad += !size;
		if (type == 2) judge(l, h->snr, size), dect_mac_answer(&l->mac, h->control, size);
		const enum dect_what what = size ? dect_mac_heard(&l->mac, type, h->control, block, size) : DECT_NOTHING;
		l->saw |= size ? what == DECT_BEACON ? 12 : 4 : 0;
		if (what == DECT_NOTHING || what == but) continue;
		*begins = first + (uint64_t)(h->start * (us / 16.0f));
		l->level = h->level, l->snr = h->snr;
		return what;
	}
	return DECT_NOTHING;
}

/* Is there something to send? Now and then also without, so that the other side knows we are here. */
static bool wants(const struct dect_link *l, uint32_t *idle)
{
	return (l->mac.waiting && !l->mac.held) || l->mac.answer || l->load || ++*idle % 10 == 0;
}

void dect_link_fixed(struct dect_link *l)
{
	struct dect_mac *const m = &l->mac;
	uint32_t heard = 0, idle = 0;
	uint64_t first, begins;
	m->fixed = true, m->linked = false, m->beacon_every = beacon_every;
	m->rach.start = access_at, m->rach.length = access_length, m->rach.every = pair, m->rach.from = 1, m->rach.half = true, m->rach.window = 16, m->rach.cw_min = 8, m->rach.cw_max = 256;
	m->share.down = down_at, m->share.up = up_at, m->share.down_length = m->share.up_length = DECT_LONGEST, m->share.every = pair;
	l->slip = l->ppb, l->base = 0, l->t0 = dect_air_now() + 20000 * us;
	build(l, DECT_BEACON, 2);
	for (l->frame = 0; !l->stop; l->frame += pair) {
		const uint32_t f = l->frame;
		if (l->words[2]) m->n.beacons += fire(l, 2, at(l, f, 0));
		if (m->linked) {
			const uint64_t due = at(l, f, m->share.up);
			const bool there = hear(l, due, m->share.up_length, 0, &first);
			m->held = false;	/* its answer would be in here */
			const enum dect_what what = there ? read(l, first, &begins, 1, DECT_NOTHING) : DECT_NOTHING;
			if (what == DECT_DATA) heard = f, l->hz = l->in.hz, l->late_us = (float)(int64_t)(begins - due) / us;
			if (what == DECT_RELEASE || f - heard > lost_after) m->linked = false, l->n.drops++, P("dect: %08lx is gone\n", (unsigned long)m->peer);
		}
		if (l->poll) l->poll(l);
		if (m->linked && wants(l, &idle)) {
			build(l, DECT_DATA, 1);
			(void)fire(l, 1, at(l, f, m->share.down));
		}
		/* The beacon, or our crystal: then nobody is heard this once. The time stays. */
		if ((f + pair) % beacon_every == 0) m->sfn = (uint8_t)(f + pair), build(l, DECT_BEACON, 2);
		else if (labs((long)(l->wanted - l->ppb)) >= 100 && dect_air_tune(l->wanted, &l->residual_hz) == 0) {
			l->t0 = at(l, f, 0), l->base = f, l->slip = l->ppb = l->wanted, l->n.tunes++;
			continue;
		}
		/* The capture is a little shorter than the random access: its first and last places in turns. */
		const uint64_t opens = at(l, f + 1, access_at) + (f / pair % 2 ? access_length * subslot + 2 * around * us - capture * 15 : 0);
		if (hear(l, opens, ours, (access_length - ours) * subslot / us, &first) && read(l, first, &begins, 2, DECT_NOTHING) == DECT_REQUEST) {
			m->share.sfn = (uint8_t)(f + pair);
			build(l, DECT_RESPONSE, 1);
			uint64_t when = begins + answer_after * subslot;
			while (when < dect_air_now() + 2 * turn * us) when += subslot;
			const bool sent = fire(l, 1, when);
			l->n.links++, heard = f;
			P("dect: %08lx joins, %.1f dB, answer %s %lu subslots behind the request\n", (unsigned long)m->peer, (double)l->snr, sent ? "sent" : "TOO LATE", (unsigned long)((when - begins) / subslot));
		}
	}
}

/* The portable side follows the other's packets: `when` is where one was expected. */
static void follow(struct dect_link *l, uint64_t begins, uint64_t when, bool new)
{
	const uint32_t f = l->frame;
	const int64_t off = (int64_t)(begins - when);
	/* The mean of all since the last tune, later of the last 20: one packet may be far off if the signal comes twice. */
	l->seen = new ? 1 : l->seen < 20 ? l->seen + 1 : 20;
	l->hz += (l->in.hz - l->hz) / (float)l->seen;
	l->late_us = (float)off / us;
	l->t0 = at(l, f, 0) + (uint64_t)(new ? off : off / 2), l->base = f;
	/* The same crystal makes our clock and our carrier: what the other's carrier is off says how long its frames are for us. */
	l->slip = l->ppb - (int32_t)lroundf((l->hz + l->residual_hz) / (float)l->khz * 1e6f);
}

/* Our LO onto the other's carrier, if it has drifted too far: shifting ours by numbers alone leaves the mixers' unwanted products beside the signal.
 * The PLL's steps leave up to 571 Hz, which is no drift. 5 ms, in which nothing is built: not more than once a second. */
static bool retune(struct dect_link *l, float most)
{
	if (fabsf(l->hz + l->residual_hz) <= most || (most > 0 && l->frame - l->tuned < second) || dect_air_tune(l->slip, &l->residual_hz)) return false;
	l->ppb = l->slip, l->hz = -l->residual_hz, l->tuned = l->frame, l->n.tunes++;
	return true;
}

/* The level of every step-th of `count` samples, without what stands still; holes: more of them that the receiver did not write. */
static float loudness(const uint32_t *w, int count, int step, int *holes)
{
	int re = 0, im = 0, e = 0;
	for (int n = 0; n < count; n += step) {
		if (w[n] == DECT_AIR_NONE) {
			++*holes;
			continue;
		}
		const int i = (int32_t)(w[n] << 12) >> 22, q = (int32_t)(w[n] << 22) >> 22;
		re += i, im += q, e += i * i + q * q;
	}
	const float all = (float)(count / step), a = (float)re / all, b = (float)im / all;
	return sqrtf(fmaxf((float)e / all - a * a - b * b, 0));
}
/* Nobody else sends? 83 us of listening as late as our turn allows: the standard wants it until the packet's start. */
static bool is_free(struct dect_link *l, uint64_t when)
{
	enum { listen = 1340 };
	uint64_t first;
	const uint32_t *w;
	if (dect_air_hear(when - (turn + 84) * us, listen, &w, &first)) return false;
	int holes = 0;
	const float now = loudness(w, listen, 2, &holes);
	if (now < l->quiet || l->quiet <= 0) l->quiet = now;
	return now < 2 * l->quiet + 4 || (l->n.busy++, false);
}

/* 5.3.3: how many of its possible starts a random access lets pass, by chance. */
static void back_off(struct dect_link *l, bool unanswered)
{
	const int least = l->mac.rach.cw_min, most = l->mac.rach.cw_max;
	l->window = !unanswered ? least : l->window ? 2 * l->window : 8;
	if (l->window > most) l->window = most > least ? most : least;
	l->pass = (int)(esp_random() % (uint32_t)(l->window + 1));
}

/* What goes by random access in frame f, if it is our turn there, and an answer if there is one. */
static enum dect_what ask(struct dect_link *l, uint32_t f, enum dect_what what, uint64_t *begins)
{
	const struct dect_mac *const m = &l->mac;
	const int room = (m->rach.length - ours) * subslot / place + 1;
	if (l->pass >= room) return l->pass -= room > 0 ? room : 0, DECT_NOTHING;
	const uint64_t when = at(l, f, m->rach.start) + (uint64_t)l->pass * place;
	build(l, what, 1);
	if (when < dect_air_now() + 2 * (turn + 84) * us) return DECT_NOTHING;	/* the next time */
	if (!is_free(l, when)) return l->pass = (int)(esp_random() % (uint32_t)(l->window + 1)), DECT_NOTHING;
	if (!fire(l, 1, when) || what != DECT_REQUEST) return DECT_NOTHING;
	/* The answer may begin anywhere within a frame (6.4.3.4, header format 001). A capture over all three banks, without a gap, holds what begins in 11
	 * subslots: first the last ones of the window that the beacon names, since nobody answers at once, every third time its first ones. All of it is
	 * read from the first loud place on: there may be a beacon before the answer. What lies between two captures is lost. */
	enum { part = 2040, before = 4200 /* a run's end may hide the beginning */, step = capture - ours * (subslot / 15) };
	enum dect_what got = DECT_NOTHING;
	struct esp_sdr_rx_span all;
	const int later = l->n.tries++ % 3 == 2 || m->rach.window < 11 ? 0 : m->rach.window - 11;
	uint64_t opens = when + (uint64_t)((m->rach.half ? 24 : ours + 2) + later) * subslot - around * us;
	const uint64_t end = when + (24 + frame_subslots) * subslot;
	int tries = 0, failed = 0, loud = 0;
	float loudest = 0;
	l->saw = l->holes = 0;
	dect_air_clear();
	while (got == DECT_NOTHING && opens < end) {
		tries++;
		if (dect_air_long(opens, &all)) {	/* late, or a gap at a bank's end */
			failed++, opens = dect_air_now() + 260 * us;
			continue;
		}
		int first = -1, n = 0;
		for (unsigned s = 0; s < all.segs; n += (int)all.seg[s++].count)
			for (int k = 0; k + part <= (int)all.seg[s].count; k += part) {
				const float level = loudness(all.seg[s].words + k, part, 6, &l->holes);
				if (level > loudest) loudest = level, loud = (int)((all.t0 + (uint64_t)(n + k) * 15 - when) / subslot);
				if (first < 0 && level > 1.17f * l->quiet) first = n + k;
			}
		/* Pieces of it in bank 0, which the first run leaves behind: each new end comes from the other banks. */
		uint32_t *const bank = dect_air_bank(0);
		const int last = (int)all.count - capture;
		int from = first < before ? 0 : first - before < last ? first - before : last;
		for (int on = capture; first >= 0 && on > 0; from += on = from + step < last ? step : last - from) {
			memmove(bank, bank + (on < capture ? on : 0), (size_t)(capture - on) * 4);
			esp_sdr_rx_span_copy(&all, (size_t)(from + capture - on), (size_t)on, bank + capture - on);
			l->in = (struct dect_heard){.count = capture, .words = bank}, l->latest = step + 1300;
			if ((got = read(l, all.t0 + (uint64_t)from * 15, begins, 8, DECT_BEACON)) != DECT_NOTHING) break;
		}
		opens = dect_air_now() + 60 * us;
	}
	if (got == DECT_NOTHING) P("dect: request %lu: no answer; captures %d, failed %d, loudest %.1f at %d subslots, quiet %.1f, not written %d; saw %d (1 a beginning, 2 a header, 4 a block, 8 a beacon)\n", (unsigned long)l->n.tries, tries, failed, (double)loudest, loud, (double)l->quiet, 6 * l->holes, l->saw);
	back_off(l, got == DECT_NOTHING);
	return got;
}

bool dect_link_portable(struct dect_link *l, int seconds)
{
	struct dect_mac *const m = &l->mac;
	uint64_t first, begins = 0;
	m->fixed = m->linked = false, m->peer = 0, l->words[1] = 0;
	const uint64_t end = dect_air_now() + (uint64_t)seconds * 1000000 * us;
	do {
		if (l->poll) l->poll(l);
		if (l->stop || dect_air_now() > end) return false;
		/* By chance, or the captures could keep step with the beacon and miss it for good. */
	} while (!hear(l, dect_air_now() + (400 + esp_random() % 1024) * us, ours, 1000, &first) || read(l, first, &begins, 4, DECT_NOTHING) != DECT_BEACON);
	l->frame = l->base = m->sfn, l->slip = l->ppb, l->t0 = begins - (uint64_t)m->frame_offset * subslot;
	follow(l, begins, begins, true);
	(void)retune(l, 0);
	back_off(l, false);
	const int length = l->in.shape.subslots;
	uint32_t beacon = l->frame, shares = 0, heard = 0, idle = 0;
	P("dect: beacon of %08lx in network %08lx, frame %u, %.1f dB, carrier %.0f Hz, every %u frames\n", (unsigned long)m->peer, (unsigned long)m->network, m->sfn, (double)l->snr, (double)l->in.hz, m->beacon_every);
	for (;; l->frame++) {
		while (at(l, l->frame, 0) < dect_air_now() + 2 * turn * us) l->frame++;	/* what was missed is missed */
		const uint32_t f = l->frame;
		if (l->stop) {
			if (m->linked) (void)ask(l, f + m->rach.every - (f - beacon - m->rach.from) % m->rach.every, DECT_RELEASE, &begins);
			return true;
		}
		const bool shared = m->linked && m->share.every && (int32_t)(f - shares) >= 0 && (f - shares) % m->share.every == 0, early = m->share.up < m->share.down;
		if ((f - beacon) % m->beacon_every == 0) {
			const uint64_t due = at(l, f, m->frame_offset);
			const bool there = hear(l, due, length, 0, &first);
			if (shared && early) (void)fire(l, 1, at(l, f, m->share.up));	/* reading can wait */
			if (there && read(l, first, &begins, 1, DECT_NOTHING) == DECT_BEACON) follow(l, begins, due, false), beacon = f;
			else l->n.missed++;
			if (!m->linked) (void)retune(l, off_most);
		} else if (shared && early) (void)fire(l, 1, at(l, f, m->share.up));
		if (f - beacon > lost_after && f - beacon > 4U * m->beacon_every) {
			l->n.drops += m->linked;
			P("dect: the beacon is gone\n");
			return true;
		}
		if (shared) {
			const uint64_t due = at(l, f, m->share.down);
			const bool there = hear(l, due, m->share.down_length < 4 ? m->share.down_length : 4, 0, &first);
			m->held = false;	/* the answer to what went out before it would be in here */
			if (!early) (void)fire(l, 1, at(l, f, m->share.up));
			if (there && read(l, first, &begins, 1, DECT_NOTHING) == DECT_DATA) follow(l, begins, due, false), heard = f;
			if (f - heard > lost_after) m->linked = false, l->n.drops++, P("dect: nothing more from %08lx\n", (unsigned long)m->peer);
			if (l->poll) l->poll(l);
			if (!retune(l, off_most) && wants(l, &idle)) build(l, DECT_DATA, 1);	/* no time for both: the other side repeats */
		} else if (f != beacon && (int32_t)(f - beacon - m->rach.from) >= 0 && (f - beacon - m->rach.from) % m->rach.every == 0 && (!m->linked || (!m->share.every && m->waiting))) {
			const enum dect_what what = ask(l, f, m->linked ? DECT_DATA : DECT_REQUEST, &begins);
			if (what == DECT_RESPONSE)	/* the frame named, or that of the answer */
				shares = f + (m->share.sfn >= 0 ? (uint8_t)(m->share.sfn - f) : (uint32_t)((begins - at(l, f, 0)) / (frame_subslots * subslot))), heard = f, l->n.links++, P("dect: linked after %lu requests, places %u down and %u up every %u frames\n", (unsigned long)l->n.tries, m->share.down, m->share.up, m->share.every);
			if (what == DECT_REFUSED) return P("dect: refused\n"), true;
			if (l->poll) l->poll(l);
		} else dect_air_wait(at(l, f + 1, 0) - 4 * turn * us);	/* well before the limit above: it wakes a little late */
	}
}
