/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts_core.h"

#include <errno.h>
#include <string.h>

#include "dch.h"
#include "s3_lte_sec.h"		/* wipe() */

#pragma push_macro("__must_check")
#undef __must_check
#include "milenage/milenage.h"
#pragma pop_macro("__must_check")

enum { max_failures = 3, setup_every = 400, setup_times = 4, release_every = 1000, release_times = 4, linger = 1500, page_every = 2560, page_times = 12, uia1 = 2, uea1 = 2 << 16 };

#ifndef TOWER_HOST
enum { TOWER_HOST_MTU = 576 };
#endif

static uint8_t *put(uint8_t *at, const void *from, size_t n) { return (uint8_t *)memcpy(at, from, n) + n; }
static struct umts_sub *sub(const struct umts_core *c) { return &c->subs[c->side[UMTS_PS].who]; }

/* A card's temporary numbers: the packets' side has the two top bits set, the circuits' has not (23.003 2.4). */
static void tmsi(const struct umts_core *c, unsigned side, unsigned who, uint8_t out[4])
{
	memcpy(out, c->net->tmsi, 4);
	out[0] = (uint8_t)(side ? out[0] | 0xc0 : out[0] & 0x3f), out[3] = (uint8_t)(out[3] + who);
}

static uint8_t *area(const struct umts_core *c, uint8_t *at) { return put(put(at, c->net->plmn, 3), c->net->tac, 2); }

/* Downlink */

static int send(struct umts_core *c, unsigned rb, struct umts_rrc *r)
{
	uint8_t msg[UMTS_NAS_BYTES + 16];
	r->transaction = c->transaction = (c->transaction + 1) & 3;
	const int n = umts_rrc_write(r, rb && c->link.seal.on, msg, sizeof(msg));
	return n < 0 ? n : umts_link_send(&c->link, rb, msg, (size_t)n);
}

static int nas(struct umts_core *c, unsigned side, const uint8_t *msg, size_t n)
{
	return send(c, (msg[0] & 15) == UMTS_SMS ? UMTS_SRB_LOW : UMTS_SRB_NAS, &(struct umts_rrc){.kind = UMTS_DOWNLINK_TRANSFER, .domain = (uint8_t)side, .nas = msg, .nas_size = (uint16_t)n});
}

/* The common channel is one for all phones: it lives in the first connection. */
static int common(struct umts_core *cores, const struct umts_rrc *r)
{
	uint8_t msg[128];
	const int n = umts_rrc_write(r, false, msg, sizeof(msg));
	return n < 0 ? n : umts_link_send(&cores->link, 0, msg, (size_t)n);
}

static void setup(struct umts_core *cores, struct umts_core *c, uint32_t now)
{
	(void)common(cores, &(struct umts_rrc){.kind = UMTS_SETUP, .who = c->who, .urnti = c->link.urnti, .crnti = c->link.crnti});
	c->repeats--, c->sent = now;
}

/* The connection is over, or as good as: from here on no key of it is used, and nothing it brings is believed (deliver()). */
static void end(struct umts_core *c, uint8_t state)
{
	c->state = state, c->on_dch = c->speech = c->link.fast = false, c->call = UMTS_CALL_NONE;
	for (int i = 0; i < 2; i++) wipe(c->side[i].ik, 16), wipe(c->side[i].ck, 16);
	umts_link_forget(&c->link);
}

static void over(struct umts_core *c)
{
	end(c, UMTS_FREE);
	umts_link_reset(&c->link, true);
}

/* The call's bearers (dch.h): the phone goes to the dedicated channel for them. */
static void speech(struct umts_core *c)
{
	c->call = UMTS_CALL_BEARER;
	if (!send(c, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_BEARER_SETUP, .rab = 1, .speech = true})) c->on_dch = c->speech = true;
}

static void say(struct umts_core *c, unsigned type, unsigned cause)
{
	uint8_t out[40];
	(void)nas(c, UMTS_CS, out, umts_cc(c->call_head, type, cause, true, NULL, out));
}

static void call(struct umts_core *c, const uint8_t *p, size_t n, uint32_t now)
{
	unsigned head, type, cause;
	char number[UMTS_NUMBER];
	if (!c->side[UMTS_CS].secure || !umts_cc_read(p, n, &head, &type, &cause, number)) return;
	const uint8_t ours = (uint8_t)(head ^ 8), keep = c->call_head;
	if ((type == UMTS_CC_SETUP && (c->call || c->call_off || strlen(number) < 4)) || type == UMTS_CC_EMERGENCY || (type != UMTS_CC_SETUP && (!c->call || ours != keep))) {
		/* no channel; an emergency call never, nor any short number (emergency and service numbers that the phone did not know as such): it must
		 * look elsewhere at once, and nothing here may seem to answer; a call we do not know */
		if (type != UMTS_CC_RELEASE_COMPLETE) c->call_head = ours, say(c, UMTS_CC_RELEASE_COMPLETE, type == UMTS_CC_SETUP || type == UMTS_CC_EMERGENCY ? UMTS_CC_NO_CHANNEL : UMTS_CC_NO_SUCH_CALL), c->call_head = keep;
		if (!c->call && (type == UMTS_CC_SETUP || type == UMTS_CC_EMERGENCY)) c->call = UMTS_CALL_OVER;
		return;
	}
	switch (type) {
	case UMTS_CC_SETUP:						/* any other number: the far end is the owner's */
		memcpy(c->dialled, number, sizeof(c->dialled)), c->call_head = ours;
		say(c, UMTS_CC_PROCEEDING, 0), speech(c);
		break;
	case UMTS_CC_CONFIRMED: if (c->call == UMTS_CALL_SETUP) speech(c); break;
	case UMTS_CC_ALERTING: if (c->call == UMTS_CALL_SETUP) c->call = UMTS_CALL_RINGING; break;	/* (while the bearers are set up: nothing to do) */
	case UMTS_CC_CONNECT: say(c, UMTS_CC_CONNECT_ACK, 0), c->call = UMTS_CALL_ACTIVE; break;	/* it was answered */
	case UMTS_CC_CONNECT_ACK: c->call = UMTS_CALL_ACTIVE; break;
	case UMTS_CC_DISCONNECT: say(c, UMTS_CC_RELEASE, 0), c->call = UMTS_CALL_ENDING; break;
	case UMTS_CC_RELEASE: say(c, UMTS_CC_RELEASE_COMPLETE, 0), c->call = UMTS_CALL_OVER; break;
	case UMTS_CC_RELEASE_COMPLETE: c->call = UMTS_CALL_NONE, umts_core_release(c, now); break;	/* the channel with it */
	default: break;
	}
}

int umts_core_call(struct umts_core *c, const char *to, const char *from)
{
	const int who = nr_post_box(&c->net->post, to);
	if (who < 0) return who;
	struct umts_sub *const s = &c->subs[who];
	if (c->call_off || c->call) return -EBUSY;	/* one call at a time; one that still waits for the phone gives way */
	strncpy(s->caller, *from ? from : "0", sizeof(s->caller) - 1), s->pages = 0;
	return 0;
}

void umts_core_hangup(struct umts_core *c)
{
	for (unsigned i = 0; i < c->count; i++) if (c->state == UMTS_FREE || c->side[UMTS_CS].who == i) c->subs[i].caller[0] = 0;
	if (c->call && c->call < UMTS_CALL_ENDING) say(c, UMTS_CC_DISCONNECT, UMTS_CC_NORMAL), c->call = UMTS_CALL_ENDING;
}

void umts_core_release(struct umts_core *c, uint32_t now)
{
	if (c->state != UMTS_OPEN && c->state != UMTS_CLOSING) return;
	if (c->state == UMTS_OPEN) c->repeats = release_times;
	c->state = UMTS_CLOSING, c->sent = now, c->repeats--;
	c->link.hold = false;
	(void)send(c, 1, &(struct umts_rrc){.kind = UMTS_RELEASE, .fast = c->on_dch});
}

/* The answer that ends this side's request. */
static void refuse(struct umts_core *c, unsigned side, uint8_t cause)
{
	struct umts_side *s = &c->side[side];
	const uint8_t type = side == UMTS_CS ? UMTS_LU_REJECT : s->request == UMTS_SERVICE_REQUEST ? UMTS_SERVICE_REJECT : s->request == UMTS_AREA_REQUEST ? UMTS_AREA_REJECT : UMTS_ATTACH_REJECT;
	c->cause = cause, s->step = UMTS_DONE;
	(void)nas(c, side, (const uint8_t[]){umts_names[side].protocol, type, cause, 0}, type == UMTS_AREA_REJECT ? 4 : 3);
}

/* 33.102 6.3: a challenge for the side's card. One side at a time: both use one count, and with two on their way a card whose count is ahead refuses both, and
 * its answer to the older one takes the count back to what the newer one has used. Three refusals in a row, and a phone takes the cell for a false one (24.008). */
static void challenge(struct umts_core *c, unsigned side)
{
	struct umts_side *s = &c->side[side];
	struct tower_sub *card = &c->subs[s->who].card;
	uint8_t sqn[6], autn[16], out[40];
	size_t n = sizeof(s->xres);
	s->step = UMTS_TURN;
	if (c->side[!side].step == UMTS_AUTH) return;		/* tick() comes back */
	for (int i = 0; i < 6; i++) sqn[i] = (uint8_t)(card->sqn >> (40 - 8 * i));
	card->sqn += 33;		/* SEQ and IND, both: some cards look at SEQ alone */
	c->random(s->rand, 16);
	milenage_generate(card->opc, (const uint8_t[]){0, 0} /* the top bit is for 4G and 5G alone */, card->key, sqn, s->rand, autn, s->ik, s->ck, s->xres, &n);
	s->ksi = (s->ksi + 1) % 7;
	s->step = UMTS_AUTH;
	(void)nas(c, side, out, umts_challenge(side, s->ksi, s->rand, autn, out));
}

/* The next security command. A phone refuses it while its last change of keys is not finished (25.331 8.1.12.4a): not before it has our acknowledgement,
 * which may be lost. Until then it may send nothing but on bearer 2: so its thanks for the first side's accept, on bearer 3, are the sign. */
static void change_keys(struct umts_core *c)
{
	if (c->state != UMTS_OPEN || c->changing >= 0 || umts_link_busy(&c->link, UMTS_SRB_NAS) || umts_link_busy(&c->link, UMTS_SRB_CMD)) return;
	for (unsigned side = 0; side < 2; side++) {
		struct umts_side *s = &c->side[side];
		if (s->step != UMTS_KEYS || c->side[!side].step == UMTS_ACCEPTED) continue;
		struct umts_rrc r = {.kind = UMTS_SECURITY_COMMAND, .domain = (uint8_t)side, .security = c->security, .integrity = true, .modify = c->link.seal.on};
		c->random(&r.fresh, 4);
		umts_seal_key(&c->link, s->ik, r.modify ? NULL : &r.fresh);
		if (r.modify) umts_seal_turn_out(&c->link, r.at);
		if (c->uea && c->security & uea1) {
			r.ciphering = 2;
			umts_cipher_key(&c->link, side, s->ck);
			umts_cipher_turn_out(&c->link, &r);
		}
		wipe(s->ik, 16), wipe(s->ck, 16);
		s->step = UMTS_SECURITY, c->changing = (int8_t)side, c->modify = r.modify;
		(void)send(c, UMTS_SRB_CMD, &r);
		c->link.hold = true;
		return;
	}
}

static void packet_down(struct umts_core *c, uint8_t *ip, size_t n) { if (n) (void)umts_link_send(&c->link, UMTS_RB_DATA, ip, n); }

static void bearer(struct umts_core *c)
{
	/* (a call or packets, one at a time on a connection: the call's channel has no place for packets, and bearer 5 is the call's then) */
	const bool fast = c->fast && !c->refused && UMTS_BODY >= (int)DCH_DOWN;
	if (c->link.data || c->call || send(c, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_BEARER_SETUP, .rab = sub(c)->nsapi, .big = c->link.big, .fast = fast})) return;
	c->link.data = true, c->link.fast = c->on_dch = fast;
}

/* The phone has proved itself and the keys are in use: what it came for. */
static void accept(struct umts_core *c, unsigned side)
{
	struct umts_side *s = &c->side[side];
	uint8_t out[40], name[4], *at;
	tmsi(c, side, s->who, name);
	c->subs[s->who].here[side] = true;
	s->step = UMTS_ACCEPTED;
	if (s->request == UMTS_SERVICE_REQUEST && side == UMTS_PS) {	/* the security command was the answer (24.008 4.7.13.3) */
		s->step = UMTS_DONE;
		if (sub(c)->nsapi) bearer(c);
		return;
	}
	if (s->request == UMTS_CM_REQUEST || s->request == UMTS_PAGE_RESPONSE) return;	/* here, too: now the text messages */
	if (c->net->post.boxes) c->net->post.boxes[s->who].full = false;	/* signed in anew: one more try */
	if (side == UMTS_CS) at = area(c, put(out, (const uint8_t[]){UMTS_MM, UMTS_LU_ACCEPT}, 2)), *at++ = 0x17;
	else {
		at = put(out, (const uint8_t[]){UMTS_GMM, UMTS_ATTACH_ACCEPT, 1 /* packets only */, c->net->t3412, 0x44 /* text messages: lowest priority */}, 5);
		at = put(area(c, at), (const uint8_t[]){UMTS_RAC, 0x18}, 2);
	}
	at += umts_mobile_tmsi(name, at);
	(void)nas(c, side, out, (size_t)(at - out));
}

/* Data session: request, bearer, accept */

static void session_answer(struct umts_core *c, uint8_t type)
{
	uint8_t out[60], *at = put(out, (const uint8_t[]){(uint8_t)(c->pdp[0] ^ 0x80), type}, 2);
	if (type == UMTS_PDP_ACCEPT) {
		/* 24.008 10.5.6.5: best effort, background class, 1500 bytes, 64 kbit/s each way */
		at = put(at, (const uint8_t[]){c->pdp[2], 11, 0x23, 0x42, 0x1f, 0x93, 0x96, 0x40, 0x40, 0x74, 0, 0, 0, 4, 0x2b, 6, 1, 0x21}, 18);
		at = put(at, c->net->ue_ip, 4);
		at[-1] = (uint8_t)(at[-1] + c->side[UMTS_PS].who);
		/* its largest packet: too small for QUIC's first ones (1,228 bytes), which nobody here can hold back as we do TCP; the DNS server */
		if (c->pdp_dns) at = put(put(at, (const uint8_t[]){0x27, 13, 0x80, 0, 0x10, 2, TOWER_HOST_MTU >> 8, TOWER_HOST_MTU & 255, 0, 0x0d, 4}, 11), c->net->ip, 4);
	} else if (type == UMTS_PDP_REJECT) *at++ = c->call ? 26 /* insufficient resources: later */ : UMTS_CAUSE_NO_SERVICE;
	(void)nas(c, UMTS_PS, out, (size_t)(at - out));
}

static void session(struct umts_core *c, const uint8_t *p, size_t n)
{
	size_t size, options;
	if (!sub(c)->here[UMTS_PS] || !c->side[UMTS_PS].secure) return;
	if (p[1] == UMTS_PDP_END) {
		if (p[0] >> 4 == sub(c)->ti) sub(c)->nsapi = 0;
		c->pdp[0] = p[0];
		return session_answer(c, UMTS_PDP_ENDED);
	}
	if (p[1] != UMTS_PDP_REQUEST || n < 6 || n < (options = 5U + p[4]) + 1 || n < (options += 1U + p[options])) return;
	memcpy(c->pdp, (const uint8_t[]){p[0], p[2] & 15, p[3]}, 3);
	const uint8_t *asked = umts_ie(p + options, n - options, 0x27, "", &size);
	c->pdp_dns = false;
	for (size_t i = 1; asked && i + 2 < size; i += 3U + asked[i + 2]) c->pdp_dns |= asked[i] == 0 && asked[i + 1] == 0x0d;
	if (c->call || c->pdp[1] < 5 || (sub(c)->nsapi && sub(c)->nsapi != c->pdp[1])) return session_answer(c, UMTS_PDP_REJECT);	/* not in a call; one is enough */
	sub(c)->nsapi = c->pdp[1], sub(c)->ti = p[0] >> 4;
	bearer(c);
}

/* Text messages (24.011), over the circuits' side; a phone that prefers the packets' side is answered there. */

/* A side's work is done: its connection may go, the other side's stays. Else the phone waits 10 s for it (24.008 T3240). */
static void side_done(struct umts_core *c, unsigned side)
{
	c->side[side].step = UMTS_DONE, c->side[side].secure = false;
	if (side == UMTS_CS) (void)send(c, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_SIDE_RELEASE, .domain = (uint8_t)side});
}

static bool waiting(const struct umts_core *c, unsigned who) { return c->net->post.boxes && nr_box_waits(&c->net->post.boxes[who]); }

static void text(struct umts_core *c, unsigned side, const uint8_t *p, size_t n)
{
	struct umts_side *const s = &c->side[side];
	const bool ours = c->texting;
	uint8_t out[2][8];
	int to;
	if (!s->secure && !ours) return;		/* (the report of ours may come while a new request is checked) */
	const int answers = nr_post_up(&c->net->post, s->who, &c->texting, p, n, out, &to);
	for (int i = 0; i < answers; i++) (void)nas(c, side, out[i] + 1, out[i][0]);
	if (to >= 0) c->subs[to].pages = 0;
	if (answers == 2) c->subs[s->who].pages = 0;	/* a text, or room for one again */
	s->served |= !answers && !(p[0] & 0x80);
	/* The last word: the report of ours, or the acknowledgement that ends the phone's own (ours may still wait) */
	if (side == UMTS_CS && s->request != UMTS_LU_REQUEST && (s->served || s->request != UMTS_CM_REQUEST) && (ours && answers < 2 ? !c->texting : answers == 0 && !(waiting(c, s->who) && s->request == UMTS_PAGE_RESPONSE))) side_done(c, side);
}

/* What waits for the phone of this connection: out, or it is asked to come to the circuits' side. */
static void texts(struct umts_core *c, uint32_t now)
{
	const struct umts_side *const s = &c->side[UMTS_CS], *const other = &c->side[UMTS_PS];
	const unsigned who = s->step > UMTS_IDENTITY ? s->who : other->who;
	struct umts_sub *const me = &c->subs[who];
	const bool rings = me->caller[0] && !c->call && !c->call_off && !c->link.data;	/* (after the packets' connection) */
	if ((!waiting(c, who) && !rings) || c->texting || c->link.hold || (s->step <= UMTS_IDENTITY && !other->secure)) return;
	if (s->step == UMTS_ACCEPTED && s->secure && s->request != UMTS_LU_REQUEST && rings) {	/* the call first: its SETUP, as transaction 0 */
		uint8_t out[40];
		if (!nas(c, UMTS_CS, out, umts_cc(0, UMTS_CC_SETUP, 0, true, me->caller, out))) c->call = UMTS_CALL_SETUP, c->call_head = 0, me->caller[0] = 0;
	} else if (s->step == UMTS_ACCEPTED && s->secure && s->request != UMTS_LU_REQUEST) {
		struct nr_box *const b = &c->net->post.boxes[who];
		if (!nr_box_go(b)) return;
		b->cp[4] = ++me->ref;
		b->tries += c->texting = nas(c, UMTS_CS, b->cp, b->size) == 0;
	} else if ((s->step == UMTS_NOTHING || s->step == UMTS_DONE) && me->here[UMTS_CS] && now - me->paged > page_every && me->pages < page_times) {
		me->paged = now, me->pages++;
		(void)send(c, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_PAGING2, .cause = 5 /* terminating low priority signalling */, .domain = UMTS_CS});
	}
}

int umts_core_text(struct umts_core *c, const char *to, const char *text)
{
	const int who = nr_post_text(&c->net->post, to, c->net->post.console, text);
	if (who >= 0) c->subs[who].pages = 0;
	return who < 0 ? who : 0;
}

const char *umts_core_page(struct umts_core *cores, unsigned n, uint32_t now, uint8_t block[30])
{
	for (unsigned i = 0; i < cores->count; i++) {
		struct umts_sub *const s = &cores->subs[i];
		bool there = !(waiting(cores, i) || s->caller[0]) || !s->here[UMTS_CS] || s->pages >= page_times || now - s->paged < page_every;
		for (unsigned k = 0; k < n; k++) there |= cores[k].state == UMTS_CONNECTING || (cores[k].state != UMTS_FREE && (cores[k].side[0].who == i || cores[k].side[1].who == i));
		if (there) continue;
		uint8_t name[4];
		tmsi(cores, UMTS_CS, i, name), umts_page(UMTS_CS, name, block);
		s->paged = now, s->pages++;
		return s->card.imsi;
	}
	return NULL;
}

/* Uplink NAS */

/* The card of a temporary number, or count. */
static unsigned named(const struct umts_core *c, unsigned side, const uint8_t *id, size_t n)
{
	uint8_t name[4];
	unsigned who = n == 5 && (id[0] & 7) == 4 ? 0 : c->count;
	while (who < c->count && (tmsi(c, side, who, name), memcmp(name, id + 1, 4))) who++;
	return who;
}

/* id: a mobile identity (10.5.1.4). Goes on with the challenge, or asks for the card's number, or refuses. known: its temporary number is ours. */
static void identify(struct umts_core *c, unsigned side, const uint8_t *id, size_t n, bool known)
{
	struct umts_side *s = &c->side[side], *other = &c->side[!side];
	unsigned who = c->count;
	if (n >= 2 && n <= 8 && (id[0] & 7) == 1) {
		char imsi[17] = {(char)('0' + (id[0] >> 4))};
		nr_digits(id + 1, 2 * (n - 1) - !(id[0] & 8), imsi + 1);
		for (who = 0; who < c->count && strcmp(imsi, c->subs[who].card.imsi) != 0; who++) {}
		wipe(imsi, sizeof(imsi));
	} else if (known) who = named(c, side, id, n);
	if (who < c->count && other->step > UMTS_IDENTITY && other->who != who) who = c->count;	/* two cards on one connection: no */
	if (who < c->count) {
		s->who = (uint8_t)who;
		return challenge(c, side);
	}
	/* "PLMN not allowed" spoils nothing for the card's own network (24.008 4.4.4.7). */
	if (s->asked) return c->strangers++, refuse(c, side, UMTS_CAUSE_NOT_ALLOWED);
	s->asked = true, s->step = UMTS_IDENTITY;
	(void)nas(c, side, (const uint8_t[]){umts_names[side].protocol, umts_names[side].identity_request, 1}, 3);
}

static void begin(struct umts_core *c, unsigned side, uint8_t request, const uint8_t *id, size_t n, const uint8_t *where)
{
	uint8_t ours[5];
	if (c->changing == (int)side) return;	/* the keys of the one before are on their way: that one comes first */
	(void)area(c, ours);
	c->side[side] = (struct umts_side){.request = request, .ksi = c->side[side].ksi};
	identify(c, side, id, n, !where || !memcmp(where, ours, 5));
}

/* The first message of circuits or packets, or a later one of its own kind; false: broken, or not for us. */
static bool mobility(struct umts_core *c, unsigned side, uint8_t type, const uint8_t *p, size_t n, uint32_t now)
{
	struct umts_side *s = &c->side[side];
	if (side == UMTS_CS) switch (type) {
	case UMTS_LU_REQUEST:			/* type and key, area, classmark, identity */
		if (n < 10 || n < 10U + p[9]) return false;
		return begin(c, side, type, p + 10, p[9], p + 3), true;
	case UMTS_TMSI_COMPLETE: return side_done(c, side), true;
	case UMTS_CM_REQUEST: case UMTS_PAGE_RESPONSE: {	/* key and, for a request, service; classmark, identity. The security command is the answer. */
		const size_t at = 4U + (n > 3 ? p[3] : 0);
		if (n < at + 1 || n < at + 1 + p[at]) return false;
		const unsigned who = named(c, side, p + at + 1, p[at]);
		/* a text message, or a call if there is a channel for one; an emergency call (2) never: refused at once, so that the phone looks elsewhere */
		const bool texts_only = type == UMTS_PAGE_RESPONSE || (p[2] & 15) == 4 || ((p[2] & 15) == 1 && !c->call_off && !c->call && !c->link.data), known = who < c->count && c->subs[who].here[side];
		if (known && texts_only) return begin(c, side, type, p + at + 1, p[at], NULL), true;
		c->cause = known ? UMTS_CAUSE_NO_SERVICE : UMTS_CAUSE_UNKNOWN;	/* unknown: it asks for a location updating */
		(void)nas(c, side, (const uint8_t[]){UMTS_MM, UMTS_CM_REJECT, c->cause}, 3);
		return side_done(c, side), true;
	}
	case UMTS_IMSI_DETACH:
		if (s->secure) c->subs[s->who].here[side] = false;
		return umts_core_release(c, now), true;
	default: return false;
	}
	switch (type) {
	case UMTS_ATTACH_REQUEST: {		/* capabilities; type and key, DRX; identity; old routing area */
		const size_t at = 3U + (n > 2 ? p[2] : 0) + 3;
		if (n < at + 1 || n < at + 1 + p[at] + 6) return false;
		return begin(c, side, type, p + at + 1, p[at], p + at + 1 + p[at]), true;
	}
	case UMTS_ATTACH_COMPLETE: s->step = UMTS_DONE; return true;
	case UMTS_SERVICE_REQUEST: {
		if (n < 4 || n < 4U + p[3]) return false;
		const unsigned who = named(c, side, p + 4, p[3]);
		if (who < c->count && c->subs[who].here[side]) return begin(c, side, type, p + 4, p[3], NULL), true;
	}
	/* fall through */
	case UMTS_AREA_REQUEST:			/* it comes from elsewhere, or with a number we do not know: attach, please */
		s->request = type;
		return refuse(c, side, UMTS_CAUSE_DETACHED), true;
	case UMTS_DETACH_REQUEST:
		if (n < 3) return false;
		if (s->secure) sub(c)->here[side] = false, sub(c)->nsapi = 0;
		if (!(p[2] & 8)) (void)nas(c, side, (const uint8_t[]){UMTS_GMM, UMTS_DETACH_ACCEPT, 0}, 3);	/* it does not switch off */
		s->step = UMTS_DONE;
		return true;
	default: return false;
	}
}

static void nas_in(struct umts_core *c, unsigned side, const uint8_t *p, size_t n, uint32_t now)
{
	struct umts_side *s = &c->side[side];
	const struct umts_names *name = &umts_names[side];
	const uint8_t type = n < 2 ? 0 : side == UMTS_CS ? p[1] & 0x3f : p[1], *auts;	/* the circuits' messages are numbered in the two top bits */
	uint8_t res[8], cause, diff = 0;
	if (n < 2) return;
	if (side == UMTS_PS && (p[0] & 15) == UMTS_SM) return session(c, p, n);
	if ((p[0] & 15) == UMTS_SMS) return text(c, side, p, n);
	if (side == UMTS_CS && (p[0] & 15) == UMTS_CC) return call(c, p, n, now);
	if (side == UMTS_CS && (p[0] & 15) == UMTS_RR && p[1] == UMTS_PAGE_RESPONSE) return (void)mobility(c, side, UMTS_PAGE_RESPONSE, p, n, now);
	if ((p[0] & 15) != name->protocol) return;
	if (type == name->identity && s->step == UMTS_IDENTITY && n > 3 && n >= 3U + p[2]) identify(c, side, p + 3, p[2], false);
	else if (type == name->response && s->step == UMTS_AUTH) {
		if (umts_response_read(side, p, n, res)) for (int i = 0; i < 8; i++) diff |= res[i] ^ s->xres[i];
		else diff = 1;
		if (!diff) s->step = UMTS_KEYS, c->subs[s->who].proven = c->subs[s->who].card.sqn;
		else c->cause = UMTS_CAUSE_ILLEGAL, s->step = UMTS_DONE, (void)nas(c, side, (const uint8_t[]){name->protocol, name->reject}, 2);
	} else if (type == name->failure && s->step == UMTS_AUTH && umts_failure_read(side, p, n, &cause, &auts)) {
		if (cause == UMTS_CAUSE_SYNCH && ++s->failures < max_failures) {	/* the card's count is ahead: take it over, in LTE's words */
			struct tower_av av;
			uint8_t emm[19] = {0x07, 0x5c, UMTS_CAUSE_SYNCH, 0x30, 14};
			memcpy(av.rand, s->rand, 16), memcpy(emm + 5, auts, 14);
			if (tower_emm_auth_failure(&c->subs[s->who].card, &av, emm, sizeof(emm), &cause) == 1) {
				if (c->subs[s->who].card.sqn < c->subs[s->who].proven) c->subs[s->who].card.sqn = c->subs[s->who].proven;
				return challenge(c, side);
			}
		}
		if (cause == UMTS_CAUSE_MAC && !s->asked) return identify(c, side, p, 0, false);	/* behind a temporary number may be another card */
		c->cause = cause, s->step = UMTS_DONE;
		(void)nas(c, side, (const uint8_t[]){name->protocol, name->reject}, 2);
	} else (void)mobility(c, side, type, p, n, now);
}

/* Uplink RRC */

void umts_core_lost(struct umts_core *c, uint32_t now) { c->state = UMTS_CLOSING, c->repeats = 0, c->sent = now - release_every; }

static void deliver(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct umts_core *c = context;
	struct umts_rrc r;
	if (c->state == UMTS_GONE) return;
	if (rb == UMTS_RB_DATA) return packet_down(c, sdu, tower_answer_ip(c->net, c->side[UMTS_PS].who, sdu, size, UMTS_SDU));
	if (umts_rrc_read(UMTS_UL_DCCH, sdu, 8 * size, &r)) return;
	if (r.kind == UMTS_SECURITY_COMPLETE && c->changing >= 0 && c->modify) umts_seal_turn_in(&c->link, r.at);
	const int rc = umts_seal_check(&c->link, rb, sdu, 8 * size);
	/* Sent before the phone had our first security command, and late: good for a side that has no keys yet. */
	const bool early = rc == -ENOMSG && rb >= UMTS_SRB_NAS && !c->link.seal.in[rb].seen && !c->side[r.domain].secure;
	if (rc && !early) return;
	switch (r.kind) {
	case UMTS_SETUP_COMPLETE:
		if (c->state != UMTS_CONNECTING) break;
		c->state = UMTS_OPEN, c->security = r.security;
		if (!(r.security & uia1)) umts_core_release(c, c->heard);
		break;
	case UMTS_INITIAL_TRANSFER: case UMTS_UPLINK_TRANSFER: nas_in(c, r.domain, umts_rrc_nas(sdu, &r), r.nas_size, c->heard); break;
	case UMTS_SECURITY_COMPLETE: {
		const int side = c->changing;
		if (side < 0) break;
		if (c->link.cipher.key[side]) {
			if ((umts_cipher_bearers(&c->link, (unsigned)side) & ~r.bearers) != 0) goto failure;
			umts_cipher_turn_in(&c->link, (unsigned)side, &r);
		}
		c->changing = -1, c->link.hold = false;
		c->side[side].secure = true;
		accept(c, (unsigned)side);
		break;
	}
	case UMTS_BEARER_COMPLETE:
		if (c->call == UMTS_CALL_BEARER) {			/* the call's: if the phone called, the far end (the owner's) rings and answers now */
			c->call = UMTS_CALL_RINGING;
			if (c->call_head & 8) say(c, UMTS_CC_ALERTING, 0), say(c, UMTS_CC_CONNECT, 0);
			break;
		}
		umts_cipher_data(&c->link, r.start[UMTS_PS]);
		if (c->pdp[0]) session_answer(c, UMTS_PDP_ACCEPT), c->pdp[0] = 0;
		break;
	case UMTS_BEARER_FAILURE:
		if (c->call == UMTS_CALL_BEARER) { say(c, UMTS_CC_RELEASE_COMPLETE, UMTS_CC_NO_CHANNEL), c->call = UMTS_CALL_OVER; break; }
		c->link.data = false;
		if (c->link.fast) { c->link.fast = c->on_dch = false, c->refused = (uint8_t)(r.cause + 1), bearer(c); break; }	/* then on the common channels */
		if (c->link.big) { c->link.big--, bearer(c); break; }
		sub(c)->nsapi = 0;
		if (c->pdp[0]) session_answer(c, UMTS_PDP_REJECT), c->pdp[0] = 0;
		break;
	case UMTS_SECURITY_FAILURE: failure: umts_core_lost(c, c->heard); break;	/* our keys are not its keys */
	case UMTS_RELEASE_COMPLETE: end(c, UMTS_GONE); break;	/* stays a little: it may not have our acknowledgement */
	default: break;
	}
}

void umts_core_init(struct umts_core *cores, unsigned n, const struct tower_net *net, struct umts_sub *subs, unsigned count)
{
	static struct umts_pdu store[UMTS_PDUS], in[UMTS_RX_PDUS];
	static uint8_t work[UMTS_SDU];
	memset(store, 0, sizeof(store)), memset(in, 0, sizeof(in));
	for (unsigned i = 0; i < n; i++) {
		struct umts_core *c = &cores[i];
		*c = (struct umts_core){.uia = c->uia, .uea = c->uea, .random = c->random, .big = c->big, .fast = c->fast, .call_off = c->call_off, .net = net, .subs = subs, .count = (uint8_t)count};
		c->link.uia = c->uia, c->link.uea = c->uea, c->link.deliver = deliver, c->link.context = c, c->link.tx = store, c->link.rx = in, c->link.work = work, c->link.id = (uint8_t)(i + 1);
		umts_link_reset(&c->link, true);
	}
}

static void common_in(struct umts_core *cores, unsigned n, struct umts_mac *m, uint32_t now)
{
	struct umts_rrc r;
	struct umts_core *c = NULL;
	if (umts_rrc_read(UMTS_UL_CCCH, m->pdu, UMTS_CCCH_BITS, &r)) return;
	if (r.kind == UMTS_CELL_UPDATE) {		/* back in reach; or its bearers are beyond repair */
		for (unsigned i = 0; i < n; i++) if (cores[i].state >= UMTS_OPEN && cores[i].link.urnti == r.urnti) c = &cores[i];
		if (c && umts_seal_check(&c->link, 0, m->pdu, UMTS_CCCH_BITS)) return;
		if (c && c->state == UMTS_OPEN && !r.rlc_error && !c->link.failed && !c->link.hold && !c->link.fast) {	/* in a change of keys, or with a bearer that the RACH has no place for, it has to begin again */
			c->heard = now;
			c->link.by_urnti = true;	/* it has dropped its C-RNTI */
			c->on_dch = false;		/* and, if it had one, the dedicated channel: it is on RACH and FACH now */
			return (void)send(c, 1, &(struct umts_rrc){.kind = UMTS_CELL_UPDATE_CONFIRM, .crnti = c->link.crnti});
		}
		if (c) over(c);
		(void)common(cores, &(struct umts_rrc){.kind = UMTS_RELEASE_CCCH, .urnti = r.urnti});
		return;
	}
	for (unsigned i = 0; i < n; i++) {
		if (cores[i].state == UMTS_FREE) c = c ? c : &cores[i];
		else if (cores[i].who.bits == r.who.bits && !memcmp(cores[i].who.raw, r.who.raw, sizeof(r.who.raw))) { c = &cores[i]; break; }
	}
	if (!c) return (void)common(cores, &(struct umts_rrc){.kind = UMTS_REJECT, .who = r.who, .wait_s = 5});
	if (c->state != UMTS_CONNECTING) {
		over(c);
		c->texting = false, memset(c->side, 0, sizeof(c->side)), memset(c->pdp, 0, sizeof(c->pdp));
		cores->serial += cores->serial == 0xffff ? 2 : 1;		/* a new name each time: a late block of the last connection is not for this one */
		c->link.crnti = cores->serial, c->link.urnti = 1U << 20 | cores->serial;
		c->who = r.who, c->changing = -1, c->cause = c->refused = 0, c->link.big = c->big, c->state = UMTS_CONNECTING;
	}
	c->heard = now, c->repeats = setup_times;
	setup(cores, c, now);
}

void umts_core_rx(struct umts_core *cores, unsigned n, const uint8_t block[UMTS_BLOCK], uint32_t now)
{
	struct umts_mac m;
	if (!umts_mac_read(false, block, &m)) return;
	if (m.rb == 0) return common_in(cores, n, &m, now);
	for (unsigned i = 0; i < n; i++) {
		struct umts_core *c = &cores[i];
		if (c->state == UMTS_FREE || m.by_urnti || m.name != c->link.crnti) continue;
		c->heard = now, c->link.by_urnti = false;
		umts_link_rx(&c->link, &m, now);
	}
}

void umts_core_data(struct umts_core *c, const uint8_t *pdu, uint32_t now)
{
	struct umts_mac m = {.rb = UMTS_RB_DATA, .size = DCH_UP};
	if (UMTS_BODY < (int)DCH_UP) return;
	memcpy(m.pdu, pdu, DCH_UP);
	c->heard = now;
	umts_link_rx(&c->link, &m, now);
}

static void tick(struct umts_core *cores, struct umts_core *c, uint32_t now)
{
	const uint32_t quiet = now - c->heard;
	switch (c->state) {
	case UMTS_CONNECTING:
		if (quiet > UMTS_SIGN_IN_MS) over(c);
		else if (c->repeats && now - c->sent >= setup_every && !umts_link_busy(&cores->link, 0) && !c->link.rb[UMTS_SRB_CMD].high) setup(cores, c, now);
		break;
	case UMTS_OPEN: {
		uint32_t patience = c->link.data && sub(c)->nsapi ? UMTS_DATA_MS : UMTS_QUIET_MS;
		for (int i = 0; i < 2; i++) if (c->side[i].step != UMTS_NOTHING && c->side[i].step != UMTS_DONE) patience = UMTS_SIGN_IN_MS;
		if (c->call && c->call < UMTS_CALL_ENDING) patience = UMTS_CALL_MS;	/* speech is not seen here: only the signalling bearers' polls now and then */
		/* our last word of a call (a refusal, too) has reached the phone: the connection goes, and the phone is free to look elsewhere */
		if (c->call == UMTS_CALL_OVER && !umts_link_busy(&c->link, UMTS_SRB_NAS)) { c->call = UMTS_CALL_NONE, umts_core_release(c, now); break; }
		for (unsigned i = 0; i < 2; i++) if (c->side[i].step == UMTS_TURN) challenge(c, i);
		if (c->link.failed) { c->link.failed = c->link.data = false, umts_core_release(c, now); break; }
#ifdef TOWER_HOST	/* internet through the PC (tower_host.h): its next packet for this phone; the space is free outside of umts_link_rx() */
		const size_t most = c->link.fast || TOWER_HOST_MTU < 576 ? TOWER_HOST_MTU : 576;	/* (576: 0.15 s on the FACH) */
		if (sub(c)->nsapi && !c->link.hold && umts_link_room(&c->link, most)) {
			uint8_t ue[4];
			memcpy(ue, c->net->ue_ip, 4), ue[3] = (uint8_t)(ue[3] + c->side[UMTS_PS].who);
			packet_down(c, c->link.work, tower_host_down(ue, c->link.work, most));
		}
#endif
		/* Its session is over (mobile data switched off), bearer 5 is still there: a phone may send on it without end, and a call has no place beside it.
		 * It has our answer: the connection goes, as soon as the circuits' side has nothing to do. */
		const bool idle = c->side[UMTS_CS].step == UMTS_NOTHING || c->side[UMTS_CS].step == UMTS_DONE;
		if (quiet > patience || (c->link.data && !sub(c)->nsapi && idle && !umts_link_busy(&c->link, UMTS_SRB_NAS))) umts_core_release(c, now);
		else change_keys(c), texts(c, now);
		break;
	}
	case UMTS_CLOSING:
		if (now - c->sent < release_every) break;
		if (c->repeats) umts_core_release(c, now);
		else {			/* on the common channel no key is needed; twice, for the losses */
			const struct umts_rrc r = {.kind = UMTS_RELEASE_CCCH, .urnti = c->link.urnti};
			over(c);
			(void)common(cores, &r), (void)common(cores, &r);
		}
		break;
	case UMTS_GONE: if (quiet > linger) over(c); break;
	default: break;
	}
}

bool umts_core_tx(struct umts_core *cores, unsigned n, uint32_t now, uint8_t block[UMTS_BLOCK])
{
#ifdef TOWER_HOST
	uint32_t here = 0;
	for (unsigned i = 0; i < cores->count; i++) here |= (uint32_t)(cores->subs[i].here[UMTS_PS] && cores->subs[i].nsapi) << i;
	for (unsigned i = 0; i < n; i++) if (cores[i].state != UMTS_FREE && cores[i].side[UMTS_PS].step > UMTS_IDENTITY) here |= 1U << cores[i].side[UMTS_PS].who;
	tower_strangers(cores->net, here);
#endif
	for (unsigned i = 0; i < n; i++) tick(cores, &cores[i], now);
	for (unsigned i = 0; block && i < n; i++) if (umts_link_tx(&cores[(cores->turn + i) % n].link, now, block)) return cores->turn = (uint8_t)((cores->turn + i + 1) % n), true;
	return false;
}
