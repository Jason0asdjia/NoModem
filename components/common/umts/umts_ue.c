/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts_ue.h"

#include <errno.h>
#include <string.h>

#include "s3_lte_sec.h"		/* wipe() */

enum { t300 = 2000, n300 = 3, t302 = 4000, n302 = 3 };		/* SIB1's timers, or their defaults */
static uint32_t algorithms(const struct umts_ue *u) { return 1U << 16 | (u->uea ? 2U << 16 : 0) | 2; }	/* UEA0, UEA1; UIA1 */
enum { cause_two_changes = 2, cause_invalid = 6 };		/* FailureCauseWithProtErr */

static uint8_t *put(uint8_t *at, const void *from, size_t n) { return (uint8_t *)memcpy(at, from, n) + n; }

/* Uplink */

static int send(struct umts_ue *u, unsigned rb, const struct umts_rrc *r)
{
	uint8_t msg[UMTS_NAS_BYTES + 16];
	const int n = umts_rrc_write(r, u->link.seal.on, msg, sizeof(msg));
	return n < 0 ? n : umts_link_send(&u->link, rb, msg, (size_t)n);
}

static int nas(struct umts_ue *u, unsigned side, uint8_t *msg, size_t n)
{
	const bool first = !u->side[side].asked;
	u->side[side].asked = true;
	if ((msg[0] & 15) == UMTS_MM) msg[1] |= (uint8_t)((u->numbers++ & 3) << 6);	/* 24.007 11.2.3.2 */
	return send(u, (msg[0] & 15) == UMTS_SMS ? UMTS_SRB_LOW : UMTS_SRB_NAS, &(struct umts_rrc){.kind = first ? UMTS_INITIAL_TRANSFER : UMTS_UPLINK_TRANSFER, .domain = (uint8_t)side, .route = u->route, .nas = msg, .nas_size = (uint16_t)n});
}

/* The first message of a side: location updating, attach, or for a session the network knows already a service request. */
static int request(struct umts_ue *u, unsigned side)
{
	const struct umts_ue_side *s = &u->side[side];
	uint8_t msg[60], *at, area[5];
	memcpy(area, u->plmn, 3), memcpy(area + 3, s->registered ? u->area : (const uint8_t[]){0xff, 0xfe}, 2);	/* fffe: from nowhere */
	if (side == UMTS_CS) at = put(put(msg, (const uint8_t[]){UMTS_MM, UMTS_LU_REQUEST, 0x70 /* no key; normal */}, 3), area, 5), *at++ = 0x5f /* classmark: release 99, no GSM */;
	else if (s->registered) at = put(msg, (const uint8_t[]){UMTS_GMM, UMTS_SERVICE_REQUEST, 0x17 /* data */}, 3);
	else at = put(msg, (const uint8_t[]){UMTS_GMM, UMTS_ATTACH_REQUEST, 2, 0x65, 0, 0x71 /* no key; attach */, 0, 0}, 8);
	at += s->registered ? umts_mobile_tmsi(s->tmsi, at) : umts_mobile_imsi(u->sim->imsi, at);
	if (side == UMTS_CS) at = put(at, (const uint8_t[]){0x33, 3, 0x5f, 0x08, 0}, 5);				/* classmark 2: text messages */
	else if (!s->registered) at = put(put(at, area, 5), (const uint8_t[]){0xff, 5, 0x13, 0x20, 0, 0, 0}, 7);	/* radio: one entry, "GSM E, no power class" */
	return nas(u, side, msg, (size_t)(at - msg));
}

static int open_session(struct umts_ue *u)
{
	uint8_t msg[80], *at = put(msg, (const uint8_t[]){UMTS_SM, UMTS_PDP_REQUEST, 5, 0, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 /* as subscribed */, 2, 1, 0x21 /* IPv4 */}, 19);
	const size_t name = u->apn ? strlen(u->apn) : 0;
	if (name && name < 33) *at++ = 0x28, *at++ = (uint8_t)name, at = put(at, u->apn, name);
	at = put(at, (const uint8_t[]){0x27, 4, 0x80, 0, 0x0d, 0}, 6);
	return nas(u, UMTS_PS, msg, (size_t)(at - msg));
}

/* To the circuits' side for a call or a text message: our own, or one we were called for. */
static int come(struct umts_ue *u, bool called)
{
	/* no key; a call or text messages */
	uint8_t msg[20], *at = put(msg, (const uint8_t[]){called ? UMTS_RR : UMTS_MM, called ? UMTS_PAGE_RESPONSE : UMTS_CM_REQUEST, called ? 7 : !u->dial[0] ? 0x74 : strcmp(u->dial, "112") ? 0x71 : 0x72 /* an emergency call; for the tests "911" is one that is asked for as a call */, 3, 0x5f, 0x08, 0}, 7);
	at += umts_mobile_tmsi(u->side[UMTS_CS].tmsi, at);
	return nas(u, UMTS_CS, msg, (size_t)(at - msg));
}

/* What is wanted and can be asked for now. */
static void ask(struct umts_ue *u)
{
	if (u->state != UMTS_UE_CONNECTED) return;
	for (unsigned side = 0; side < 2; side++) if (u->want & 1U << side && !u->side[side].asked) (void)request(u, side);
	if (u->want & (UMTS_WANT_TEXT | UMTS_WANT_ANSWER | UMTS_WANT_CALL) && (!u->side[UMTS_CS].asked || (u->side[UMTS_CS].secure && !(u->want & UMTS_WANT_ANSWER))) && !u->link.hold && !umts_link_busy(&u->link, UMTS_SRB_LOW)) {	/* (one more on an open side: after our last word about the one before) */
		const bool called = u->want & UMTS_WANT_ANSWER;
		u->want &= (uint8_t)~(called ? UMTS_WANT_ANSWER : UMTS_WANT_TEXT | UMTS_WANT_CALL);
		(void)come(u, called);
	}
	if (!(u->want & UMTS_WANT_DATA)) return;
	if (!u->side[UMTS_PS].asked) (void)request(u, UMTS_PS);
	else if (u->side[UMTS_PS].registered && u->side[UMTS_PS].secure && !u->session) u->want &= (uint8_t)~UMTS_WANT_DATA, (void)open_session(u);
}

/* Downlink NAS */

static void idle(struct umts_ue *u);

static int authenticate(struct umts_ue *u, unsigned side, const uint8_t *msg, size_t n)
{
	struct umts_ue_side *s = &u->side[side];
	const uint8_t *rand, *autn;
	uint8_t ksi, reference, out[20];
	struct s3_softsim_response r;
	if (!umts_challenge_read(side, msg, n, &ksi, &reference, &rand, &autn)) return -EBADMSG;
	const int rc = s3_softsim_authenticate(u->sim, u->sequence, rand, autn, &r);
	s->proven = false;
	if (rc == 0) {
		n = umts_response(side, reference, r.res, out);
		memcpy(s->ik, r.ik, 16), memcpy(s->ck, r.ck, 16);
		s->ksi = ksi, s->proven = true, s->cause = 0, s->doubts = 0;
	} else if (rc == -EAGAIN) n = umts_failure(side, s->cause = UMTS_CAUSE_SYNCH, r.auts, out);
	else if (rc == -EACCES) n = umts_failure(side, s->cause = UMTS_CAUSE_MAC, NULL, out);		/* it does not have our card's key */
	else return rc;
	wipe(&r, sizeof(r));
	if (rc && (u->refusals++, ++s->doubts >= 3)) return u->want = 0, idle(u), -EACCES;
	return nas(u, side, out, n);
}

static void refused(struct umts_ue *u, unsigned side, uint8_t cause)
{
	u->side[side].registered = false, u->side[side].cause = cause;
	u->want &= (uint8_t)~(1U << side);
	if (side == UMTS_PS) u->want &= (uint8_t)~UMTS_WANT_DATA, u->online = u->session = false;
}

static void session(struct umts_ue *u, const uint8_t *p, size_t n)
{
	size_t size;
	if (p[1] == UMTS_PDP_REJECT) return refused(u, UMTS_PS, n > 2 ? p[2] : 0);
	if (p[1] != UMTS_PDP_ACCEPT || n < 5 || n < 5U + p[3]) return;
	const uint8_t *o = p + 5 + p[3], *address = umts_ie(o, n - 5 - p[3], 0x2b, "", &size);
	if (!address || size != 6 || address[1] != 0x21) return;
	memcpy(u->ip, address + 2, 4);
	const uint8_t *more = umts_ie(o, n - 5 - p[3], 0x27, "", &size);
	for (size_t i = 1; more && i + 2 < size; i += 3U + more[i + 2]) if (more[i] == 0 && more[i + 1] == 0x0d && more[i + 2] == 4 && i + 7 <= size) memcpy(u->dns, more + i + 3, 4);
	u->session = true, u->online = u->link.data;
}

static void text(struct umts_ue *u, unsigned side, const uint8_t *p, size_t n)
{
	struct nr_text t;
	uint8_t out[2][8];
	if (!u->inbox) return;
	const int answers = nr_text_got(u->inbox, p, n, &t, out);
	for (int i = 0; i < answers; i++) (void)nas(u, side, out[i] + 1, out[i][0]);
	if (t.kind == NR_TEXT_FAILED || (t.kind == NR_TEXT_REPORT && t.ref == u->ref)) u->text_state = t.kind, u->passing = t.kind == NR_TEXT_FAILED && t.cause >= 38 && t.cause <= 47;
}

static void say(struct umts_ue *u, unsigned type, unsigned cause, const char *number)
{
	uint8_t out[40];
	(void)nas(u, UMTS_CS, out, umts_cc(u->call_head, type, cause, false, number, out));
}

/* The call, the phone's end: one that comes is taken and answered as soon as its bearers are there. */
static void call(struct umts_ue *u, const uint8_t *p, size_t n)
{
	unsigned head, type, cause;
	char number[UMTS_NUMBER];
	if (!umts_cc_read(p, n, &head, &type, &cause, number)) return;
	const uint8_t ours = (uint8_t)(head ^ 8), keep = u->call_head;
	if (type == UMTS_CC_SETUP ? u->call != UMTS_CALL_NONE : !u->call || ours != keep) {	/* busy; a call we do not know */
		if (type != UMTS_CC_RELEASE_COMPLETE) u->call_head = ours, say(u, UMTS_CC_RELEASE_COMPLETE, type == UMTS_CC_SETUP ? UMTS_CC_BUSY : UMTS_CC_NO_SUCH_CALL, NULL), u->call_head = keep;
		return;
	}
	switch (type) {
	case UMTS_CC_SETUP: u->call = UMTS_CALL_BEARER, u->call_head = ours, memcpy(u->caller, number, sizeof(u->caller)), say(u, UMTS_CC_CONFIRMED, 0, NULL); break;
	case UMTS_CC_PROCEEDING: u->call = UMTS_CALL_BEARER; break;
	case UMTS_CC_ALERTING: u->call = UMTS_CALL_RINGING; break;
	case UMTS_CC_CONNECT: say(u, UMTS_CC_CONNECT_ACK, 0, NULL);
		/* fall through */
	case UMTS_CC_CONNECT_ACK: u->call = UMTS_CALL_ACTIVE; break;
	case UMTS_CC_DISCONNECT: say(u, UMTS_CC_RELEASE, 0, NULL), u->call = UMTS_CALL_ENDING, u->call_cause = (uint8_t)cause; break;
	case UMTS_CC_RELEASE: say(u, UMTS_CC_RELEASE_COMPLETE, 0, NULL);
		/* fall through */
	case UMTS_CC_RELEASE_COMPLETE:
		if (cause || u->call != UMTS_CALL_ENDING) u->call_cause = (uint8_t)cause;
		u->call = UMTS_CALL_NONE;
		break;
	default: break;
	}
}

/* Our request on the circuits' side has a yes: the call, as transaction 0, or the text. */
static void granted(struct umts_ue *u)
{
	if (u->dial[0] && !u->call) u->call = UMTS_CALL_SETUP, u->call_head = 0, say(u, strcmp(u->dial, "911") ? UMTS_CC_SETUP : UMTS_CC_EMERGENCY, 0, u->dial), u->dial[0] = 0;
	else if (u->size) (void)nas(u, UMTS_CS, u->text, u->size), u->size = 0;
}

static void nas_in(struct umts_ue *u, unsigned side, const uint8_t *p, size_t n)
{
	struct umts_ue_side *s = &u->side[side];
	const struct umts_names *name = &umts_names[side];
	const uint8_t *id;
	size_t size;
	uint8_t out[16];
	if (n < 2) return;
	const uint8_t type = p[1];
	if (side == UMTS_PS && (p[0] & 15) == UMTS_SM) { if (s->secure) session(u, p, n); return; }
	if ((p[0] & 15) == UMTS_SMS) { if (s->secure) text(u, side, p, n); return; }
	if (side == UMTS_CS && (p[0] & 15) == UMTS_CC) { if (s->secure) call(u, p, n); return; }
	if ((p[0] & 15) != name->protocol) return;
	if (side == UMTS_CS && type == UMTS_CM_REJECT) {
		if (u->dial[0]) u->dial[0] = 0, u->call_cause = n > 2 ? p[2] : 0xff;	/* no call (an emergency call: never) */
		else u->text_state = NR_TEXT_FAILED, u->size = 0;
		if (n > 2 && p[2] == UMTS_CAUSE_UNKNOWN) s->registered = false;
	}
	if (type == name->challenge) (void)authenticate(u, side, p, n);
	else if (type == name->reject) refused(u, side, UMTS_CAUSE_ILLEGAL);
	else if (type == name->identity_request && n > 2) {			/* the card's number, once we have not proven who we are; nothing else */
		uint8_t *at = put(out, (const uint8_t[]){name->protocol, name->identity, 1, 0}, 4);
		if ((p[2] & 7) == 1 && !s->secure) at = out + 2 + umts_mobile_imsi(u->sim->imsi, out + 2);
		(void)nas(u, side, out, (size_t)(at - out));
	} else if (side == UMTS_CS ? type == UMTS_LU_REJECT : type == UMTS_ATTACH_REJECT || type == UMTS_SERVICE_REJECT) refused(u, side, n > 2 ? p[2] : 0);
	else if (!s->secure) return;						/* never a yes without protection */
	else if (side == UMTS_CS && type == UMTS_CM_ACCEPT) granted(u);
	else if (type == (side == UMTS_CS ? UMTS_LU_ACCEPT : UMTS_ATTACH_ACCEPT)) {
		const size_t at = side == UMTS_CS ? 7 : 11;
		if (n < at) return;
		id = side == UMTS_CS ? umts_ie(p + at, n - at, 0x17, "", &size) : umts_ie(p + at, n - at, 0x18, "\x19\x04\x17\x02\x25\x02", &size);
		s->registered = true, s->cause = 0;
		u->want &= (uint8_t)~(1U << side);
		if (!id || size != 5 || (id[0] & 7) != 4) return;
		memcpy(s->tmsi, id + 1, 4);
		(void)nas(u, side, out, (size_t)(put(out, (const uint8_t[]){name->protocol, side ? UMTS_ATTACH_COMPLETE : UMTS_TMSI_COMPLETE}, 2) - out));
	}
}

/* Downlink RRC */

/* Our text was out and has no report: it will not come. */
static void cut(struct umts_ue *u) { if (u->text_state == NR_TEXT_MESSAGE && !u->size) u->text_state = NR_TEXT_FAILED, u->passing = true; }

static void idle(struct umts_ue *u)
{
	cut(u);
	u->state = UMTS_UE_IDLE, u->online = u->speech = false, u->call = UMTS_CALL_NONE;
	for (int i = 0; i < 2; i++) u->side[i].asked = u->side[i].secure = u->side[i].proven = false, wipe(u->side[i].ik, 16), wipe(u->side[i].ck, 16);
	umts_link_reset(&u->link, false);
}

/* 25.331 8.1.12.3. What does not prove itself changes nothing. */
static void security_command(struct umts_ue *u, struct umts_rrc *r, uint8_t *sdu, size_t size)
{
	struct umts_ue_side *s = &u->side[r->domain];
	const struct umts_integrity before = u->link.seal;
	struct umts_rrc out = {.kind = UMTS_SECURITY_COMPLETE, .transaction = r->transaction, .domain = r->domain};
	if (r->security != algorithms(u)) return idle(u);				/* somebody has changed what we can */
	out.cause = u->link.hold ? cause_two_changes : !r->integrity || r->ciphering > (u->uea ? 2 : 1) || (r->ciphering && r->bearers != umts_cipher_bearers(&u->link, r->domain)) || r->modify != before.on || !s->proven ? cause_invalid : 0;
	if (out.cause) {
		out.kind = UMTS_SECURITY_FAILURE;
		return (void)send(u, UMTS_SRB_CMD, &out);
	}
	umts_seal_key(&u->link, s->ik, r->modify ? NULL : &r->fresh);
	if (r->modify) umts_seal_turn_in(&u->link, r->at);
	if (umts_seal_check(&u->link, UMTS_SRB_CMD, sdu, 8 * size)) { u->link.seal = before; return; }
	if (r->modify) umts_seal_turn_out(&u->link, out.at);
	if (r->ciphering) {
		umts_cipher_key(&u->link, r->domain, r->ciphering == 2 ? s->ck : NULL);
		umts_cipher_turn_in(&u->link, r->domain, r);
		umts_cipher_turn_out(&u->link, &out);
	}
	s->secure = true, s->proven = false;
	wipe(s->ik, 16), wipe(s->ck, 16);
	(void)send(u, UMTS_SRB_CMD, &out);
	u->link.hold = true;
	if (r->domain == UMTS_CS) granted(u);			/* the command says yes to our request */
}

static void common_in(struct umts_ue *u, struct umts_rrc *r)
{
	const bool ours = u->state == UMTS_UE_ASKING && r->who.bits == u->who.bits && !memcmp(r->who.raw, u->who.raw, sizeof(u->who.raw));
	if (r->kind == UMTS_RELEASE_CCCH && u->state >= UMTS_UE_CONNECTED && r->urnti == u->link.urnti) idle(u);
	if (r->kind == UMTS_REJECT && ours) u->state = UMTS_UE_IDLE, u->failures++;
	if (r->kind == UMTS_SETUP && ours) u->dedicated = r->state == UMTS_CELL_DCH;
	if (r->kind != UMTS_SETUP || !ours || r->state != UMTS_CELL_FACH || !r->crnti) return;
	idle(u);
	u->link.urnti = r->urnti, u->link.crnti = r->crnti;
	u->state = UMTS_UE_CONNECTED, u->numbers = 0;
	(void)send(u, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_SETUP_COMPLETE, .transaction = r->transaction, .security = algorithms(u)});
}

static void deliver(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct umts_ue *u = context;
	struct umts_rrc r;
	if (rb == UMTS_RB_DATA) { if (u->ip_in && !u->mute) u->ip_in(u->context, sdu, size); return; }
	if (umts_rrc_read(rb ? UMTS_DL_DCCH : UMTS_DL_CCCH, sdu, 8 * size, &r)) return;
	if (rb == 0) return common_in(u, &r);
	if (r.kind == UMTS_SECURITY_COMMAND) return security_command(u, &r, sdu, size);
	const int rc = umts_seal_check(&u->link, rb, sdu, 8 * size);
	if (rc && !(rc == -ENOMSG && rb >= UMTS_SRB_NAS && r.kind == UMTS_DOWNLINK_TRANSFER && !u->side[r.domain].secure)) return;	/* 8.5.10.1 */
	switch (r.kind) {
	case UMTS_DOWNLINK_TRANSFER: nas_in(u, r.domain, umts_rrc_nas(sdu, &r), r.nas_size); break;
	case UMTS_BEARER_SETUP:
		if (r.fast && !u->dch) { (void)send(u, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_BEARER_FAILURE, .transaction = r.transaction}); break; }
		if (r.speech) {						/* the call's bearers: to the dedicated channel; a call that came rings and is answered */
			u->speech = true;
			(void)send(u, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_BEARER_COMPLETE, .transaction = r.transaction, .start[UMTS_PS] = umts_link_start(&u->link)});
			if (u->call_head & 8) say(u, UMTS_CC_ALERTING, 0, NULL), say(u, UMTS_CC_CONNECT, 0, NULL), u->call = UMTS_CALL_RINGING;
			break;
		}
		u->link.data = true, u->online = u->session, u->mute = r.deaf, u->link.big = r.big, u->link.fast = r.fast;
		r = (struct umts_rrc){.kind = UMTS_BEARER_COMPLETE, .transaction = r.transaction, .start[UMTS_PS] = umts_link_start(&u->link)};
		umts_cipher_data(&u->link, r.start[UMTS_PS]);
		(void)send(u, UMTS_SRB_CMD, &r);
		break;
	case UMTS_CELL_UPDATE_CONFIRM:
		if (u->state != UMTS_UE_UPDATING) break;
		u->state = UMTS_UE_CONNECTED;
		if (r.crnti) u->link.crnti = r.crnti;
		(void)send(u, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_MOBILITY_CONFIRM, .transaction = r.transaction});
		break;
	case UMTS_PAGING2: if (r.domain == UMTS_CS) u->want |= UMTS_WANT_ANSWER; break;
	case UMTS_SIDE_RELEASE:
		u->side[r.domain].asked = u->side[r.domain].secure = false;
		if (r.domain == UMTS_CS) cut(u);
		break;
	case UMTS_RELEASE:
		if (u->state == UMTS_UE_LEAVING) break;
		u->state = UMTS_UE_LEAVING, u->link.hold = false;
		(void)send(u, UMTS_SRB_CMD, &(struct umts_rrc){.kind = UMTS_RELEASE_COMPLETE, .transaction = r.transaction});
		break;
	default: break;
	}
}

void umts_ue_rx(struct umts_ue *u, const uint8_t block[UMTS_BLOCK], uint32_t now)
{
	struct umts_mac m;
	if (u->state == UMTS_UE_IDLE || !umts_mac_read(true, block, &m)) return;
	if (m.rb && (u->state < UMTS_UE_CONNECTED || m.name != (m.by_urnti ? u->link.urnti : u->link.crnti))) return;
	if (m.rb == 0) {			/* also when the signalling bearers have failed */
		const bool failed = u->link.failed;
		u->link.failed = false;
		umts_link_rx(&u->link, &m, now);
		if (u->state != UMTS_UE_IDLE) u->link.failed |= failed;
	} else umts_link_rx(&u->link, &m, now);
	ask(u);
}

/* 25.331 8.3.1 */
static void cell_update(struct umts_ue *u, uint8_t block[UMTS_BLOCK])
{
	uint8_t msg[UMTS_BLOCK];
	const struct umts_rrc r = {.kind = UMTS_CELL_UPDATE, .urnti = u->link.urnti, .cause = u->link.failed ? 6 : UMTS_SAME_SERVICE_AREA, .rlc_error = u->link.failed};
	(void)umts_rrc_write(&r, u->link.seal.on, msg, sizeof(msg));
	if (u->link.seal.on) umts_seal(&u->link, 0, msg, UMTS_CCCH_BITS);
	umts_mac_common_up(msg, sizeof(msg), block);
}

bool umts_ue_tx(struct umts_ue *u, uint32_t now, uint8_t block[UMTS_BLOCK])
{
	const bool due = !u->tries || now - u->at >= (u->state == UMTS_UE_UPDATING ? t302 : t300);
	switch (u->state) {
	case UMTS_UE_ASKING:
		if (!due) return false;
		if (u->tries > n300) return u->failures++, idle(u), false;
		uint8_t msg[UMTS_BLOCK];
		const struct umts_rrc r = {.kind = UMTS_REQUEST, .who = u->who, .cause = u->want & UMTS_WANT_DATA ? UMTS_CAUSE_DATA : UMTS_CAUSE_REGISTRATION};
		(void)umts_rrc_write(&r, false, msg, sizeof(msg));
		umts_mac_common_up(msg, sizeof(msg), block);
		break;
	case UMTS_UE_CONNECTED:
		if (!u->link.failed) return umts_link_tx(&u->link, now, block);
		u->state = UMTS_UE_UPDATING, u->tries = 0;
		/* fall through */
	case UMTS_UE_UPDATING:
		if (!due && u->tries) return false;
		if (u->tries > n302) return u->failures++, idle(u), false;
		cell_update(u, block);
		break;
	case UMTS_UE_LEAVING: {		/* until the cell has our last message */
		const bool more = umts_link_tx(&u->link, now, block);
		if (u->link.failed || (!umts_link_busy(&u->link, UMTS_SRB_CMD) && !umts_link_owes(&u->link))) idle(u);
		return more;
	}
	default: return false;
	}
	u->tries++, u->at = now;
	return true;
}

int umts_ue_start(struct umts_ue *u, unsigned want, uint32_t now)
{
	for (unsigned side = 0; side < 2; side++) if (want & 1U << side && u->side[side].cause && !u->side[side].registered) return -EACCES;
	u->want |= (uint8_t)want;
	if (u->state == UMTS_UE_IDLE) {
		umts_rrc_imsi(u->sim->imsi, &u->who, &u->route);
		u->state = UMTS_UE_ASKING, u->tries = 0, u->at = now;
	} else ask(u);
	return 0;
}

int umts_ue_send_ip(struct umts_ue *u, uint8_t *ip, size_t size)
{
	return u->online && u->state == UMTS_UE_CONNECTED ? umts_link_send(&u->link, UMTS_RB_DATA, ip, size) : -ENOTCONN;
}

void umts_ue_lost(struct umts_ue *u, uint32_t now)
{
	if (u->state == UMTS_UE_CONNECTED) u->state = UMTS_UE_UPDATING, u->tries = 0, u->at = now;
}

int umts_ue_send_text(struct umts_ue *u, const char *number, const char *text, unsigned part, uint32_t now)
{
	const uint8_t ref = (uint8_t)(u->ref + !u->passing);
	if (!u->side[UMTS_CS].registered) return -ENOTCONN;
	if (u->size) return -EBUSY;
	u->size = (uint8_t)(number ? nr_text_part(false, 0, ref, u->sim->center[0] ? u->sim->center : "0", number, text, part, u->text, sizeof(u->text)) : nr_text_room(0, ref, u->text));
	if (!u->size) return -ENOENT;
	if (u->passing && number) nr_text_again(u->text);
	u->ref = ref, u->text_state = NR_TEXT_MESSAGE, u->passing = false;
	return umts_ue_start(u, UMTS_WANT_TEXT, now);
}

int umts_ue_call(struct umts_ue *u, const char *number, uint32_t now)
{
	if (!u->side[UMTS_CS].registered) return -ENOTCONN;
	if (u->call || u->dial[0]) return -EBUSY;
	strncpy(u->dial, number, sizeof(u->dial) - 1), u->call_cause = 0;
	return umts_ue_start(u, UMTS_WANT_CALL, now);
}

void umts_ue_hangup(struct umts_ue *u)
{
	u->dial[0] = 0;
	if (u->call && u->call != UMTS_CALL_ENDING) say(u, UMTS_CC_DISCONNECT, UMTS_CC_NORMAL, NULL), u->call = UMTS_CALL_ENDING;
}

bool umts_ue_paged(struct umts_ue *u, const uint8_t block[30], uint32_t now)
{
	const int side = u->state == UMTS_UE_IDLE ? umts_paged(block, (const uint8_t *const[]){u->side[0].registered ? u->side[0].tmsi : NULL, u->side[1].registered ? u->side[1].tmsi : NULL}) : -1;
	return side >= 0 && umts_ue_start(u, side == UMTS_CS ? UMTS_WANT_ANSWER : UMTS_WANT_DATA, now) == 0;
}

void umts_ue_leave(struct umts_ue *u)
{
	uint8_t msg[10] = {UMTS_GMM, UMTS_DETACH_REQUEST, 9 /* switched off; packets */, 0x18};
	if (u->state == UMTS_UE_CONNECTED && u->side[UMTS_PS].registered) (void)umts_mobile_tmsi(u->side[UMTS_PS].tmsi, msg + 4), (void)nas(u, UMTS_PS, msg, sizeof(msg));
	u->side[0].registered = u->side[1].registered = u->session = false, u->want = 0;
}

void umts_ue_cell(struct umts_ue *u, int mcc, int mnc, int mnc_digits, unsigned area)
{
	const char digits[6] = {(char)(mcc / 100), (char)(mcc / 10 % 10), (char)(mcc % 10), (char)(mnc_digits == 3 ? mnc % 10 : 15), (char)(mnc_digits == 3 ? mnc / 100 : mnc / 10),
				(char)(mnc_digits == 3 ? mnc / 10 % 10 : mnc % 10)};
	(void)nr_bcd(u->plmn, digits, 6);
	u->area[0] = (uint8_t)(area >> 8), u->area[1] = (uint8_t)area;
}

void umts_ue_init(struct umts_ue *u, const struct s3_softsim_profile *sim, struct s3_softsim_sequence *sequence)
{
	*u = (struct umts_ue){.uia = u->uia, .uea = u->uea, .ip_in = u->ip_in, .inbox = u->inbox, .context = u->context, .dch = u->dch, .apn = u->apn, .sim = sim, .sequence = sequence};
	u->link.uia = u->uia, u->link.uea = u->uea, u->link.deliver = deliver, u->link.context = u, u->link.tx = u->store, u->link.rx = u->in, u->link.work = u->work, u->link.id = 1;
	umts_link_reset(&u->link, false);
}
