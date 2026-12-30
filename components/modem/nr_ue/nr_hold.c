/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nr_hold.h: one sign-in, and the phone's life after it: connected, let go and resting (it listens for its page), back with the keys it has. */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "esp_rom_crc.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "board_xtal.h"
#include "lte_phy_internal.h"
#include "lte_ue_priv.h"
#include "nr_connect.h"
#include "nr_hold.h"
#include "scan.h"
#include "sdr_os.h"
#include "sms.h"

#define P sdr_console_printf

static struct lte_ue me;		/* only its state, settings and status */
static struct s3_softsim_profile card;	/* never printed */
static struct s3_softsim_sequence sequence;
static struct nr_air air;
static int gain = 60;			/* the receiver's */
enum { board_dbm = 1 /* the signal that would fill the receiver at gain step 0, by its noise: good to some 6 dB */ };
static bool measured;			/* the crystal's value came from the board's memory */
static unsigned silent;			/* packets since the last one that came */
static int64_t silent_at;		/* when the first of them went */

void nr_search(int band, int32_t khz)
{
	static unsigned vain;
	int n;
	esp_sdr_fastlock_enable(0);	/* it knows whole MHz only, the search tunes between them */
	/* The search captures in bank 0 only and works in the two others, which lie side by side. */
	_Static_assert(SCAN_FLOATS * sizeof(float) <= 2 * 65536, "the search fits two banks");
	(void)scan_init((float *)esp_sdr_rx_ring_bank(2));
	(void)esp_sdr_rx_set_gain(gain);
	/* Around the crystal's value of the last cell, else the stored one. It moves by several ppm with the temperature: every third search in vain looks wider. */
	if (air.ppb && esp_sdr_set_freq_corr_ppb(air.ppb) == 0) measured = true;
	nr_scan(band, khz, measured && ++vain % 3);
	(void)nr_scan_found(&n);
	if (n) vain = 0;
}

int nr_find(int32_t khz, int pci)
{
	struct nr_air *const l = &air;
	const struct nr_found *f = NULL;
	uint8_t out[NR_BLOCK];
	int n = 0;
	/* The gain by the level of the SSB: 34 dB under full scale, some 0.8 dB a step. Lower, a weak cell drowns in the receiver's own noise; higher, a loaded one is cut off. */
	for (int looks = 3; looks; looks--) {
		const int before = gain;
		nr_search(0, khz);
		f = nr_scan_found(&n);
		for (; n && (!f->c.mib || f->u != 1 || (pci >= 0 && f->c.pci != pci)); n--) f++;
		gain = n ? before + (int)(1.25f * (-34.0f - f->c.signal_db)) : 60;
		gain = gain < 40 ? 40 : gain > 70 ? 70 : gain;
		if (n && abs(gain - before) <= 8) break;
	}
	if (!n) return P("sib1: no such cell\n"), -ENODEV;
	(void)esp_sdr_rx_set_gain(gain);
	*l = (struct nr_air){.camp = {.ssb_khz = f->khz, .pci = f->c.pci, .ssb = f->c.ssb, .kssb = f->c.kssb, .coreset0 = f->c.coreset0, .ss0 = f->c.ss0, .first_pilot = f->c.dmrs, .barred = f->c.barred},
			      .dbm = f->c.signal_db - 21.0f /* its 127 tones */ - 0.87f * (float)gain + board_dbm};
	int rc = nr_air_start(l, f->t_pss, f->c.sfn, f->c.half, f->hz, esp_sdr_get_freq_corr_ppb());
	if (rc == 0) rc = nr_air_sib1(l, 200, out);
	if (rc <= 0) return P("sib1: PCI %d: not read (%d)\n", l->camp.pci, rc), rc ? rc : -ENOMSG;
	/* The message names a place: shown are its size, checksum and what the phone needs of it. */
	const struct nr_sib1 *s = &l->camp.sib;
	P("sib1: PCI %d: %d bytes, checksum %08lx; uplink %d blocks from %ld kHz, preamble: index %d, block %d, %d numbers, zone %d; window %d, contention %d ms, "
	  "Msg3 rows %d, PUCCH set %d; paging: %d frames of %d; lists %d networks%s%s; signal %.0f dBm, %.1f dB over the noise; offset %.0f Hz, clock %ld ppb\n", l->camp.pci, rc, (unsigned long)esp_rom_crc32_le(0, out, (uint32_t)rc), s->up.prbs,
	  (long)l->camp.up_khz, s->prach_index, s->prach_start, s->preambles, s->prach_zone, s->ra_window_slots, s->contention_sf, s->npusch, s->pucch_set, s->page_frames, s->page_cycle, s->networks,
	  s->reserved ? ", reserved for the operator" : "", l->camp.barred ? ", barred" : "", (double)l->dbm, (double)l->noise_db, (double)l->camp.rx.cfo_hz, (long)l->ppb);
	return 0;
}

#if CONFIG_LTE_NETIF_ALLOW_TX
enum { sign_in_ms = 15000, away_ms = 30000, tell_ms = 1000 /* after a refusal the cell may say more: a release, where to go instead */, leave_ms = 1500, text_ms = 30000, room_ms = 10000 /* a refused text: then the network hears that there is room */,
       ahead = 250 /* bytes that may wait in the phone: two blocks of our cell */ };

static struct nr_ue ue;
static struct nr_connection c;
static const struct lte_ue_hold *hooks;		/* the last hold's */
static uint8_t packet[LTE_UE_HOLD_MTU];		/* the one that ended the rest */
static size_t packet_size;
static struct {
	enum { TEXT_NONE, TEXT_WAITS, TEXT_SENT } state;	/* ours is filled by its writer while this is TEXT_NONE */
	unsigned part;
	int64_t at, room_at;
	char number[24], text[2 * 459 + 1];
	struct nr_inbox box;
} *text;	/* from the first time they are asked for */

static int64_t ms(void) { return sdr_uptime_ms(); }
static bool keep(void) { return !hooks->keep || hooks->keep(hooks->arg); }
static void ip_in(void *context, const uint8_t *ip, size_t size) { (void)context, silent = 0, hooks->dl(hooks->arg, ip, size); }

static void text_over(bool good)
{
	__atomic_store_n(&text->state, TEXT_NONE, __ATOMIC_RELEASE);
	if (hooks->text_done) hooks->text_done(hooks->arg, good);
}
static bool text_waits(void) { return ue.inbox && __atomic_load_n(&text->state, __ATOMIC_ACQUIRE) == TEXT_WAITS; }
static bool room_due(void) { return ue.inbox && text->box.full && ms() > text->room_at; }

/* A connected phone's packets and its text. */
static void serve(void)
{
	while (nr_ue_waiting(&ue) < ahead) {
		size_t room = sizeof(packet), n = packet_size;
		uint8_t *const to = nr_link_room(&ue.link, NR_DRB, &room);
		if (!to || room < sizeof(packet)) break;	/* before it leaves its queue */
		if (n) memcpy(to, packet, n), packet_size = 0;
		else n = hooks->next_ul(hooks->arg, to, room);
		if (!n) break;
		if (!silent++) silent_at = ms();
		(void)nr_link_commit(&ue.link, NR_DRB, (int)n);
	}
	if (!ue.inbox) return;
	if (text->state == TEXT_SENT) {
		if (ue.text_state == NR_TEXT_REPORT) text->part++, text->state = TEXT_WAITS;
		else if (ue.text_state != NR_TEXT_MESSAGE || ms() - text->at > text_ms) text_over(false);
	}
	if (!text->box.full) text->room_at = ms() + room_ms;
	if (ue.text_state == NR_TEXT_MESSAGE && ms() - text->at < text_ms) return;	/* one at a time */
	if (room_due()) {
		if (nr_ue_send_text(&ue, NULL, NULL, 0) == 0) text->box.full = false, text->at = ms();
	} else if (text_waits()) {
		const int rc = nr_ue_send_text(&ue, text->number, text->text, text->part);
		if (rc == 0) text->state = TEXT_SENT, text->at = ms();
		else if (rc != -EAGAIN) text_over(rc == -ENOENT);	/* the last part has gone */
	}
}

/* Let go: until something waits, or the cell calls (1), the hold ends (0), or the cell is gone (-ETIMEDOUT). */
static int rest(void)
{
	P("5g: resting\n");
	for (int rc = 0; keep(); rc = nr_connection_idle(&c)) {
		if (rc < 0) return rc;
		if (!packet_size) packet_size = hooks->next_ul(hooks->arg, packet, sizeof(packet));
		if (rc || packet_size || text_waits() || room_due()) return P("5g: back: %s\n", rc ? "called" : "something to send"), 1;
	}
	return 0;
}

/* Refusals (24.501 5.5.1.2.5): for the card anywhere, for this network, for this area; or only for some time. */
static struct { enum { FOR_NOW, FOR_CARD, FOR_NETWORK, FOR_AREA } what; uint8_t cause, tries; int mcc, mnc; uint32_t tac; int64_t until; } bar;

static int64_t minutes(unsigned least, unsigned most)
{
	uint32_t r;
	sdr_random_fill(&r, sizeof(r));
	return 60000LL * (least + r % (most - least + 1));
}

static void refused(void)
{
	const struct nr_sib1 *s = &air.camp.sib;
	const uint8_t cause = ue.cause;
	const bool known = ue.refusal[1];	/* signed: from the network itself. Else a false cell may have said it: not for ever (5.3.20.2, T3247) */
	const int32_t busy = known ? ue.wait_s[0] : -1, again = ue.wait_s[1];	/* T3346, T3502 */
	bar.cause = cause, bar.mcc = s->mcc, bar.mnc = s->mnc, bar.tac = s->tac;
	bar.what = cause == 3 || cause == 6 || cause == 7 ? FOR_CARD : cause == 11 || cause == 27 || cause == 31 || cause == 62 || cause == 73 ? FOR_NETWORK :
		   cause == 12 || cause == 13 || cause == 15 ? FOR_AREA : FOR_NOW;
	int64_t wait = known ? INT64_MAX / 2 : minutes(30, 60);
	if (cause == 22) wait = busy > 0 ? 1000LL * busy : busy == -2 ? INT64_MAX / 2 : minutes(15, 30);
	else if (bar.what == FOR_NOW) wait = ++bar.tries % 5 ? 10000 /* T3511 */ : 1000LL * (again > 0 ? again : 720);
	bar.until = ms() + wait;
}

static bool at_home(const struct nr_net *n)
{
	int mcc = 0, mnc = 0;
	for (int i = 0; i < 3; i++) mcc = 10 * mcc + (card.imsi[i] & 15);
	for (int i = 0; i < n->mnc_digits; i++) mnc = 10 * mnc + (card.imsi[3 + i] & 15);
	return n->mcc == mcc && n->mnc == mnc;
}

/* Why the cell whose SIB1 was just read is not for this phone, or NULL; its network is chosen then: the card's own, if it is there. 38.304 5.3.1. */
static const char *unsuitable(const struct lte_ue_tower *t)
{
	struct nr_sib1 *s = &air.camp.sib;
	int i = 0;
	while (i < s->networks && i < NR_NETS && !at_home(&s->net[i])) i++;
	const bool home = i < s->networks && i < NR_NETS, test = !strncmp(card.imsi, "001", 3) || !strncmp(card.imsi, "999", 3);
	nr_sib1_choose(s, ue.network = home ? (uint8_t)i : 0);
	if (air.camp.barred || s->other) return "barred";
	if (s->reserved && !(home && card.classes & (1U << 11 | 1U << 15))) return "reserved for its operator (cards of its own with access class 11 or 15)";
	/* Test cards on test networks only: the number goes out unprotected, and theirs is nobody's. Any other card only in a build with the board's own device
	 * number, and to the cell that is named by its number. */
	if (test ? !home : s->mcc == 1 || s->mcc == 999 || t->pci > 1007 || !strcmp(S3_LTE_NAS_IMEISV, "0000000000000001")) return "not for this card and build (test cards: their own test network)";
	if (ms() < bar.until && (bar.what == FOR_CARD || bar.what == FOR_NOW || (bar.mcc == s->mcc && bar.mnc == s->mnc && (bar.what == FOR_NETWORK || bar.tac == s->tac)))) return "it has refused this card";
	return NULL;
}

static int look_at(const struct lte_ue_tower *t, int32_t khz, int pci)
{
	const int rc = nr_find(khz, pci);
	const char *const why = rc ? NULL : unsuitable(t);
	if (why) P("5g: cell %d: %s\n", air.camp.pci, why);
	return why ? -EPERM : rc;
}

/* The named cell; or the one of the last time, else the strongest of band n1 that is for us (38.304 5.2.3.2). 0, or an error of nr_find(), -EPERM: none for us. */
static int choose(const struct lte_ue_tower *t)
{
	enum { most = 6 };
	struct { int32_t khz; int pci; float db; } best[most] = {0};
	const int pci = t->pci < 1008 ? t->pci : -1;
	int32_t khz = (int32_t)t->dl_khz, last = 0;
	(void)board_value_load("nr_khz", &last);
	int rc = khz ? look_at(t, khz, pci) : last ? look_at(t, last, pci) : -ENODEV, n;
	if (rc && !khz) {
		gain = 60;
		nr_search(1, 0);
		const struct nr_found *f = nr_scan_found(&n);
		for (; n--; f++) {	/* the strongest first */
			int k = most;
			if (!f->c.mib || f->u != 1 || f->c.barred || (pci >= 0 && f->c.pci != pci)) continue;
			for (; k && (!best[k - 1].khz || best[k - 1].db < f->c.signal_db); k--) if (k < most) best[k] = best[k - 1];
			if (k < most) best[k].khz = f->khz, best[k].pci = f->c.pci, best[k].db = f->c.signal_db;
		}
		for (int k = 0; rc && k < most && best[k].khz; k++) rc = look_at(t, best[k].khz, best[k].pci);
	}
	if (rc == 0 && last != air.camp.ssb_khz) (void)board_value_store("nr_khz", air.camp.ssb_khz);	/* the radio rests */
	return rc;
}

/* What the network said beside its cause, as shapes: the numbers of its NAS messages, the refusal's elements by tag and size, its two waiting times, the release. */
static void told(void)
{
	const uint8_t r = ue.release;
	P("5g: heard");
	for (int i = 0; i < ue.heard_n; i++) P(" %02x", ue.heard[i]);
	P("; refusal: %d bytes, %s, behind the cause (tag:bytes)", ue.refusal[0], !ue.refusal[0] ? "none taken" : ue.refusal[1] ? "signed" : "in the clear");
	for (size_t i = 2; i < sizeof(ue.refusal) && ue.refusal[i]; i += 2) P(" %02x:%d", ue.refusal[i], ue.refusal[i + 1]);
	if (ue.refusal[0]) P("; T3346 %ld s, T3502 %ld s (-1: not said, -2: off)", (long)ue.wait_s[0], (long)ue.wait_s[1]);
	P("; release %02x: %s%s%s%s\n", r,
	  !ue.released ? "none" : !(r & 0x20) ? "plain" : r & 0x80 ? "to LTE" : "to another 5G frequency", r & 0x10 ? ", cells' priorities" : "", r & 8 ? ", to inactive" : "", r & 4 ? ", this frequency put back" : "");
}

/* A connection from its access on, until it ends: why, as nr_connection_step(); 0: the hold is to end. *online: the interface has its address; *seen: when
 * the phone was last online. */
static int connected(bool *online, int64_t *seen)
{
	static const char *const names[] = {"idle", "set-up", "signing in", "secure", "registered", "online", "refused"};
	static const uint8_t stage[] = {LTE_UE_STAGE_ACCESS, LTE_UE_STAGE_ACCESS, LTE_UE_STAGE_SETUP, LTE_UE_STAGE_SECURITY, LTE_UE_STAGE_ATTACH, LTE_UE_STAGE_BEARER, LTE_UE_STAGE_SETUP};
	const int64_t t0 = ms();
	int64_t until = t0 + sign_in_ms;
	bool ending = false;
	int state = -1;
	ue.session_cause = ue.text_state = 0;
	int rc = nr_connect(&c, air.camp.sib.tries);
	P("5g: access %d (step %d, %d since the start) after %d ms; %.0f dBm of the cell here; it wants the first preamble with %.0f dBm, a block with %.0f %+.0f; at most %.0f go out\n", rc, (int)c.access.step, c.n.accesses, (int)(ms() - t0),
	  (double)air.dbm, (double)nr_camp_preamble_dbm(&air.camp, 0, air.dbm), (double)nr_camp_block_dbm(&air.camp, &ue.ded, 12, air.dbm), (double)c.access.more_db, (double)nr_send_most(&air, &ue.ded, c.most));
	while (rc == 0) {
		rc = nr_connection_step(&c);
		if (ue.state != state) {
			state = ue.state;
			me.status.stage = stage[state];
			P("5g: %s after %d ms\n", names[state], (int)(ms() - t0));
			if (state == NR_UE_ONLINE) {
				/* The algorithms in use, by their numbers (NEA, NIA; 0: none), never keys. We take no integrity but NIA2. */
				const struct nr_link *k = &ue.link;
				P("keys: NAS cipher %d integrity %d, radio cipher %d integrity %d (data bearer: integrity %d)\n", ue.nas.on ? ue.nas.nea : 0, ue.nas.on ? 2 : 0,
				  k->cipher_tx && k->cipher_rx ? k->nea : 0, k->secure ? 2 : 0, k->secure && k->rb[NR_DRB].cfg.integrity ? 2 : 0);
				static uint8_t ip[4];	/* a new sign-in may bring another one */
				if (!*online || memcmp(ip, ue.ip, 4)) memcpy(ip, ue.ip, 4), hooks->up(hooks->arg, ue.ip, ue.dns);
				*online = true;
			}
		}
		const int64_t now = ms();
		if (state == NR_UE_ONLINE) *seen = now, until = now + sign_in_ms, serve();
		/* Refused, or we do not trust it (cause; 9, 10: it only has forgotten us), or no session: it may say more, then it is over. */
		if (!ending && (state == NR_UE_REFUSED || ue.cause > 10 || ue.session_cause || ue.resyncs > 1)) ending = true, until = now + tell_ms;
		if (rc == 0 && now > until) rc = -ETIMEDOUT;
		if (keep()) continue;
		if (nr_ue_leave(&ue) == 0) for (const int64_t t = ms(); rc == 0 && ms() - t < leave_ms;) rc = nr_connection_step(&c);
		P("5g: signed off (%d)\n", rc);
		return 0;
	}
	nr_ue_lost(&ue);
	if (ue.inbox && text->state == TEXT_SENT) text_over(false);	/* its report was this connection's */
	return rc;
}

static lte_ue_err_t hold(const struct lte_ue_tower *t)
{
	bool online = false;
	memset(&ue, 0, sizeof(ue));
	int lost = 0, rc = choose(t);
	if (rc) return rc == -ENODEV || rc == -EPERM ? LTE_UE_ERR_NO_TOWER : rc == -ENOTSUP ? LTE_UE_ERR_TOWER_NOT_SUPPORTED : LTE_UE_ERR_NO_SYSTEM_INFO;
	const struct nr_sib1 *s = &air.camp.sib;
	const int32_t khz = air.camp.ssb_khz;
	const int pci = air.camp.pci;
	ue.ip_in = ip_in, silent = 0;
	if (hooks->text_in && text) text->box.in = hooks->text_in, text->box.arg = hooks->arg, ue.inbox = &text->box, text->part = 0;
	nr_ue_init(&ue, &card, &sequence);
	nr_ue_cell(&ue, s->mcc, s->mnc, s->mnc_digits);
	c = (struct nr_connection){.air = &air, .ue = &ue, .most = me.config.tx_gain};
	packet_size = 0;
	if (nr_access_prepare(&air, 0)) return LTE_UE_ERR_RADIO_FAILED;
	lte_ue_err_t end = LTE_UE_OK;
	for (int64_t seen = ms();;) {
		rc = connected(&online, &seen);
		if (rc == 0) break;
		if (ue.state == NR_UE_REFUSED || ue.cause > 10 || ue.unable || ue.resyncs > 1 || ue.session_cause) {
			P("5g: %s, cause %d, of the session %d\n", ue.unable ? "the cell's settings are more than this phone can do" : ue.state == NR_UE_REFUSED ? "refused by the network" :
			  ue.session_cause ? "no data session" : "stopped by the phone: the network's proof or its security is not right", ue.cause, ue.session_cause);
			told();
			/* 20 to 26 are our own words for a network without the card's key, but for 22: congestion, only for now. */
			const bool only_here = ue.cause >= 20 && ue.cause <= 26;
			if (ue.state == NR_UE_REFUSED && (!only_here || ue.cause == 22)) refused();
			end = ue.unable ? LTE_UE_ERR_TOWER_NOT_SUPPORTED : ue.session_cause ? LTE_UE_ERR_NO_BEARER : ue.cause == 3 || (only_here && ue.cause != 22) || ue.state != NR_UE_REFUSED ? LTE_UE_ERR_SIM_AUTH_FAILED : LTE_UE_ERR_NETWORK_REJECTED;
			break;
		}
		if (!online) {
			end = c.access.step < NR_AT_RESPONSE ? LTE_UE_ERR_NO_ACCESS_RESPONSE : c.access.step < NR_AT_ANSWER ? LTE_UE_ERR_ACCESS_LOST : LTE_UE_ERR_NO_ANSWER;
			break;
		}
		if (rc == -ECONNRESET && ue.released && ue.registered) {
			if ((rc = rest()) == 0) break;
			seen = ms();
		}
		/* Something to send, or called; or the cell has forgotten us: a new sign-in. */
		if ((rc == 1 || (rc == -ECONNRESET && ue.released)) && ms() - seen < away_ms) continue;
		P("5g: link lost (%d), %d so far\n", rc, ++lost);
		silent = 0;
		while (ms() - seen < away_ms && keep() && (rc = look_at(t, khz, pci)) != 0) {
		}
		if (rc || ms() - seen >= away_ms || nr_access_prepare(&air, 0)) break;
	}
	P("5g: link over; power commands %+.0f dB for blocks, %+.0f for answers; lost %d times; accesses %d; down %d blocks, %d again, %d unread, error %d; up %d orders, %d again; %d too late, %d not possible (%d want a channel report), asked %d times by access, %d by request; "
	  "ready after an order %d us, after a block %d us; stack unused %u\n", (double)c.up_db, (double)c.answer_db, lost, c.n.accesses, c.n.blocks, c.n.repeats, c.n.unread, c.n.error, c.n.orders, c.n.again, c.n.late, c.n.odd, c.n.reports, c.n.asked,
	  c.n.requests, c.n.up_us, c.n.answer_us, (unsigned)uxTaskGetStackHighWaterMark(NULL));
	return online ? LTE_UE_OK : end;
}
#endif

/* lte_ue.h */

struct lte_ue *lte_ue_get(void) { return &me; }

lte_ue_err_t lte_ue_start(const struct lte_ue_config *config, lte_ue_t **handle)
{
	int32_t ppb;
	if (!config || !handle) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (me.busy) return LTE_UE_ERR_RADIO_BUSY;
	me.config = *config;
	*handle = &me;
	if (me.state != LTE_UE_STATE_OFF) return LTE_UE_OK;
	measured = board_xtal_load(&ppb) == 0;
	int rc = sdr_phy_worker_start();
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(config->xtal_ppb);
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc) return P("5g: radio start failed (%d)\n", rc), LTE_UE_ERR_RADIO_FAILED;
	nr_front_init();
	me.state = LTE_UE_STATE_IDLE;
	return LTE_UE_OK;
}

void s3_softsim_set(const struct s3_softsim_profile *p)
{
	card = *p;
	memset(&sequence, 0, sizeof(sequence));
#if CONFIG_LTE_NETIF_ALLOW_TX
	memset(&bar, 0, sizeof(bar));
#endif
}
void s3_softsim_clear(void) { s3_softsim_set(&(struct s3_softsim_profile){0}); }
bool s3_softsim_loaded(void) { return card.imsi[0]; }
void s3_softsim_keep(bool on) { (void)on; }	/* after a crash the card is gone, as after any reset (LTE_NETIF_BACK_AFTER_CRASH) */
bool s3_softsim_recall(bool crashed) { (void)crashed; return false; }

lte_ue_err_t lte_ue_disconnect(lte_ue_t *ue) { return ue && !ue->busy ? LTE_UE_OK : LTE_UE_ERR_RADIO_BUSY; }	/* the sender is on for its blocks only */

void lte_ue_status(const lte_ue_t *ue, struct lte_ue_status *out)
{
	*out = ue->status, out->state = ue->state;
	out->silent_s = silent < 3 ? 0 : (uint16_t)((sdr_uptime_ms() - silent_at) / 1000);
}

lte_ue_err_t lte_ue_hold(lte_ue_t *ue, const struct lte_ue_tower *tower, const struct lte_ue_hold *h)
{
	if (!ue || !tower || !h || !h->next_ul || !h->dl || !h->up || (h->text_in && !h->text_done) || ue->state == LTE_UE_STATE_OFF || !ue->config.allow_tx) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (!s3_softsim_loaded()) return LTE_UE_ERR_NO_SIM;
	if (ue->busy) return LTE_UE_ERR_RADIO_BUSY;
#if CONFIG_LTE_NETIF_ALLOW_TX
	if (h->text_in && !text) text = calloc(1, sizeof(*text));
	hooks = h;
	ue->busy = true, ue->state = LTE_UE_STATE_CONNECTING, ue->status.stage = LTE_UE_STAGE_SYNC;
	ue->status.last_error = hold(tower);
	ue->busy = false, ue->state = LTE_UE_STATE_IDLE;
	return ue->status.last_error;
#else
	return LTE_UE_ERR_INVALID_ARGUMENT;
#endif
}

lte_ue_err_t lte_ue_send_text(const char *number, const char *what)
{
#if CONFIG_LTE_NETIF_ALLOW_TX
	uint8_t cp[190];
	if (!number || !what || !hooks || !hooks->text_in || !text || strlen(number) >= sizeof(text->number) || strlen(what) >= sizeof(text->text) ||
	    nr_text_part(false, 0, 0, "0", number, what, NR_TEXT_PARTS, cp, sizeof(cp))) return LTE_UE_ERR_INVALID_ARGUMENT;	/* a part too many */
	if (__atomic_load_n(&text->state, __ATOMIC_ACQUIRE) != TEXT_NONE) return LTE_UE_ERR_RADIO_BUSY;
	strcpy(text->number, number), strcpy(text->text, what), text->part = 0;
	__atomic_store_n(&text->state, TEXT_WAITS, __ATOMIC_RELEASE);
	return LTE_UE_OK;
#else
	(void)number, (void)what;
	return LTE_UE_ERR_INVALID_ARGUMENT;
#endif
}
