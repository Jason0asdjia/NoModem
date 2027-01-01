/* SPDX-License-Identifier: AGPL-3.0-or-later */

#include "lte_ue_priv.h"

#include <stdlib.h>
#include <string.h>

#include "sms.h"
#include "uicc/utils.h"

/* The loaded profile (RAM: a reset empties it); SQN state and session live in RTC memory. */
static struct s3_softsim_profile loaded_profile;

/* USIM SQN state (TS 33.102 C.2) in RTC slow memory; a tagged checksum tells it from power-on noise. */
#define SQN_STATE_MAGIC 0x53514e31U /* "SQN1" */
static SDR_RTC_NOINIT struct {
	uint32_t magic, check;
	struct s3_softsim_sequence sequence;
} sqn_state;

static uint32_t fnv(const void *data, size_t size)
{
	const uint8_t *bytes = data;
	uint32_t hash = 2166136261U;
	for (size_t i = 0; i < size; i++) hash = (hash ^ bytes[i]) * 16777619U;
	return hash;
}

static uint32_t sqn_check(void)
{
	return fnv(&sqn_state.sequence, sizeof(sqn_state.sequence));
}

static void sqn_reset(void)
{
	ss_memzero(&sqn_state.sequence, sizeof(sqn_state.sequence));
	sqn_state.check = sqn_check();
	sqn_state.magic = SQN_STATE_MAGIC;
}

/* One attach's SRB1 session (NAS/AS security, PDCP COUNTs, bearer) in RTC slow memory; CK, IK, K_eNB never kept.
 * The serving network is SIB1's (s3_softsim_set_serving_plmn), read before every sign-in. */
#define SESSION_MAGIC 0x53524232U /* "SRB2" */
static SDR_RTC_NOINIT struct {
	uint32_t magic;
	struct s3_lte_srb1_session s;
} session_state;

static struct s3_lte_srb1_session *session(void)
{
	struct s3_lte_srb1_session *s = &session_state.s;
	if (session_state.magic != SESSION_MAGIC) {
		ss_memzero(&session_state, sizeof(session_state));
		s3_lte_srb1_session_start(s);
		session_state.magic = SESSION_MAGIC;
	}
	s->nas.ue_eea = S3_LTE_NAS_UE_EEA;
	s->nas.ue_eia = S3_LTE_NAS_UE_EIA;
	s->srb2_tx = false; /* The rach_msg3 UL path sends on LCID 1 only. */
	return s;
}

/* A copy of the card, there only while the library runs: after a crash the phone comes back by itself (s3_softsim_recall). */
static SDR_RTC_NOINIT struct {
	uint32_t check;
	struct s3_softsim_profile profile;
} kept;
static bool recalled;	/* the session is from before the crash: the next hold goes on with it */

void s3_softsim_keep(bool on)
{
	ss_memzero(&kept, sizeof(kept));
	if (!on) return;
	kept.profile = loaded_profile;
	kept.check = fnv(&kept.profile, sizeof(kept.profile));
}

bool s3_softsim_recall(bool crashed)
{
	recalled = crashed && kept.profile.imsi[0] && kept.check == fnv(&kept.profile, sizeof(kept.profile));
	if (recalled) loaded_profile = kept.profile;
	else session_state.magic = 0, (void)session(), sqn_reset();
	s3_softsim_keep(false);
	return recalled;
}

static struct s3_lte_nas_sec *nas_sec(void)
{
	return &session()->nas;
}

/* The default bearer's user plane, restarted every attach (K_UPenc stays in the AS context). */
static struct s3_lte_up up_state;

static struct s3_lte_up_store up_store;

/* Hold mode (lte_ue_hold in lte_ue.h) */

/* Two packet slots (PDCP header + IP), alternating; started: this link's bearer is; told: the hold knows the address. */
static uint8_t hold_slot[2][S3_LTE_PDCP_DRB_HEADER + LTE_UE_HOLD_MTU];
static bool hold_started, hold_told;
/* The last packet taken, plain; again: it goes (once more) on the next link. back: that link starts with a Service Request;
 * idle: tries without a bearer, and links that took a packet and gave no sign of it, in a row. */
static uint8_t hold_ip[LTE_UE_HOLD_MTU], hold_idle;
static size_t hold_size;
static bool hold_again, hold_back, hold_paged;	/* paged: the network called */
static uint64_t hold_at;		/* the last packet's time, up or down */
static bool hold_asked;			/* nothing has come down since our last packet */
static bool hold_new;			/* the packet that goes again never went */
static unsigned hold_silent;		/* packets in a row, each one through or taken again, without a single piece of an answer; since when */
static uint64_t hold_silent_at;
enum { hold_silent_min = 3 };
/* So many tries, and so many seconds: then a new attach. Tries that nobody hears are short, and an attach would not be heard either. */
enum { hold_idle_max = 6, hold_idle_s = 15, hold_answer_s = 5 };
static uint64_t hold_failed;	/* when the first of them failed */
static const struct lte_ue_hold *hold_hooks;

/* The network knows us: a Service Request can bring the bearer back. */
static bool can_come_back(void)
{
	return (session()->bearer.flags & S3_LTE_BEARER_TMSI) && nas_sec()->state == S3_LTE_NAS_SEC_ACTIVE;
}

void s3_softsim_hold_set(const struct lte_ue_hold *hold)
{
	hold_hooks = hold;
	hold_back = recalled && can_come_back();
	recalled = hold_told = hold_asked = hold_paged = false;
	hold_silent = 0;
	hold_idle = 0;
}

static unsigned seconds_since(uint64_t cycles)
{
	return (unsigned)((sdr_cycles64() - cycles) / (1000000U * SDR_CYCLES_PER_US));
}

/* Text messages: the owner's task fills texts.cp while size is 0, the radio task does the rest. */
static struct s3_lte_texts *texts;	/* from the first time they are asked for */
static uint64_t text_at;	/* When ours went, or may go again, in cycles */
static bool text_silent;	/* No word came back about it: the link is given up */
static uint64_t mac_at;		/* The last block from the cell */
enum { text_wait_s = 40 /* TR1M (24.011 10): then its report must be here */, text_again_s = 3, text_room_s = 10, text_later = 41 /* as a temporary failure */ };

static bool text_waits(void)
{
	return s3_lte_texts && (session()->bearer.flags & S3_LTE_BEARER_TEXTS) && __atomic_load_n(&texts->size[0], __ATOMIC_ACQUIRE);
}

/* A cell that still has us sends something every second (timing commands), our own every ten (a probe): after a longer silence it has let us
 * go, and a new connection or its pages are the way to hear it again. (The 20 MHz phone asks the cell itself.) */
#if CONFIG_LTE_CELL_20MHZ
enum { link_silent_s = 3600 };
#else
enum { link_silent_s = 12 };
#endif

bool s3_softsim_hold_keep(void)
{
	const struct lte_ue_hold *h = hold_hooks;
	return !text_silent && (!hold_started || seconds_since(mac_at) < link_silent_s) && (!h->keep || h->keep(h->arg));
}

/* The next packet from the hold's source behind the PDCP header: its size, 0 none. */
static size_t hold_take(uint8_t *slot)
{
	const struct lte_ue_hold *h = hold_hooks;
	const bool fresh = !hold_again || hold_new;
	if (!hold_again) {
		const size_t n = h->next_ul(h->arg, hold_ip, sizeof(hold_ip));
		if (!n) return 0;
		hold_size = n;
	}
	hold_again = false;
	hold_at = sdr_cycles64();
	hold_new = false;
	if (fresh && !hold_asked) hold_silent = 0;
	if (fresh && !hold_silent++) hold_silent_at = hold_at;
	hold_asked = true;
	memcpy(slot + S3_LTE_PDCP_DRB_HEADER, hold_ip, hold_size);
	return hold_size;
}

unsigned s3_softsim_hold_silent(void) { return hold_asked && hold_silent >= hold_silent_min ? seconds_since(hold_silent_at) : 0; }

bool s3_softsim_hold_on(void)
{
	const struct lte_ue_hold *h = hold_hooks;
	const struct s3_lte_srb1_tx *tx = &up_state.tx;
	/* Something is half through; a packet not confirmed whose answer is here is not. */
	const bool open = tx->submitted < tx->length || (hold_asked && up_state.acked_sn != tx->next_sequence) || up_state.rx.seg_so || up_state.rx.sdu_open;
	if (hold_started && (!open || up_state.rx.pdus || up_state.status_pdus)) hold_idle = 0;
	else if (lte_ue_get()->facts.access_ret != -ECONNREFUSED && !hold_idle++) hold_failed = sdr_cycles64();	/* told to wait: that is no failure */
	const uint64_t ago = seconds_since(hold_at);
	const bool tired = hold_idle >= hold_idle_max && (!hold_told || seconds_since(hold_failed) >= hold_idle_s);
	hold_idle = MIN(hold_idle, hold_idle_max);
	/* The last packet goes again: not confirmed, its answer half here, or none yet: a cell that lets go confirms and drops it. */
	hold_again |= hold_started && hold_size && (open || (hold_asked && ago < hold_answer_s));
	if (hold_started || tired) hold_paged = false;	/* else the network's call is still to be answered */
	if (tired && !hold_again) hold_idle = 0;	/* nothing waits for it: later */
	hold_back = (hold_told || hold_back) && can_come_back() && !(tired && (hold_again || !hold_told));
	ss_memzero(&up_state, sizeof(up_state));
	hold_started = text_silent = false;
	if (texts && texts->sent) s3_lte_text_done(texts, false, text_later);	/* its report was this link's: once more on the next one */
	while (hold_back && hold_told && !hold_again && !hold_paged && !text_waits() && s3_softsim_hold_keep()) {
		hold_size = h->next_ul(h->arg, hold_ip, sizeof(hold_ip));
		hold_again = hold_new = hold_size != 0;
		if (hold_again) break;
		const unsigned id = (unsigned)(strtoull(loaded_profile.imsi, NULL, 10) % 1024U);
#if CONFIG_LTE_CELL_20MHZ
		hold_paged = ue20_rest(id, session()->bearer.tmsi);
#else
		hold_paged = phy10_rest(lte_ue_get(), id, session()->bearer.tmsi);
#endif
		if (hold_paged) lte_print(lte_ue_get(), "lte: the network calls");
		else sdr_sleep_ms(20);
	}
	return hold_back && s3_softsim_hold_keep();
}

int s3_softsim_hold_first(const uint8_t **pdu)
{
	struct s3_lte_srb1_session *s = session();
	struct s3_lte_up *up = &up_state;
	const struct lte_ue_hold *h = hold_hooks;
	if (!hold_started) {
		int rc = s3_lte_up_start(up, &s->bearer, &s->as);
		memset(&up_store, 0, sizeof(up_store));
		up->store = &up_store;
		up->tried = 1;
		if (rc < 0) return rc;
		hold_started = true;
		mac_at = sdr_cycles64();
		up->held = true;	/* hold mode: the DL watch past the first reply, the open-SDU NACK */
		if (!hold_told) h->up(h->arg, up->ue_ip, up->dns_ip);
		hold_told = true;
		return -EAGAIN;
	}
	const size_t n = hold_take(hold_slot[0]);
	if (!n) return -EAGAIN;
	*pdu = hold_slot[0];
	return s3_lte_up_ip_first(up, &s->as, hold_slot[0], sizeof(hold_slot[0]), hold_slot[0] + S3_LTE_PDCP_DRB_HEADER, n);
}

int s3_softsim_hold_next(unsigned k)
{
	uint8_t *slot = hold_slot[k & 1U];
	const struct s3_lte_srb1_tx *tx = &up_state.tx;
	if (tx->submitted < tx->length) return -EBUSY;	/* before taking a packet off the source */
	const size_t n = hold_take(slot);
	if (!n) return -EAGAIN;
	return s3_lte_up_ip_next(&up_state, &session()->as, slot, sizeof(hold_slot[0]),
				 slot + S3_LTE_PDCP_DRB_HEADER, n, k);
}

void s3_softsim_texts(bool (*in)(void *arg, const char *from, const char *text), void (*done)(void *arg, bool ok), void *arg)
{
	if (in && !texts) texts = calloc(1, sizeof(*texts));
	s3_lte_texts = in ? texts : NULL;
	if (!s3_lte_texts) return;
	texts->box.in = in;
	texts->done = done;
	texts->box.arg = arg;
}

int s3_softsim_text_put(const char *number, const char *text)
{
	if (!s3_lte_texts) return -ENOTSUP;
	if (texts->size[0]) return -EBUSY;
	const char *const center = loaded_profile.center[0] ? loaded_profile.center : "0";
	uint8_t n[NR_TEXT_PARTS];
	const uint8_t ref = texts->ref + 1U;
	if (nr_text_part(false, 0, ref, center, number, text, NR_TEXT_PARTS, texts->cp[0], sizeof(texts->cp[0]))) return -EINVAL;	/* a part too many */
	for (unsigned i = 0; i < NR_TEXT_PARTS; i++) n[i] = (uint8_t)nr_text_part(false, 0, (uint8_t)(ref + i), center, number, text, i, texts->cp[i], sizeof(texts->cp[i]));
	texts->ref += NR_TEXT_PARTS;
	for (unsigned i = NR_TEXT_PARTS; i-- > 1;) texts->size[i] = n[i];
	__atomic_store_n(&texts->size[0], n[0], __ATOMIC_RELEASE);	/* the last: from here on the radio task has it */
	return n[0] ? 0 : -EINVAL;
}

bool s3_softsim_texts_on(void)
{
	return s3_lte_texts && hold_started && (session()->bearer.flags & S3_LTE_BEARER_TEXTS);
}

/* One was refused for want of room: the network keeps it until it hears that there is some. */
static bool room_due(void)
{
	return texts->box.full && !texts->sent && (session()->bearer.flags & S3_LTE_BEARER_TEXTS) && seconds_since(text_at) >= text_room_s;
}

bool s3_softsim_text_due(void)
{
	if (!hold_started || !s3_lte_texts) return false;
	if (texts->size[0] && !texts->sent && !(session()->bearer.flags & S3_LTE_BEARER_TEXTS)) s3_lte_text_done(texts, false, 0);	/* the network has no texts for us */
	if (texts->sent && seconds_since(text_at) >= text_wait_s) s3_lte_text_done(texts, false, text_later), text_silent = true;
	return room_due() || (text_waits() && !texts->sent && (!texts->tries || seconds_since(text_at) >= text_again_s));
}

int s3_softsim_text(uint8_t *out, size_t capacity)
{
	if (!s3_softsim_text_due()) return 0;
	uint8_t srb, cp[5];	/* srb 1: session()'s srb2_tx */
	const bool room = room_due();
	text_at = sdr_cycles64();
	texts->sent = !room;
	if (room) return texts->box.full = false, s3_lte_srb1_text(session(), cp, nr_text_room(0, 0, cp), &srb, out, capacity);
	return s3_lte_srb1_text(session(), texts->cp[0], texts->size[0], &srb, out, capacity);
}

int s3_softsim_udp_rx_mac(const uint8_t *mac, size_t size, unsigned delta)
{
	const uint16_t was = up_state.rx.pdus;
	mac_at = sdr_cycles64();
	const int rc = s3_lte_up_rx_mac(&up_state, &session()->as, mac, size, delta);
	if (up_state.rx.pdus != was) hold_at = sdr_cycles64(), hold_asked = false;
	return rc;
}

struct s3_lte_up *s3_softsim_udp(void)
{
	return &up_state;
}

static unsigned udp_resend_loops(void)
{
	return S3_SOFTSIM_UDP_RESEND_LOOPS + (up_state.watch ? S3_LTE_UP_POLLS + 1U : 0U);
}

bool s3_softsim_udp_resend_due(void)
{
	const struct s3_lte_rlc_retx *r = &up_state.retx;
	return up_state.state != S3_LTE_UP_IDLE && r->enabled && r->queued && r->loops < udp_resend_loops();
}

void s3_softsim_udp_knocked(void)
{
	s3_lte_srb1_knocked(&up_state.tx);
	struct s3_lte_rlc_retx *r = &up_state.retx;
	r->loops = (uint8_t)MIN(r->loops, udp_resend_loops() - 2U);
}

int s3_softsim_set_serving_plmn(unsigned mcc, unsigned mnc, unsigned mnc_digits)
{
	uint8_t sn_id[3];
	int rc = s3_lte_serving_network(mcc, mnc, mnc_digits, sn_id);
	if (rc == 0) memcpy(nas_sec()->sn_id, sn_id, sizeof(sn_id));
	return rc;
}

static void sqn_load(void)
{
	if (sqn_state.magic != SQN_STATE_MAGIC || sqn_state.check != sqn_check()) sqn_reset();
}

int s3_softsim_answer_srb1(uint8_t *pdcp, size_t size, struct s3_lte_srb1_event *ev,
			   struct s3_lte_nas_dl *msg, uint8_t *auth, uint8_t *out,
			   size_t capacity)
{
	if (!loaded_profile.imsi[0]) return -ENODATA;
	sqn_load();
	int rc = s3_lte_srb1_answer(session(), &loaded_profile, &sqn_state.sequence, pdcp, size,
				    ev, msg, auth, out, capacity);
	sqn_state.check = sqn_check();
	if (msg->type == S3_LTE_EMM_SERVICE_REJECT) session()->bearer.flags = 0;	/* attach anew */
	if (*auth == S3_LTE_NAS_TEXT) hold_idle = 0;	/* a link in use, as with a packet */
	return rc;
}

int s3_softsim_srb1_followup(struct s3_lte_srb1_event *ev, uint8_t *out, size_t capacity)
{
	return s3_lte_srb1_followup(session(), ev, out, capacity);
}

const struct s3_lte_bearer *s3_softsim_bearer(void)
{
	const struct s3_lte_srb1_session *s = session();
	return (s->bearer.flags & S3_LTE_BEARER_ACCEPTED) ? &s->bearer : NULL;
}

const struct s3_lte_ded *s3_softsim_ded(void)
{
	const struct s3_lte_srb1_session *s = session();
	return s->ded.n ? &s->ded : NULL;
}

void s3_softsim_msg3(uint8_t ccch[ESP_SDR_MSG3_CCCH_BYTES])
{
	uint8_t id[5];
	sdr_random_fill(id, sizeof(id));
	esp_sdr_msg3_request(ccch, hold_back ? session()->bearer.tmsi : id);
	if (!hold_back) return;
	ccch[0] &= (uint8_t)~0x10U;	/* ue-Identity: s-TMSI, as long as the random value */
	ccch[5] = (ccch[5] & 0xf0U) | (hold_paged ? 2U : 4U) << 1;	/* establishmentCause: mt-Access, mo-Data */
}

bool s3_softsim_back(void) { return hold_back; }

int s3_softsim_prepare_attach(uint8_t transaction, uint8_t *out, size_t capacity)
{
	if (!loaded_profile.imsi[0]) return -ENODATA;
	if (hold_back) {
		s3_lte_srb1_session_back(session());
		return s3_lte_service_srb1(nas_sec(), transaction, out, capacity);
	}
	/* A new attach: no security context, PDCP COUNTs from the start. */
	s3_lte_srb1_session_start(session());
	ss_memzero(&up_state, sizeof(up_state));
	hold_started = hold_told = hold_again = false;	/* hold mode: this try's bearer tells the link up again */
	const struct s3_lte_attach_request request = {
		.imsi = loaded_profile.imsi, .transaction = transaction, .plmn_index = 1,
		.eea_algorithms = S3_LTE_NAS_UE_EEA, .eia_algorithms = S3_LTE_NAS_UE_EIA,
		.pdn_pco = sizeof(S3_LTE_NAS_APN) <= 1, .texts = s3_lte_texts != NULL,
	};
	return s3_lte_attach_srb1(&request, out, capacity);
}

void s3_softsim_set(const struct s3_softsim_profile *profile)
{
	loaded_profile = *profile;
	sqn_reset();
	s3_lte_srb1_session_start(session());
	ss_memzero(&up_state, sizeof(up_state));
}

bool s3_softsim_loaded(void)
{
	return loaded_profile.imsi[0] != '\0';
}

void s3_softsim_clear(void)
{
	s3_softsim_profile_clear(&loaded_profile);
	sqn_reset();
	s3_lte_srb1_session_start(session());
	ss_memzero(&up_state, sizeof(up_state));
}
