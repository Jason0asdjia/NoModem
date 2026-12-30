/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_phone.h. One radio, so the phone hears or sends: a receive stream from each burst to the next.
 * Core 1 (the caller of lte_ue_hold()): the stream with this core's interrupts off, and the bursts. Core 0: task "slot" does every slot's rest and says
 * when to send; task "layers" decodes the blocks, reads the system information and is the one task of the layers above (umts_ue.h) and of the hold's hooks. */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>
#include <esp_sdr/esp_sdr_rx.h>

#include "lte_ue_priv.h"
#include "sdr_os.h"
#include "umts_fach.h"
#include "umts_phone.h"
#include "umts_sec.h"
#include "umts_tx.h"
#include "umts_ue.h"
#include "wcdma_rx.h"

#define P sdr_console_printf
enum {
	SPAN = 46080, GAIN = 70, LPF = 63 /* +-6.5 MHz: 6 dB less noise than without */, SLEEP_US = 48 /* core 1 halts until so long before the stream's next run */, POOL = 10, EARLY = 94 /* cycles, 1.5 chips: the knock so much earlier, to lie on a shop phone's chip at the cell's ear */,
	HEARD = 1 /* whole frames listened to between two bursts */, KNOCKS = 12 /* in a row at most, 16 ms apart in our cell: longer the phone does not hear its cell */,
	WAKE = 3, PAGES = 12 /* frames: at rest it listens from so many before its paging occasion to so many after: a master block is among them, and our cell calls up to 8 late */,
	AHEAD = 8 /* slots from the word to end the stream to the knock */,
	FIND_MS = 20000, SIGN_IN_MS = 60000, AWAY_MS = 20000 /* the cell is out of reach: the link is over */, GONE_MS = 1500 /* ... and the cell is told of it afterwards */,
	AGAIN_MS = 1000, TEXT_MS = 60000, ROOM_MS = 10000, TRY_MS = 3000,
};
enum { BCH_EVEN, BCH_ODD, COMMON, TICK /* a block is chosen now */ };
struct job { int8_t soft[WCDMA_S_BITS]; int kind, frame; };      /* two frames of the P-CCPCH, one of the S-CCPCH; frame: its number */

static struct lte_ue me;                /* only its state, settings and status */
static struct s3_softsim_profile card;  /* never printed */
static struct s3_softsim_sequence sequence;
static const struct lte_ue_hold *hooks; /* NULL: it only listens */
static struct wcdma_rx rx;
static struct wcdma_lean lean;
static struct wcdma_lean_slot *pool;    /* POOL slots on their way from the sample side to the slot side: in the driver's third bank, which a receive stream leaves alone */
static QueueHandle_t jobs;
static TaskHandle_t slots, layers;
static volatile uint32_t put, got, stop;        /* stop: 1 the stream ends, 2 it ends for a burst */
static volatile bool on, busy, known;   /* on: the layers work; busy: they are at it; known: the frame count, two blocks have said the same */
static volatile int over;               /* 1 + the hold's result */
static uint64_t stream_t0, origin;      /* cycle counts: the stream's start, and the stored capture's */
static struct umts_si si;
static struct umts_fach fach;
static struct umts_ue ue;
static volatile bool ready;             /* the cell is read, and we may use it */
static uint32_t since;                  /* when the hold began */
static struct { volatile uint32_t until; uint32_t blocks, naps; } rest;     /* ms: when it ends; the BCH blocks read before it */
static struct { uint32_t dropped, blocks, common, lost; int sfn0, frame, code; } st;    /* dropped: slots, for want of time */
static struct job out;                  /* the slot side's */
static struct {
	volatile bool armed, asked;     /* a burst is made; a block is asked for */
	double at;                      /* the knock's first chip, in units of the receiver's count */
	unsigned slot;                  /* the access slot of 60 whose answer it has (25.214 6.1.1) */
	int heard;                      /* whole frames since the last burst */
	unsigned signature;
	uint32_t sent, knocks, late;
	struct wcdma_ai ai;
} tx;
static struct umts_burst burst;
static struct wcdma_prach *code;        /* 10.6 KB */
static struct { bool told; uint8_t failures, alone; volatile uint32_t seen; uint32_t alone_at, asked, told_at; size_t size; uint8_t packet[LTE_UE_HOLD_MTU]; } up;
static struct { enum { TEXT_NONE, TEXT_WAITS, TEXT_SENT } state; unsigned part, tries; uint32_t at; char number[24], text[2 * 459 + 1]; struct nr_inbox box; } text;   /* filled by its writer while state is TEXT_NONE */

static uint32_t ms(void) { return (uint32_t)sdr_uptime_ms(); }
static uint32_t unheard(void) { const uint32_t seen = up.seen; return ms() - seen; }     /* `seen` first: the slot's task goes on writing it */
static unsigned long so_far(void) { return (unsigned long)(ms() - since); }

/* ---- core 1's side of the stream ------------------------------------------------------------------------------------------- */

static IRAM_ATTR struct wcdma_lean_slot *next_slot(struct wcdma_lean *l, struct wcdma_lean_slot *done)
{
	(void)l;
	if (done) put = put + 1;
	if (put - got < POOL) return &pool[put % POOL];
	st.dropped++;
	return NULL;
}

static IRAM_ATTR bool on_run(void *user, const uint32_t *words, uint32_t count, const uint32_t *more, uint32_t more_count, uint32_t until)
{
	(void)user, (void)until;
	if (!lean.rx) wcdma_lean_start(&lean, &rx, (int64_t)((stream_t0 - origin) / 15U));     /* the stream's first sample in the capture's count: a sample is 15 cycles */
	wcdma_lean_feed(&lean, words, (int)count);
	if (more_count) wcdma_lean_feed(&lean, more, (int)more_count);
	return stop || over || rest.until;
}

/* ---- the slot side --------------------------------------------------------------------------------------------------------- */

static void later(struct wcdma_rx *r, const int8_t *f0, const int8_t *f1, int odd)
{
	out.kind = odd ? BCH_ODD : BCH_EVEN, out.frame = r->frame;
	memcpy(out.soft, f0, WCDMA_FRAME_BITS), memcpy(out.soft + WCDMA_FRAME_BITS, f1, WCDMA_FRAME_BITS);
	if (uxQueueSpacesAvailable(jobs) >= 2) (void)xQueueSend(jobs, &out, 0);
}

static void sccpch(struct wcdma_rx *r, const int8_t *bits, int frame)
{
	if (!known || !ready) return;
	out.kind = COMMON, out.frame = (frame + r->sfn0) & 4095;
	memcpy(out.soft, bits, sizeof(out.soft));
	(void)xQueueSend(jobs, &out, 0);
}

/* Once a slot: is it time to ask the layers for a block, or to end the stream for a burst? */
static void when(void)
{
	const double slot = (double)WCDMA_SLOT_UNITS + (double)rx.rate;

	if (rx.slot == 0) tx.heard++;
	if (rx.slot == 5 && !tx.armed && !tx.asked && tx.heard > HEARD) {
		tx.asked = true, out.kind = TICK;
		if (xQueueSend(jobs, &out, 0) != pdTRUE) tx.asked = false;
	}
	if (!tx.armed || stop) return;
	/* 25.331 8.5.12, 25.321 11.2.2: each frame a new chance */
	static unsigned lucky;
	if (rx.slot == 0) { uint32_t r; sdr_random_fill(&r, sizeof(r)); lucky = r >> 16 < 65536U >> (si.persistence - 1U); }
	const unsigned first = ((unsigned)(rx.frame + rx.sfn0) & 7U) * 15U + (unsigned)rx.slot, lead = si.rach.late ? 5 : 3;    /* slots from the knock to its answer */
	for (unsigned d = put - got + AHEAD, end = d + 4; lucky && d < end; d++) {
		const unsigned g = (first + d + lead) / 2U;

		if ((first + d + lead) % 2U || !(si.rach.places >> g % 12U & 1U)) continue;
		tx.at = (double)rx.t_slot + (double)rx.frac + d * slot, tx.slot = g % 60U;
		stop = 2;
		return;
	}
}

static void slot_task(void *arg)
{
	(void)arg;
	for (;;) {
		if (got == put) {
			vTaskDelay(1);
			continue;
		}
		const enum wcdma_stage was = rx.stage;

		wcdma_rx_slot(&rx, &lean, &pool[got % POOL]);
		got = got + 1;
		if (known && rx.stage == WCDMA_TRACK && !rx.reacq && !rx.faint) up.seen = ms();
		if (hooks && known && ready && rx.stage == WCDMA_TRACK && !rx.reacq) when();
		if (rx.stage == was) continue;
		if (rx.stage == WCDMA_TRACK) P("3g: %lu ms: code %d, %.1f times the second, offset %+.0f Hz\n", so_far(), rx.code, (double)rx.code_ratio, (double)rx.freq_hz);
		if (rx.stage == WCDMA_SEARCH) P("3g: %lu ms: cell lost (over the rest: %.1f, %.1f, %.1f times)\n", so_far(), (double)rx.search_ratio, (double)rx.group_ratio, (double)rx.code_ratio), st.lost++, stop = 1;
	}
}

/* ---- the layers ------------------------------------------------------------------------------------------------------------- */

/* The S-CCPCH that this state of the phone wants: idle the paging channel's, else a FACH's (25.304 8.1, 8.2). */
static uint8_t heeds;                    /* for this state it was chosen: 1 idle, 2 asking, 3 connected; 0: not yet */
static int listen_to(void)
{
	static struct umts_sccpch c;
	const uint8_t is = ue.state == UMTS_UE_IDLE ? 1 : ue.state >= UMTS_UE_CONNECTED ? 3 : 2;
	const bool pch = is == 1;

	if (is == heeds) return 0;
	const int rc = umts_si_sccpch(&si, pch, is == 3 ? ue.link.urnti : strtoull(card.imsi, NULL, 10), &c);

	heeds = is;
	if (rc || !memcmp(&c, &fach.c, sizeof(c))) return rc;
	umts_fach_plan(&fach, &c);
	wcdma_rx_sccpch(&rx, c.log2sf, c.code, c.offset);
	P("3g: %lu ms: %s: code %u of %u, %u x 256 chips later, %u channels, %u combinations\n", so_far(), pch ? "paging" : "answers", c.code, 1U << c.log2sf, c.offset, c.trchs, c.tfcs);
	return 0;
}

/* All of the system information is there: may we come? */
static void cell_read(void)
{
	const struct umts_rach *const r = &si.rach;
	const unsigned home = (card.imsi[0] & 15U) * 100U + (card.imsi[1] & 15U) * 10U + (card.imsi[2] & 15U);
	const struct dch_trch *const t = &r->c.t[0];

	P("3g: %lu ms: cell read: network %u-%0*u, area %u, %s; access: signatures %04x, places %03x, factor %u, %u ms, blocks of %d and %d bits, answer on code %u, %u chips after; try with 1 in %u\n", so_far(),
	  si.mcc, si.mnc_digits, si.mnc, si.area[0] << 8 | si.area[1], si.barred ? "BARRED" : "open", r->signatures, r->places, r->c.sf, 10U * t->frames, t->bits[r->c.tfc[0][0]],
	  t->bits[r->c.tfc[r->c.tfcs > 1][0]], r->aich, 7680U + 5120U * r->late, 1U << (si.persistence - 1U));
	umts_ue_cell(&ue, si.mcc, si.mnc, si.mnc_digits, (unsigned)si.area[0] << 8 | si.area[1]);
	heeds = 0;
	if (listen_to()) {
		P("3g: this cell's common channel is one that this phone cannot read\n");
		if (hooks) over = 1 + LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	} else if (hooks && ((home != 1 && home != 999) || home != si.mcc)) {
		/* Test cards on test networks only: the number goes out unprotected, and theirs is nobody's. */
		P("3g: this card does not go to this network, nothing is sent\n");
		over = 1 + LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	} else if (hooks && (si.barred || si.closed >> (card.imsi[strlen(card.imsi) - 1] & 15) & 1U)) {
		P("3g: the cell is barred for us, nothing is sent\n");
		over = 1 + LTE_UE_ERR_NO_TOWER;
	} else {
		wcdma_prach_code(code, 16U * (unsigned)rx.code + r->word);
		ready = true;
	}
}

/* A BCH block with a good CRC (one in 65,536 wrong ones has that too: two must agree on the frame count). */
static void block(struct wcdma_rx *r, const uint8_t bits[WCDMA_BCH_BITS])
{
	int prime = 0;

	for (int i = 0; i < 11; i++) prime = prime << 1 | bits[i];
	const int sfn0 = (2 * prime + 1 - st.frame) & 4095;

	const bool sure = sfn0 == st.sfn0;
	const uint32_t away = unheard();

	st.blocks++, st.sfn0 = sfn0;
	if (r->code != st.code) st.code = r->code, memset(&si, 0, sizeof(si)), ready = false;	/* another cell */
	if (!sure) { known = false; return; }
	r->sfn0 = sfn0, known = true;
	if (away > GONE_MS && ue.state == UMTS_UE_CONNECTED) P("3g: %lu ms: the cell is back after %lu ms\n", so_far(), (unsigned long)away), umts_ue_lost(&ue, ms());
	if (!umts_si_block(&si, bits)) return;
	if (!umts_si_ready(&si)) ready = false;
	else cell_read();
	if (si.strange && hooks) P("3g: this cell's access channel is one that this phone cannot use\n"), over = 1 + LTE_UE_ERR_TOWER_NOT_SUPPORTED;
}

static void common_in(void *context, unsigned channel, const uint8_t *b, unsigned bits, bool good)
{
	uint8_t d[UMTS_BLOCK] = {0};

	(void)context;
	if (!good) return;
	if (fach.c.pch && channel == 0) {
		if (bits == 240 && umts_ue_paged(&ue, b, ms())) P("3g: %lu ms: called\n", so_far());
		return;
	}
	st.common++;
	if (bits != 8 * UMTS_SMALL && bits != 8 * UMTS_BIG) return;
	memcpy(d, b, bits / 8), d[UMTS_BIG] = (uint8_t)(bits / 8);
	umts_ue_rx(&ue, d, ms());
}

/* The next block, if there is one, is made into a burst. */
static void choose(void)
{
	uint8_t b[UMTS_BLOCK] = {0};
	const struct umts_rach *const r = &si.rach;
	unsigned j = 0, n = 0, pick;

	if (tx.armed || !ready || !umts_ue_tx(&ue, ms(), b)) return;
	while (j < r->c.tfcs && r->c.t[0].bits[r->c.tfc[j][0]] != (int)(8 * umts_block_size(b))) j++;
	if (j == r->c.tfcs) { ue.link.big = false; return; }            /* no such size here: the small ones (it is asked for again) */
	for (unsigned s = 0; s < 16; s++) n += r->signatures >> s & 1U;
	sdr_random_fill(&pick, sizeof(pick)), pick %= n;
	for (tx.signature = 0; !(r->signatures >> tx.signature & 1U) || pick--; tx.signature++) { }
	/* the uplink 190 MHz under what is tracked of the cell: the carrier's offset here is the radio's there too, 1950 / 2140 of it */
	umts_burst_init(&burst, code, r, tx.signature, j, b, (int)(1e9f * rx.rate / (float)WCDMA_SLOT_UNITS), (int)lroundf(rx.freq_hz * ((float)WCDMA_UL_MHZ / WCDMA_DL_MHZ)));
	tx.armed = true;
}

static void ip_in(void *context, const uint8_t *ip, size_t size) { (void)context, up.alone = 0, hooks->dl(hooks->arg, ip, size); }

static void text_over(bool good)
{
	__atomic_store_n(&text.state, TEXT_NONE, __ATOMIC_RELEASE);
	if (hooks->text_done) hooks->text_done(hooks->arg, good);
}

/* What the owner wants of the layers, some fifty times a second. */
static void serve(void)
{
	const uint32_t now = ms();
	const bool texts = hooks->text_in, idle = ue.state == UMTS_UE_IDLE;
	const uint8_t cause = ue.side[UMTS_PS].cause && !ue.side[UMTS_PS].registered ? ue.side[UMTS_PS].cause : texts ? ue.side[UMTS_CS].cause : 0;
	const bool doubt = cause == UMTS_CAUSE_MAC || cause == UMTS_CAUSE_SYNCH;	/* ours: the network may still prove itself */

	if (over) return;
	me.status.silent_s = up.alone < 3 ? 0 : (uint16_t)((now - up.alone_at) / 1000);
	if (hooks->keep && !hooks->keep(hooks->arg)) { over = 1 + LTE_UE_OK; return; }
	if (now - up.told_at > 30000) up.told_at = now, P("3g: %lu s, offset %+.0f Hz: %s; %lu bursts, %lu blocks, %lu rests; cell lost %lu\n", so_far() / 1000, (double)rx.freq_hz, ue.online ? "online" : idle ? "idle" : "connected", (unsigned long)tx.sent, (unsigned long)st.common, (unsigned long)rest.naps, (unsigned long)st.lost);
	if (unheard() > (up.told ? AWAY_MS : FIND_MS)) over = 1 + (up.told ? LTE_UE_OK : si.have ? LTE_UE_ERR_NO_SYSTEM_INFO : LTE_UE_ERR_NO_TOWER);
	if ((cause && !doubt) || ue.refusals > 3) {
		P("3g: refused: circuits %u, packets %u (20, 21: the network did not prove itself)\n", ue.side[UMTS_CS].cause, ue.side[UMTS_PS].cause);
		over = 1 + (up.told ? LTE_UE_OK : cause == UMTS_CAUSE_ILLEGAL || doubt || !cause ? LTE_UE_ERR_SIM_AUTH_FAILED : LTE_UE_ERR_NETWORK_REJECTED);
	}
	if (ue.dedicated) P("3g: this cell wants its phones on a dedicated channel: not possible with one radio, which cannot send and hear at once\n"), over = 1 + LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	if (!up.told && now - since > SIGN_IN_MS) over = 1 + (tx.sent ? LTE_UE_ERR_NO_ANSWER : LTE_UE_ERR_NO_ACCESS_RESPONSE);
	if (ue.online) up.failures = ue.failures;
	if (up.told && (uint8_t)(ue.failures - up.failures) > 3) over = 1 + LTE_UE_OK;	/* it is heard, but does not hear us any more */
	if (!ready || over) return;
	if (listen_to()) over = 1 + LTE_UE_ERR_TOWER_NOT_SUPPORTED;
	me.status.stage = !tx.sent ? LTE_UE_STAGE_ACCESS : idle || ue.state == UMTS_UE_ASKING ? LTE_UE_STAGE_SETUP : ue.online ? LTE_UE_STAGE_BEARER : ue.side[UMTS_PS].registered ? LTE_UE_STAGE_ATTACH : LTE_UE_STAGE_AUTH;

	const unsigned want = (ue.side[UMTS_PS].registered ? 0 : UMTS_WANT_PS) | (ue.side[UMTS_CS].registered || !texts ? 0 : UMTS_WANT_CS);

	if (!up.size && up.told && (up.size = hooks->next_ul(hooks->arg, up.packet, sizeof(up.packet))) != 0) {
		if (!up.alone) up.alone_at = now;
		up.alone += up.alone < 3;
	}
	if ((want || !up.told || (up.size && !ue.online)) && (!up.asked || now - up.asked > AGAIN_MS) && (idle || (!want && !ue.online))) {
		up.asked = now | 1U;
		(void)umts_ue_start(&ue, want ? want : UMTS_WANT_DATA, now);
	}
	if (ue.online && !up.told) {
		up.told = true;
		P("3g: %lu ms: online after %lu bursts; %s\n", so_far(), (unsigned long)tx.sent, ue.link.cipher.key[UMTS_PS] ? "ciphered (UEA1), checked (UIA1)" : "NOT ciphered, checked (UIA1)");
		hooks->up(hooks->arg, ue.ip, ue.dns);
	}
	if (up.size && umts_link_room(&ue.link, up.size) && umts_ue_send_ip(&ue, up.packet, up.size) == 0) up.size = 0;

	const int waits = __atomic_load_n(&text.state, __ATOMIC_ACQUIRE);

	if (waits == TEXT_SENT) {
		if (ue.text_state == NR_TEXT_REPORT) text.part++, text.tries = 0, text.state = TEXT_WAITS;
		else if (ue.text_state == NR_TEXT_FAILED && ue.passing && ++text.tries < 8) text.at = now, text.state = TEXT_WAITS;	/* as 4G: once more a little later */
		else if (ue.text_state != NR_TEXT_MESSAGE || now - text.at > TEXT_MS) ue.passing = false, text_over(false);
	} else if (texts && ue.side[UMTS_CS].registered && (waits == TEXT_WAITS ? !text.tries || now - text.at > TRY_MS : text.box.full && now - text.at > ROOM_MS)) {	/* a part of ours; or: there may be room again */
		const int rc = umts_ue_send_text(&ue, waits == TEXT_WAITS ? text.number : NULL, text.text, text.part, now);

		if (rc == 0) text.at = now;
		if (waits == TEXT_NONE) text.box.full &= rc != 0;
		else if (rc == 0) text.state = TEXT_SENT;
		else if (rc != -EBUSY) text_over(rc == -ENOENT);	/* the last part has gone */
	}

	/* Nothing to do: it hears its paging occasions alone (25.304 8.3), and has read a block of this cell each time. */
	if (!up.told || ue.state != UMTS_UE_IDLE || up.size || (waits != TEXT_NONE && texts)) rest.until = 0;
	else if (known && !rest.until && st.blocks != rest.blocks) {
		const unsigned cycle = 1U << si.cycle, past = ((unsigned)(rx.frame + rx.sfn0) - (unsigned)(strtoull(card.imsi, NULL, 10) / (fach.c.of ? fach.c.of : 1))) % cycle;

		if (past > PAGES && past + WAKE + 5 < cycle) rest.blocks = st.blocks, rest.naps++, rest.until = now + 10 * (cycle - WAKE - past);
	}
}

static void layers_task(void *arg)
{
	static struct job j;

	(void)arg;
	for (uint32_t served = 0;;) {
		const bool work = xQueueReceive(jobs, &j, pdMS_TO_TICKS(20)) == pdTRUE;

		busy = true;
		if (work && on) {
			if (j.kind == TICK) choose(), tx.asked = false;
			else if (j.kind == COMMON) umts_fach_frame(&fach, j.soft, (uint32_t)j.frame, rx.work, common_in, NULL);
			else st.frame = j.frame, wcdma_rx_bch(&rx, j.soft, j.soft + WCDMA_FRAME_BITS, j.kind == BCH_ODD);
		}
		if (on && hooks && ms() - served >= 20) served = ms(), serve();
		busy = false;
	}
}

/* ---- sending ----------------------------------------------------------------------------------------------------------------- */

#if CONFIG_LTE_NETIF_ALLOW_TX
static uint64_t cycle(double units) { return origin + (uint64_t)llround(units * 1.25); }      /* 12 units a sample of 15 cycles */

/* The burst (its part from .. to), its first chip at that time of the receiver's count. */
static int fire(double units)
{
	int rc = umts_fire_open(me.config.tx_gain, &burst);
	const uint32_t at = (uint32_t)cycle(units) - EARLY;
	const int32_t lead = (int32_t)(at - sdr_cycles32()) / 240;

	if (rc == 0 && lead < 40) rc = -ETIME;
	if (rc == 0) rc = umts_fire(at);
	umts_fire_close();
	tx.late += rc == -ETIME;
	return rc;
}

enum { AI_BEFORE = 2240 /* samples before the answer's slot */, AI_TURN = AI_BEFORE + 128 };
static uint64_t begin_at;               /* when the capture of the answer is to begin */
static IRAM_ATTR bool answer(void *user, unsigned k, uint32_t until)
{
	const struct esp_sdr_rx_ring *const ring = user;

	(void)until;
	if (k == 0 && ring->t0 < begin_at + 1500U) {            /* (else the turn took too long) */
		tx.ai.at -= 0.8 * (double)(int64_t)(ring->t0 - begin_at);        /* its first sample is that much later: cycles, 15 for 12 units */
		wcdma_ai_time(&tx.ai, ring->bank[0] + ring->first);
	}
	return false;
}

enum { AI_ALL = AI_BEFORE + (WCDMA_AI_SYMBOLS * 3200 + 2) / 3 + 32 /* 256 chips: 1066.7 samples */ };
/* What the cell says to the knock just sent: 1: go on, 0: nothing, -1: no. chip: units a chip. */
static int answered(double chip)
{
	const uint32_t turns[2] = {AI_TURN, AI_ALL};
	const struct umts_rach *const r = &si.rach;
	struct esp_sdr_rx_ring ring;

	begin_at = cycle(tx.at + (7680.0 + 5120.0 * r->late) * chip) - 15U * AI_BEFORE;
	wcdma_ai_start(&tx.ai, &rx, 12.0 * AI_BEFORE, tx.slot * 5120U % WCDMA_FRAME, r->aich, tx.signature);
	if (esp_sdr_rx_capture_ring_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RATE_16MSPS, turns, 2, 400, begin_at, 5000, answer, &ring, &ring) || ring.t0 >= begin_at + 1500U) return 0;
	return wcdma_ai_read(&tx.ai, ring.bank[1] + ring.first, powf(10, r->aich_db / 20.0f));
}

/* Knocks until the cell answers, then the message (25.214 6.1): the radio turns twice for each knock. 1: sent; 0: not answered; -1: the cell says no; other: the driver's error. */
static int knock(void)
{
	const double chip = 50.0 + (double)rx.rate / WCDMA_SLOT;
	const uint32_t to = burst.to;

	for (unsigned n = si.rach.tries < KNOCKS ? si.rach.tries : KNOCKS; n; n--) {
		burst.from = 0, burst.to = WCDMA_PRE;
		int rc = fire(tx.at);

		if (rc && rc != -ETIME) return rc;                      /* (-ETIME: the stream ended too late for this place) */
		tx.knocks += rc == 0;
		const int said = rc ? 0 : answered(chip);

		if (said > 0) {
			burst.from = burst.msg, burst.to = to;
			return (rc = fire(tx.at + burst.msg * chip)) ? rc : 1;
		}
		if (said < 0) return -1;
		unsigned g = tx.slot + (si.rach.late ? 4 : 3);
		while (!(si.rach.places >> g % 12U & 1U)) g++;
		tx.at += (g - tx.slot) * 5120.0 * chip, tx.slot = g % 60U;
	}
	return 0;
}

/* The receive stream has ended. A burst that did not go stays armed for the next place. */
static int send(void)
{
	const uint32_t to = burst.to;
	const int rc = knock();

	burst.from = 0, burst.to = to, tx.heard = 0;
	if (rc == 1) tx.sent++, tx.armed = false;
	return rc == -EINVAL || rc == -EFAULT || rc == -EAGAIN ? rc : 0;
}
#else
static int send(void) { return tx.armed = false, 0; }
#endif

/* ---- one hold ------------------------------------------------------------------------------------------------------------------ */

static int run(void)
{
	static struct esp_sdr_rx_span span;
	const int fast = esp_sdr_fastlock_is_on();
	int rc = 0;

	memset(&rest, 0, sizeof(rest)), memset(&st, 0, sizeof(st)), memset(&tx, 0, sizeof(tx)), memset(&si, 0, sizeof(si)), memset(&up, 0, sizeof(up)), memset(&fach, 0, sizeof(fach));
	st.code = -1;
	since = up.seen = up.told_at = ms(), over = heeds = 0, ready = false;
	ue.uia = umts_f9, ue.uea = umts_f8, ue.ip_in = ip_in, ue.inbox = hooks && hooks->text_in ? &text.box : NULL;
	if (ue.inbox) text.box.in = hooks->text_in, text.box.arg = hooks->arg, text.part = 0;
	umts_ue_init(&ue, &card, &sequence);
	rx.carrier_hz = 1e6f * WCDMA_DL_MHZ, rx.block = block, rx.later = later, rx.sccpch = sccpch;
	rx.rate0 = WCDMA_SLOT_UNITS * (1e-9f * (float)esp_sdr_get_freq_corr_ppb() - (float)esp_sdr_get_lo_residual_hz() / rx.carrier_hz);
	pool = (struct wcdma_lean_slot *)esp_sdr_rx_ring_bank(2);
	_Static_assert(POOL * sizeof(*pool) <= 4U * ESP_SDR_RX_RING, "the third bank");
	esp_sdr_fastlock_enable(1);
	rc = esp_sdr_rx_stream_sleep(SLEEP_US);
	on = true;
	while (rc == 0 && !over) {
		known = tx.armed = false, st.sfn0 = -1;         /* (a burst has the frequency of its time) */
		if ((rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, SPAN, 0, 0, NULL, NULL, &span)) != 0) break;
		wcdma_rx_reset(&rx);
		for (unsigned s = 0; s < span.segs; s++) wcdma_rx_feed(&rx, span.seg[s].words, (int)span.seg[s].count);
		if (rx.stage == WCDMA_SEARCH) { vTaskDelay(20); continue; }
		wcdma_rx_sccpch(&rx, fach.c.log2sf, fach.c.code, fach.c.offset);
		put = got = 0, origin = span.t0, lean.next = next_slot;
		do {                                /* a stream from each burst to the next */
			lean.rx = NULL, stop = 0;
			rc = esp_sdr_rx_stream(ESP_SDR_RATE_16MSPS, &stream_t0, on_run, NULL);
			while (got != put) vTaskDelay(1);       /* the slot side is done with the last stream's slots: the third bank is the sender's */
			if (rc || stop == 1 || over) break;
			if (stop == 2) {
				rc = send();
				continue;
			}
			while (!over && (int32_t)(rest.until - ms()) > 0) vTaskDelay(10);
			rest.until = 0, up.seen = ms();
		} while (rc == 0);
		while (uxQueueMessagesWaiting(jobs) || busy) vTaskDelay(1);
	}
	on = false;
	while (busy) vTaskDelay(1);
	esp_sdr_fastlock_enable(fast);
	P("3g: over after %lu ms (%d): code %d, offset %+.0f Hz; bursts %lu, too late %lu, knocks %lu; BCH blocks %lu, %lu bad; cell lost %lu, slots %lu; heap at least %u\n", so_far(), rc, rx.code, (double)rx.freq_hz, (unsigned long)tx.sent,
	  (unsigned long)tx.late, (unsigned long)tx.knocks, (unsigned long)st.blocks, (unsigned long)rx.blocks_bad, (unsigned long)st.lost, (unsigned long)st.dropped, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
	return rc;
}

/* ---- lte_ue.h ------------------------------------------------------------------------------------------------------------------- */

struct lte_ue *lte_ue_get(void) { return &me; }

static int begin(void)
{
	code = heap_caps_malloc(sizeof(*code), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);            /* DMA: not the 8 KB of RTC RAM, which are 1.7 times slower */
	jobs = xQueueCreate(4, sizeof(struct job));
	if (!code || !jobs || xTaskCreatePinnedToCore(slot_task, "slot", 7168, NULL, 19 /* over lwIP's: a slot is 0.67 ms */, &slots, 0) != pdPASS || xTaskCreatePinnedToCore(layers_task, "layers", 8192, NULL, 4, &layers, 0) != pdPASS) return -ENOMEM;
	int rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(LPF);
	if (rc == 0) rc = esp_sdr_rx_set_gain(GAIN);
	return rc;
}

lte_ue_err_t lte_ue_start(const struct lte_ue_config *config, lte_ue_t **handle)
{
	if (!config || !handle || config->tx_gain < 0 || config->tx_gain > TX_STEP_MAX) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (me.busy) return LTE_UE_ERR_RADIO_BUSY;
	me.config = *config, *handle = &me;
	int rc = me.state != LTE_UE_STATE_OFF ? 0 : begin();
	if (rc == 0) rc = esp_sdr_set_freq_corr_ppb(config->xtal_ppb);
	if (rc == 0) rc = esp_sdr_set_freq(WCDMA_DL_MHZ);
	if (rc) return P("3g: radio start failed (%d)\n", rc), LTE_UE_ERR_RADIO_FAILED;
	me.state = LTE_UE_STATE_IDLE;
	return LTE_UE_OK;
}

void s3_softsim_set(const struct s3_softsim_profile *p) { card = *p, memset(&sequence, 0, sizeof(sequence)); }
void s3_softsim_clear(void) { s3_softsim_set(&(struct s3_softsim_profile){0}); }
bool s3_softsim_loaded(void) { return card.imsi[0]; }
void s3_softsim_keep(bool on_) { (void)on_; }	/* after a crash the card is gone, as after any reset (LTE_NETIF_BACK_AFTER_CRASH) */
bool s3_softsim_recall(bool crashed) { (void)crashed; return false; }

lte_ue_err_t lte_ue_disconnect(lte_ue_t *handle) { return handle && !handle->busy ? LTE_UE_OK : LTE_UE_ERR_RADIO_BUSY; }	/* the sender is on for its bursts only */

void lte_ue_status(const lte_ue_t *handle, struct lte_ue_status *out) { *out = handle->status, out->state = handle->state; }

lte_ue_err_t lte_ue_hold(lte_ue_t *handle, const struct lte_ue_tower *tower, const struct lte_ue_hold *h)
{
	if (!handle || !tower || !h || !h->next_ul || !h->dl || !h->up || (h->text_in && !h->text_done) || me.state == LTE_UE_STATE_OFF || !me.config.allow_tx) return LTE_UE_ERR_INVALID_ARGUMENT;
	if (!s3_softsim_loaded()) return LTE_UE_ERR_NO_SIM;
	if (me.busy) return LTE_UE_ERR_RADIO_BUSY;
	me.busy = true, me.state = LTE_UE_STATE_CONNECTING, me.status.stage = LTE_UE_STAGE_SYNC, hooks = h;
	const int rc = run();
	if (text.state == TEXT_SENT) text_over(false);		/* its report was this link's */
	me.status.last_error = rc && !over ? LTE_UE_ERR_RADIO_FAILED : (lte_ue_err_t)(over - 1);
	me.busy = false, me.state = LTE_UE_STATE_IDLE;
	return me.status.last_error;
}

lte_ue_err_t lte_ue_send_text(const char *number, const char *what)
{
	uint8_t cp[190];

	if (!number || !what || !hooks || !hooks->text_in || strlen(number) >= sizeof(text.number) || strlen(what) >= sizeof(text.text) || nr_text_part(false, 0, 0, "0", number, what, NR_TEXT_PARTS, cp, sizeof(cp))) return LTE_UE_ERR_INVALID_ARGUMENT;	/* a part too many */
	if (__atomic_load_n(&text.state, __ATOMIC_ACQUIRE) != TEXT_NONE) return LTE_UE_ERR_RADIO_BUSY;
	strcpy(text.number, number), strcpy(text.text, what), text.part = text.tries = 0;
	__atomic_store_n(&text.state, TEXT_WAITS, __ATOMIC_RELEASE);
	return LTE_UE_OK;
}

static void enough(void *arg)
{
	vTaskDelay(pdMS_TO_TICKS(1000U * (unsigned)(uintptr_t)arg));
	over = 1;
	vTaskDelete(NULL);
}

void umts_phone_listen(unsigned seconds)
{
	if (me.busy || me.state == LTE_UE_STATE_OFF) return;
	hooks = NULL;
	if (xTaskCreatePinnedToCore(enough, "enough", 2048, (void *)(uintptr_t)seconds, 3, NULL, 0) == pdPASS) me.busy = true, (void)run(), me.busy = false;
}
