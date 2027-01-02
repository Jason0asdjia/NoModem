/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See umts_cell.h. */
#include "umts_cell.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dch.h"
#include "esp_sdr/esp_sdr_tx.h"
#include "s3_lte_sec.h"		/* wipe() */
#include "umts_core.h"
#include "umts_dch.h"
#include "umts_sec.h"
#ifdef TOWER_HOST
#include "tower_host.h"
#endif

#define P sdr_console_printf
enum { cards = 3, phones = 2, in_hand = 3 /* speech frames kept against the PC's jitter */ };
struct umts_cell_count umts_cell_count;
uint32_t umts_cell_heard, umts_cell_two;
volatile uint8_t umts_cell_look;

static struct wcdma_dl *cell;
static struct umts_core cores[phones];
static struct umts_sub subs[cards];
static struct nr_box boxes[cards];
static struct tower_net net;
static bool cipher;
static bool fast;		/* packets get a dedicated channel */
static int have;		/* cards */
static struct { uint32_t frame, pi; bool on; uint8_t block[30]; } page;
static struct { uint8_t call[phones]; uint32_t state[phones]; } told;	/* what the console was told last */

/* The dedicated channel, a call's or packets': each channel's interval being sent (dch_dl_tti()), a signalling block that waits for the next one, whose phone it is */
static struct {
	bool on, waits, there, plays, signals;	/* signals: this interval has a signalling block; on: it is sent; there: the phone has been heard on it (until then its blocks go out on the FACH as well) */
	int who, steps, quiet;		/* steps of the phone's power still to order; frames since it was last there */
	struct dch_dl plan;
	uint8_t tti[UMTS_TURNS ? 752 : 4 * 600], held[UMTS_DCH];
	uint32_t rach, heard;		/* when the phone was last heard on the RACH after the call's setup went out; on the channel */
	uint8_t speech[UMTS_TURNS ? 1 : 8][32], in, out;	/* the far end's frames */
	uint32_t up, down;		/* packets: blocks in the 5 s under way */
} dd;

#ifdef ESP_PLATFORM
#define said(what, b, size) ((void)0)
#else
#define said umts_cell_said
#endif

static int digit(char c) { return c >= '0' && c <= '9' ? c - '0' : (c | 32) >= 'a' && (c | 32) <= 'f' ? (c | 32) - 'a' + 10 : -1; }

/* size bytes of hex, then the end or a blank */
static bool unhex(const char *p, uint8_t *to, size_t size)
{
	for (size_t i = 0; i < size; i++, p += 2) {
		if (digit(p[0]) < 0 || digit(p[1]) < 0) return false;
		to[i] = (uint8_t)(digit(p[0]) << 4 | digit(p[1]));
	}
	return !*p || *p == ' ';
}

static void text_in(void *context, unsigned who, const char *to, const char *text) { (void)context, P("text: from phone %u to %s: %s\n", who, to, text); }

int umts_cell_cards(char *line)
{
	const char *p = line;
	int n = 0, rc;
	wipe(subs, sizeof(subs));
	while ((rc = tower_card(&p, n < cards ? &subs[n].card : NULL, n ? subs[0].card.imsi : NULL)) > 0) n++;
	if (rc) n = -1, wipe(subs, sizeof(subs));
	else if (n) (void)tower_plmn(subs[0].card.imsi, net.plmn);
	return have = n < 0 ? 0 : n, n;
}

void umts_cell_begin(struct wcdma_dl *c, const struct umts_cell_set *set)
{
	const char *const d = have ? subs[0].card.imsi : "99970";
	const struct wcdma_sysinfo_cell si = {.mcc = (uint16_t)((d[0] & 15) * 100 + (d[1] & 15) * 10 + (d[2] & 15)), .mnc = (uint16_t)((d[3] & 15) * 10 + (d[4] & 15)), .mnc_digits = 2,
		.lac = (uint16_t)(1 + set->starts % 65000), .big = set->big, .turn = (uint8_t)set->starts, .rac = UMTS_RAC, .cell_id = 1, .psc = UMTS_PSC, .pilot_dbm = (int8_t)((UMTS_TURNS ? 34 : 40) + (esp_sdr_tx_power(set->step) - esp_sdr_tx_power(5)) / 4),	/* (by turns less: an ordinary phone is not to drown our own) */
		 .barred = set->barred};
	wcdma_sysinfo_init(&si);
	cell = c, cipher = set->cipher, fast = set->fast;
	page.on = false, umts_cell_count = (struct umts_cell_count){0}, umts_cell_two = umts_cell_look = 0;
	memset(&dd, 0, sizeof(dd)), memset(boxes, 0, sizeof(boxes)), memset(&told, 0, sizeof(told));
	memcpy(net.ue_ip, (const uint8_t[]){10, 45, 0, 2}, 4), memcpy(net.ip, (const uint8_t[]){10, 45, 0, 1}, 4);
	net.tac[0] = (uint8_t)(si.lac >> 8), net.tac[1] = (uint8_t)si.lac, net.tmsi[3] = 1, net.t3412 = 0xe0, net.apn = "\3lab", net.host = "\5tower\3lab";
	net.post = (struct nr_post){boxes, (unsigned)have, "15550100", text_in, NULL};
	for (int i = 0; i < have; i++) sprintf(boxes[i].number, "%d", 99910001 + i);	/* as in the 5G cell */
	for (int i = 0; i < phones; i++) cores[i].uia = umts_f9, cores[i].uea = cipher ? umts_f8 : NULL, cores[i].random = umts_cell_random, cores[i].big = set->big;
	umts_core_init(cores, phones, &net, subs, (unsigned)have);
}

/* The dedicated channel */

/* channel i's interval in dd.tti: at most 4 frames each, and all these channels' bits of a frame are at most 600. The packets' channel has none: its interval is a frame */
static uint8_t *interval(unsigned i)
{
	unsigned at = 0;
	for (unsigned k = 0; k < i; k++) if (!dd.plan.c->t[k].turbo) at += 4U * dd.plan.h[k];
	return dd.tti + at;
}

/* n bits from bit `at` of `from`, to the top of `to`'s bytes */
static void bits(const uint8_t *from, unsigned at, unsigned n, uint8_t *to)
{
	memset(to, 0, (n + 7U) / 8U);
	for (unsigned i = 0; i < n; i++) to[i / 8U] |= (uint8_t)((from[(at + i) / 8U] >> (7U - (at + i) % 8U) & 1U) << (7U - i % 8U));
}

static bool packets(void) { return dd.plan.c != &dch_down[DCH_CALL]; }
static void look(void) { dd.there = false, dd.rach = 0, umts_cell_look = 2; if (!UMTS_TURNS) P(packets() ? "D\n" : "S\n"); }	/* the ear leaves the RACH for the dedicated channel, for 5 s if it finds nothing */

/* Before the core is asked for a block: is there a dedicated channel for a call or packets, who has it? */
static void calls(uint32_t now)
{
#define HAS(c) ((c).call || (c).speech || (c).link.fast)
	unsigned taken = 0;
#ifdef TOWER_HOST
	tower_host_uplink = dd.on && packets() ? (UMTS_TURNS ? 43U : 100U) * DCH_UP : (UMTS_TURNS ? 10U : 16U) * (umts_size(cores->big) - 5U);	/* on the RACH: messages a second (turns.h; a phone's own limit) */
#endif
	for (int i = 0; i < phones; i++) taken += HAS(cores[i]);
	for (int i = 0; i < phones; i++) {
		const bool free = taken == HAS(cores[i]) && !(dd.on && dd.who != i);
		cores[i].call_off = UMTS_TURNS || !free || cipher, cores[i].fast = free && fast;
		if (cores[i].call != told.call[i]) {
			const unsigned is = cores[i].call, was = told.call[i];
			told.call[i] = (uint8_t)is, P("call %d %u %s\n", i, is, cores[i].dialled);
			if (!was || !is || is == UMTS_CALL_ACTIVE) P("3g: phone %d: a call %s\n", i, !was ? "begins" : is ? "is connected" : "has ended");
		}
		if (!(cores[i].speech || cores[i].link.fast) || dd.on) continue;
		memset(dd.tti, 2, sizeof(dd.tti));		/* (2: not sent, until the first interval) */
		dch_dl_plan(&dd.plan, &dch_down[cores[i].speech ? DCH_CALL : DCH_PACKETS]);
		dd.on = true, dd.quiet = 0, dd.who = i, dd.plays = dd.signals = false, dd.in = dd.out = 0, dd.heard = now, dd.up = dd.down = 0;
		if (packets()) P("data: phone %d: a dedicated channel, up to %u bytes a second down, %u up\n", i, (UMTS_TURNS ? 56U : 100U) * DCH_DOWN * DCH_BLOCKS, (UMTS_TURNS ? 43U : 100U) * DCH_UP);
		look();
	}
	if (!dd.on) return;
	if (!cores[dd.who].speech && !cores[dd.who].link.fast) { dd.on = dd.waits = false, umts_cell_look = 0; return; }
	if (!cores[dd.who].on_dch) dd.waits = false;
	/* A phone that is heard on the RACH after the setup went out has not had the whole of it (a block was lost), or is back there: when it has been
	 * quiet for half a second, the ear is to look again. Lost in the call: once more, too. Not heard for 15 s: the far end hangs up; the packets' connection ends. */
	if (dd.there ? now - dd.heard > 2000 : dd.rach && (int32_t)(now - dd.rach) > 500) look();
	if (now - dd.heard > 15000) {
		dd.heard = now;
		if (packets()) P("data: phone %d: not heard for 15 s\n", dd.who), umts_core_release(&cores[dd.who], now);
		else umts_core_hangup(&cores[dd.who]);
	}
}

/* Frame f of it. */
static void dedicated(uint32_t f, uint32_t now, bool whole, uint8_t out[DCH_AIR])
{
	/* Power commands (25.214 5.1.2.2.3, algorithm 2: five slots alike move the phone's power 1 dB, anything else leaves it): 0 and 1 in turn, across
	 * the frames too (by algorithm 1 that would be 1 dB up and down in turn); a step: the frame's first five alike. */
	unsigned tpc = f & 1 ? 0x5555 : 0x2aaa;
	const uint8_t *part[DCH_TRCHS];
	if (dd.steps > 0) tpc |= 0x1f, dd.steps--;
	else if (!dd.there && ++dd.quiet > 60) tpc |= 0x1f;	/* not found for 0.6 s: louder, 1 dB a frame */
	if (dd.there) dd.quiet = 0;
	else if (dd.steps < 0) tpc &= ~0x1fU, dd.steps++;
	if (f % dd.plan.c->t[DCH_SIGNALLING].frames == 0) {
		if (!whole) dd.signals = false;		/* (its next frame: what waits goes on waiting) */
		else dch_dl_tti(&dd.plan, DCH_SIGNALLING, dd.signals = dd.waits, dd.held, interval(DCH_SIGNALLING));
		if (dd.signals) said("ddown", dd.held, UMTS_DCH), dd.waits = false;
	}
	if (!packets() && f % 2 == 0) {			/* a speech frame: its classes A, B, C; a silence descriptor: A alone; nothing: A's CRC alone */
		const unsigned there = (uint8_t)(dd.in - dd.out);
		const uint8_t *const fr = dd.speech[dd.out % 8U];
		uint8_t a[11], b[13], c[8];
		unsigned kind = 15;
		dd.plays = there >= in_hand || (dd.plays && there);
		if (dd.plays) kind = fr[0] >> 3 & 15U, dd.out++, said("sdown", fr, kind == 7 ? 32 : kind == 8 ? 6 : 1);
		bits(fr + 1, 0, 81, a), bits(fr + 1, 81, 103, b), bits(fr + 1, 184, 60, c);
		dch_dl_tti(&dd.plan, 0, kind == 7 ? 2 : kind == 8, a, interval(0));
		dch_dl_tti(&dd.plan, 1, kind == 7, b, interval(1));
		dch_dl_tti(&dd.plan, 2, kind == 7, c, interval(2));
	}
	for (unsigned i = 0; i < DCH_TRCHS; i++) part[i] = dd.plan.c->t[i].turbo || !whole ? NULL : interval(i) + f % dd.plan.c->t[i].frames * dd.plan.h[i];
	/* packets: as many blocks as there are and the frame holds, once the phone is there, and not in a frame that is mostly silent */
	uint8_t blocks[DCH_BLOCKS * (DCH_DOWN + 2)];
	unsigned n = 0;
	for (; packets() && dd.there && whole && n < DCH_BLOCKS && umts_link_data(&cores[dd.who].link, now, blocks + n * (DCH_DOWN + 2)); n++) said("fast", blocks + n * (DCH_DOWN + 2), DCH_DOWN);
	dch_dl_frame(&dd.plan, part, n + (dd.signals ? DCH_BLOCKS + 1U : 0), tpc, out);
	if (n) dch_dl_turbo(&dd.plan, blocks, n, out);
	dd.down += n;
	if (!packets() || f % 500) return;
	P("data: up %lu bytes a second, down %lu\n", (unsigned long)(dd.up * (DCH_UP - 2) / 5U), (unsigned long)(dd.down * (DCH_DOWN - 2) / 5U));
	dd.up = dd.down = 0;
}

bool umts_cell_end(void)
{
	bool any = false;
	for (int i = 0; i < phones; i++) any |= cores[i].state != UMTS_FREE, umts_core_release(&cores[i], cores[i].heard);
	return any;
}

void umts_cell_frame(uint32_t f, uint32_t now)
{
	uint8_t bch[31], down[UMTS_BLOCK];
	const uint8_t *data = NULL;
	const char *const called = page.on ? NULL : umts_core_page(cores, phones, now, page.block);
	/* In the S-CCPCH frame after the phone's next occasion (25.304 8.3), its indicator in the PICH frame that begins in the occasion's (25.211 5.3.3.10). */
	if (called) page.frame = wcdma_page_frame(strtoull(called, NULL, 10), f, &page.pi), page.on = true;
	bool paged = page.on && page.frame == f, dark = false;
	calls(now);
	const bool channel = UMTS_TURNS && dd.on;	/* the second table of turns.h */
	if (channel) umts_cell_two = 0, dark = turns_dch_dark(f);
	else if (UMTS_TURNS) {
		/* The second pair of silences of this period (frames 10 to 15), said here, 4 frames before core 1 needs it: only for a busy cell, not in a
		 * clear cycle, and not over a page (its indicator or its block: frames 10 to 15 and the next period's 0). */
		if (f % TURNS_PERIOD == TURNS_HALF) umts_cell_two = umts_cell_heard && now - umts_cell_heard < TURNS_BUSY_MS && !turns_clear(f) && !(page.on && page.frame - f - 2 < 7) ? f / TURNS_PERIOD + 1 : 0;
		const bool second = umts_cell_two == f / TURNS_PERIOD + 1 && f % TURNS_PERIOD >= 10;
		if (paged && second) page.frame += 128, paged = false;	/* asked for after that was said: at the phone's next occasion */
		dark = turns_dark(f) || second;		/* silent, or the phone that has just sent is not back: nothing for it */
	}
	/* the core's clock runs in here, each frame; no block when it is dark, or while one waits for the dedicated channel's next interval */
	if (umts_core_tx(cores, phones, now, dark || dd.waits ? NULL : down)) {
		dd.waits = dd.on && cores[dd.who].on_dch && umts_dch_from(down, cores[dd.who].link.crnti, dd.held);
		if (!dd.waits || !dd.there) data = down, umts_cell_count.fach++, said("down", down, umts_block_size(down));
	}
	const unsigned size = data ? umts_block_size(data) : 0;
	const int turns = !channel ? 0 : data || f % 2 == 0 || turns_whole(f) || (!dd.there && f % 8 != 7) || (page.on && page.frame - f < 2) ? 1 : 2;	/* (the page's indicator is in the frame before) */
	if (dd.on) dedicated(f, now, turns < 2, cell->dpch[f % 4U]);
	if (paged && size > UMTS_SMALL) page.frame += 128, paged = false;			/* both do not fit: at the phone's next occasion */
	cell->ring[f % WCDMA_RING].turns = (uint8_t)turns;
	wcdma_bch_block(f & 4094U, bch);
	wcdma_frame_code(&cell->ring[f % WCDMA_RING], f, bch, paged ? page.block : NULL, data, 8 * (int)size, paged ? page.pi : 0, dd.on ? dd.plan.c : NULL);
	if (paged) page.on = false, umts_cell_count.pch++, said("page", page.block, 30);
	for (int i = 0; i < have; i++) {
		const char *const news = nr_box_news(&boxes[i]);
		if (news) P("text: phone %d %s\n", i, news);
	}
	for (int i = 0; i < phones; i++) {
		const struct umts_core *const c = &cores[i];
		const uint32_t is = c->state | (uint32_t)c->side[0].step << 4 | (uint32_t)c->side[1].step << 8 | (uint32_t)c->cause << 16 | (uint32_t)c->refused << 24;
		if (is != told.state[i]) P("3g: phone %d: state %u, circuits %u, packets %u, cause %u%s%s\n", i, c->state, c->side[0].step, c->side[1].step, c->cause,
		                           c->cause != UMTS_CAUSE_NO_SERVICE ? "" : cipher ? ": NO CALLS WITH THE CIPHER ON" : ": no call on one board, beside packets, or to emergency numbers",
		                           c->refused == 0 ? "" : c->refused == 2 ? ": it could not use the dedicated channel (physical channel failure)" : ": it refused the dedicated channel for packets");
		told.state[i] = is;
	}
}

void umts_cell_up(const uint8_t *block, unsigned size, uint32_t now)
{
	uint8_t b[UMTS_BLOCK] = {0}, d[UMTS_DCH];
	memcpy(b, block, size), b[UMTS_BIG] = (uint8_t)size;
	umts_cell_count.up++;
	if (dd.on && !dd.there && umts_dch_from(b, cores[dd.who].link.crnti, d)) dd.rach = now | 1U;	/* (never 0; perhaps 1 ms ahead) */
	if (have) umts_core_rx(cores, phones, b, now);
}

bool umts_cell_line(char *p, uint32_t now)
{
	uint8_t b[UMTS_BLOCK], d[DCH_UP];
	char *const star = strchr(p, '*'), *const arg = p[0] && p[1] ? p + 2 : p + strlen(p);
	if (p[0] && p[1] && p[1] != ' ') return false;
	if (p[0] == 't') {			/* a text for a phone: t <number> <text> */
		char *const text = strchr(arg, ' ');
		if (text) *text = 0, P("text: to %s: %d\n", arg, umts_core_text(cores, arg, text + 1));
		return text;
	}
	if (UMTS_TURNS && (!p[0] || !strchr("udv", p[0]))) return false;
	if (p[0] == 'h') {			/* the far end's speech frame; one too many is dropped */
		const size_t n = strlen(arg) / 2;
		uint8_t *const to = dd.speech[dd.in % 8U];
		if ((n != 32 && n != 6 && n != 1) || (uint8_t)(dd.in - dd.out) >= 8 || !dd.on) return true;
		memset(to, 0, 32);
		return dd.in += unhex(arg, to, n), true;
	}
	if (p[0] == 'o') {
		char to[UMTS_NUMBER] = "", from[UMTS_NUMBER] = "";
		(void)sscanf(arg, "%20s %20s", to, from);
		return P("call to %s: %d%s\n", to, umts_core_call(cores, to, from), cipher ? ": NO CALLS WITH THE CIPHER ON" : ""), true;
	}
	if (p[0] == 'e') { for (int i = 0; i < phones; i++) umts_core_hangup(&cores[i]); return true; }
	/* The ear's */
	if (!p[0] || !strchr("ruvd", p[0])) return false;
	if (!star || strtoul(star + 1, NULL, 16) != umts_line_sum(p, (size_t)(star - p))) return umts_cell_count.bad++, true;
	*star = 0;
	const unsigned size = (unsigned)strlen(arg) / 2, n = size == UMTS_MID || size == UMTS_BIG ? size : UMTS_SMALL;
	if (p[0] == 'r' && unhex(arg, b, n)) umts_cell_up(b, n, now);
	if (p[0] == 'r' || !dd.on) return true;
	if (!dd.there) P("%s: phone %d is heard on its channel after %lu ms\n", packets() ? "data" : "3g", dd.who, (unsigned long)(now - dd.heard));
	dd.there = true, dd.heard = now;
	if (p[0] == 'd') {
		if (!packets() || !unhex(arg, d, DCH_UP)) return true;
		umts_cell_count.up++, dd.up++;
		return umts_core_data(&cores[dd.who], d, now), true;
	}
	if (p[0] == 'v') dd.steps = atoi(arg) < 14 ? 1 : atoi(arg) > 26 ? -1 : 0;
	if (p[0] == 'v' || !unhex(arg, d, UMTS_DCH)) return true;
	umts_dch_to(d, false, cores[dd.who].link.crnti, b);	/* to the core as if it had come over the RACH */
	umts_cell_count.up++;
	if (have) umts_core_rx(cores, phones, b, now);
	return true;
}
