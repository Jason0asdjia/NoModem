/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See nb_site.h. */
#include "nb_site.h"

#include <string.h>

#include "sdr_os.h"
#include "tower_conn.h"
#include "tower_dl.h"

#define P sdr_console_printf
enum {
	KNOCK_EVERY = 320, KNOCK_AT = 16, KNOCK_LONG = 8 /* 5.6 ms, and the way back to sending */,	/* as SIB2 says */
	SPACE = 16,			/* a search space begins in every 16th subframe */
	WINDOW = 160,			/* ... and 10 of them after a preamble its answer has to come */
	AFTER = 2,			/* ms from the end of what is heard until the cell sends again */
	TONE = 8, ACK_TONE = 3,		/* of 15 kHz: off the preambles' and off the middle, where the receiver's own carrier is */
	DOWN_TRIES = 4, UP_TRIES = 3,
	READING = 5,			/* ms for each resource unit until what was heard is read, and the ear free for the next knock */
	P_RNTI = 0xfffe,
	LOST = 100,			/* ms after which nothing more is told about a silence */
};
enum kind { IDLE, RESPONSE, MSG3, MSG4, DOWN, UP, PAGE };
static const char *const names[] = {"-", "answer", "request", "setup", "down", "up", "page"};

struct nb_site_count nb_site_count;

static struct nb_cell cell;
static struct tower_net net;
static SDR_RTC_NOINIT struct tower_link link;	/* 5 KB: not in the memory that the radio needs */
static struct tower_conn conn;
static struct tower_ue kept[NB_CARDS];		/* what stays of each card's device while it rests, */
static struct nr_box boxes[NB_CARDS];		/* and the text that waits for it */
static struct { uint32_t every, last; uint16_t number; bool open; } ping;	/* ms */
static void (*entropy)(void *, size_t);
static struct {
	enum kind kind;
	uint16_t rnti;
	uint8_t tries, count, ndi, itbs, isf;
	uint32_t dci, data[10], ear;	/* subframes: the DCI's, the block's; when the silence begins */
	unsigned quiet;			/* ... its length, 0: none */
	struct nb_up up;		/* what is listened for */
	uint8_t w_dci[NB_DCI_CODED], w[3 * (NB_BLOCK_BITS + 24)];
	uint16_t bits;
	uint8_t pdu[NB_BLOCK_BITS / 8];
} x;
static struct { uint8_t n, pdu[NB_BLOCK_BITS / 8]; } held;	/* a block down that a knock cut off: it goes again after the knock's answer, not at the poll's time */
static struct { uint16_t rnti, last; bool ndi_down, ndi_up, wants, owes; float late, hz; } ue;	/* the connected device; owes: a grant ends its random access */
static struct { bool waits; int tone; uint32_t from; float late, hz; } knock;
static uint32_t next;			/* the first subframe not yet made */

/* Table 16.4.1.5.1-1 of 36.213, up to 680 bits: by I_TBS, for 1, 2, 3, 4, 5, 6, 8 and 10 subframes. */
static const uint16_t sizes[13][8] = {
	{16, 32, 56, 88, 120, 152, 208, 256}, {24, 56, 88, 144, 176, 208, 256, 344}, {32, 72, 144, 176, 208, 256, 328, 424}, {40, 104, 176, 208, 256, 328, 440, 568},
	{56, 120, 208, 256, 328, 408, 552, 680}, {72, 144, 224, 328, 424, 504, 680}, {88, 176, 256, 392, 504, 600}, {104, 224, 328, 472, 584, 680}, {120, 256, 392, 536, 680},
	{136, 296, 456, 616}, {144, 328, 504, 680}, {176, 376, 584}, {208, 440, 680}};
static const uint8_t lengths[8] = {1, 2, 3, 4, 5, 6, 8, 10};

/* Is a stretch of time clear of the preambles' silence? */
static bool clear(uint32_t from, uint32_t to)
{
	for (; from < to; from++) if ((from + KNOCK_EVERY - KNOCK_AT) % KNOCK_EVERY < KNOCK_LONG) return false;
	return true;
}

static uint32_t sent(uint32_t n)	/* the first subframe from n on that a block or a DCI may use */
{
	while (!nb_dl_free(n)) n++;
	return n;
}

/* The exchange x gets its place: the next search space after which everything fits. */
static void place(void)
{
	static const uint8_t ack_after[4] = {13, 15, 17, 18}, grant_after[4] = {8, 16, 32, 64};
	const bool down = x.kind != UP && x.kind != MSG3;
	uint8_t b[4] = {0};
	struct nb_pen p = {b, 0};
	for (uint32_t at = (next + SPACE - 1U) / SPACE * SPACE;; at += SPACE) {
		uint32_t end = x.dci = sent(at);
		int i = 0;
		if (down) {
			for (int k = 0; k < x.count; k++) end = x.data[k] = sent(k ? end + 1U : end + 5U);
			for (; i < (x.kind == RESPONSE ? 1 : 4); i++) {
				x.up.subframe = end + (x.kind == RESPONSE ? 12U + 1U : ack_after[i]);
				if (clear(x.dci, x.up.subframe + 8U + AFTER + READING)) break;
			}
			if (i == (x.kind == RESPONSE ? 1 : 4)) continue;
		} else {
			while (i < 4 && !clear(x.dci, x.dci + grant_after[i] + 1U + (8U + READING) * x.up.units + AFTER)) i++;
			if (i == 4) continue;
			x.up.subframe = x.dci + grant_after[i] + 1U;
		}
		x.ear = x.up.subframe - 1U;
		x.quiet = 1U + (!down || x.kind == RESPONSE ? 8U * x.up.units : 2U) + AFTER;
		if (down) {		/* format N1 */
			nb_put(&p, 2, 2), nb_put(&p, 0, 3), nb_put(&p, x.isf, 3), nb_put(&p, x.itbs, 4), nb_put(&p, 0, 4), nb_put(&p, x.ndi, 1);
			nb_put(&p, x.kind == RESPONSE ? 0 : 4U * (unsigned)i + ACK_TONE, 4), nb_put(&p, 0, 2);
		} else {		/* format N0: 4 resource units with 472 bits or one with 88 */
			nb_put(&p, 0, 1), nb_put(&p, TONE, 6), nb_put(&p, x.up.units - 1U, 3), nb_put(&p, (unsigned)i, 2), nb_put(&p, x.up.units == 4 ? 7 : 6, 4);
			nb_put(&p, 0, 1 + 3), nb_put(&p, x.ndi, 1), nb_put(&p, 0, 2);
		}
		nb_dl_dci(b, NB_DCI_BITS, x.rnti, x.w_dci);
		return;
	}
}

/* A block of n bytes for rnti, padded with zeros: the fewest subframes that keep the code rate below 0.6. */
static void block(enum kind kind, uint16_t rnti, bool ndi, int n)
{
	int best = -1;
	for (int f = 0; f < 8 && best < 0; f++)
		for (int t = 0; t < 13; t++)
			if (sizes[t][f] >= 8 * n && 10 * (sizes[t][f] + 24) <= 6 * 2 * NB_RES * lengths[f]) { best = 8 * t + f; break; }
	x.itbs = (uint8_t)(best / 8), x.isf = (uint8_t)(best % 8);
	x.kind = kind, x.rnti = rnti, x.ndi = ndi, x.tries = 1, x.count = lengths[x.isf], x.bits = sizes[x.itbs][x.isf];
	memset(x.pdu + n, 0, sizeof(x.pdu) - (size_t)n);
	nb_dl_block(x.pdu, x.bits, x.w);
}

static void down(enum kind kind, uint16_t rnti, bool ndi, int n)
{
	block(kind, rnti, ndi, n);
	x.up = (struct nb_up){.pci = cell.pci, .rnti = rnti, .tone = kind == RESPONSE ? TONE : ACK_TONE, .bits = 88, .units = 1, .order = kind == RESPONSE ? 2 : 1};
	place();
}

static void up(enum kind kind, uint16_t rnti, bool ndi, bool large)
{
	x.kind = kind, x.rnti = rnti, x.ndi = ndi, x.tries = 1;
	x.up = (struct nb_up){.pci = cell.pci, .rnti = rnti, .tone = TONE, .bits = large ? 472 : 88, .units = large ? 4 : 1, .order = 2};
	place();
}

/* The answer to a preamble (36.321 6.1.5, figure 6.1.5-3b): no timing advance, for the cell knows how late the device is; Msg3 on one tone, 88 bits in one unit. */
static void respond(void)
{
	struct nb_pen p = {x.pdu, 0};
	const uint32_t frame = (knock.from + KNOCK_AT) / 10U % 1024U;
	memset(x.pdu, 0, sizeof(x.pdu));
	ue.last = (uint16_t)(ue.last % 0xfffU + 1U);
	nb_put(&p, 1, 2), nb_put(&p, (uint32_t)knock.tone, 6);
	nb_put(&p, 0, 1 + 11);
	nb_put(&p, 1, 1), nb_put(&p, TONE, 6), nb_put(&p, 0, 2 + 3), nb_put(&p, 2, 3);
	nb_put(&p, 0, 5), nb_put(&p, 0x1000U + ue.last, 16);
	knock.waits = false;
	down(RESPONSE, (uint16_t)(1U + frame / 4U), false, 7);
	if (x.data[x.count - 1] >= knock.from + KNOCK_AT + 6U + 3U + WINDOW) x.kind = IDLE;	/* too late for it */
	else x.up.rnti = (uint16_t)(0x1000U + ue.last), nb_site_count.answers++;
}

/* Msg4: the device's request back, and RRCConnectionSetup-NB: SRB1 as by default but for one thing: a device that hears nothing of a message sends it again
 * after 2 s, not 25; the MAC as by default; its own search space as the common one. */
static void setup(const uint8_t *request)
{
	struct nb_pen p = {x.pdu, 0};
	memset(x.pdu, 0, sizeof(x.pdu));
	nb_put(&p, 0x3c, 8), nb_put(&p, 0x20, 8), nb_put(&p, 6, 8), nb_put(&p, 0x1f, 8);
	for (int i = 0; i < 6; i++) nb_put(&p, request[i], 8);
	nb_put(&p, 3, 1 + 3), nb_put(&p, 0, 2 + 1 + 1 + 2);
	nb_put(&p, 0, 1), nb_put(&p, 0x26, 6);		/* SRBs, MAC, physical layer */
	nb_put(&p, 3, 1 + 2), nb_put(&p, 0, 1 + 1), nb_put(&p, 3, 4), nb_put(&p, 7, 3), nb_put(&p, 0, 1), nb_put(&p, 1, 1);	/* t-PollRetransmit 2 s, 32 times */
	nb_put(&p, 1, 1);
	nb_put(&p, 4, 1 + 4), nb_put(&p, 0, 4), nb_put(&p, 4, 3), nb_put(&p, 0, 2);
	tower_conn_start(&conn);
	held.n = 0;
	ue.rnti = x.up.rnti, ue.wants = true, ue.owes = false, ue.ndi_down = ue.ndi_up = false;
	down(MSG4, ue.rnti, false, 16);
}

/* Nobody is connected and a text waits for a device that rests: its page, if one is due in this frame. The DCI (format N2) stands in subframe 9 or the next one
 * that is free, its block 4 ms behind. */
static void page(uint32_t frame)
{
	if (tower_page(&net, conn.subs, conn.count, frame, x.pdu) < 0) return;
	uint8_t b[2] = {0};
	struct nb_pen p = {b, 0};
	block(PAGE, P_RNTI, false, TOWER_PAGE_BYTES);
	uint32_t end = x.dci = sent(10U * frame + 9U);
	for (int k = 0; k < x.count; k++) end = x.data[k] = sent(k ? end + 1U : end + 5U);
	x.ear = end, x.quiet = 0;
	nb_put(&p, 1, 1), nb_put(&p, x.isf, 3), nb_put(&p, x.itbs, 4), nb_put(&p, 0, 4 + 3);
	nb_dl_dci(b, NB_DCI_PAGE_BITS, P_RNTI, x.w_dci);
	nb_site_count.pages++;
}

/* Nothing is under way: what is due? */
static void choose(void)
{
	const uint32_t frame = next / 10U;
	const bool live = ue.rnti && tower_conn_live(&conn);
	if (knock.waits) {
		respond();
		if (x.kind != IDLE) return;
	}
	if (!ue.rnti) {
		static uint32_t asked;
		if (frame != asked && next % 10U < 9U) page(asked = frame);
		return;
	}
	if (ping.every && next - ping.last >= ping.every && tower_attach_ping(&link, (uint16_t)(ping.number + 1U), 32)) {
		nb_site_count.pings++, nb_site_count.lost += ping.open;
		ping.number++, ping.open = true, ping.last = next;
	}
	if (!ue.owes) {
		if (held.n) {
			memcpy(x.pdu, held.pdu, held.n);
			down(DOWN, ue.rnti, ue.ndi_down, held.n), held.n = 0;
			return;
		}
		uint8_t mac[TOWER_CONN_BIG];
		const int n = tower_conn_dl(&conn, frame, mac);
		if (n > 0) {
			const size_t used = tower_mac_dl_used(mac);
			memcpy(x.pdu, mac, used);
			ue.wants |= tower_conn_polls(mac);
			ue.ndi_down = !ue.ndi_down;
			return down(DOWN, ue.rnti, ue.ndi_down, (int)used);
		}
		if (live && !tower_conn_live(&conn)) {
			P("nb: the connection is over\n");
			ue.rnti = 0;
			return;
		}
	}
	if (ue.owes || ue.wants || link.state < TOWER_ATTACH_ACTIVE) {	/* until it is signed in it is asked all the time: it would have to knock for every answer */
		const bool large = conn.more || link.state != TOWER_ATTACH_ACTIVE;
		ue.wants = ue.owes = false, ue.ndi_up = !ue.ndi_up;
		up(UP, ue.rnti, ue.ndi_up, large);
	}
}

unsigned nb_site_subframe(uint32_t n, struct nb_tone s[NB_SYMBOLS][NB_TONES])
{
	next = n;
	if (x.kind != IDLE && n > x.ear + x.quiet + LOST) P("nb: a silence was missed\n"), x.kind = IDLE;	/* the radio came back too late from another one */
	if (x.kind == IDLE && n % 8U == 0) choose();
	const bool open = nb_dl_subframe(&cell, n, s);
	next = n + 1U;
	if (n % KNOCK_EVERY == KNOCK_AT && !(x.kind == PAGE && x.dci < n + KNOCK_LONG)) return KNOCK_LONG;	/* some cards' place for a page is always in this silence: the page goes first */
	if (x.kind == IDLE) return 0;
	if (open && n == x.dci) nb_dl_send(&cell, s, x.w_dci, x.kind == PAGE ? 3 * (NB_DCI_PAGE_BITS + 16) : NB_DCI_CODED, 0, n, 0);
	for (int i = 0; open && x.kind != UP && x.kind != MSG3 && i < x.count; i++)
		if (n == x.data[i]) nb_dl_send(&cell, s, x.w, 3 * (x.bits + 24), i, x.data[0], x.rnti);
	if (n == x.ear && x.kind == PAGE) x.kind = IDLE;
	return n == x.ear ? x.quiet : 0;
}

static void event(enum tower_conn_event e)
{
	static const char *const said[] = {[TOWER_CONN_CHALLENGE] = "asks to sign in: authentication", [TOWER_CONN_RES_OK] = "the card's answer is right", [TOWER_CONN_RES_BAD] = "the card's answer is WRONG",
		[TOWER_CONN_RESYNC] = "the card wants a newer number", [TOWER_CONN_ATTACHED] = "SIGNED IN", [TOWER_CONN_SERVICE] = "is back", [TOWER_CONN_BADMSG] = "an unknown answer"};
	if (e == TOWER_CONN_REFUSED) P("nb: refused: %s\n", tower_conn_refusal(&conn));
	else if (e != TOWER_CONN_NONE) P("nb: device %u: %s%s\n", conn.who, said[e], e == TOWER_CONN_ATTACHED && link.combined ? ", with texts" : "");
}

static void received(const uint8_t *mac, size_t size)
{
	uint8_t random[16];
	entropy(random, sizeof(random));
	const bool texting = link.texting;
	event(tower_conn_ul(&conn, next / 10U, mac, size, random));
	if (texting && !link.texting && !boxes[link.who].size) P("text: device %u has it\n", link.who);
	ue.wants |= conn.more;
	if (ping.open && link.pong == ping.number) ping.open = false, nb_site_count.pongs++, nb_site_count.round = next - ping.last;
}

void nb_site_listen(uint32_t n, struct nb_air *a, struct nb_heard *h)
{
	static uint8_t work[NB_UP_WORK] __attribute__((aligned(16)));
	*h = (struct nb_heard){.n = n};
	if (n % KNOCK_EVERY == KNOCK_AT) {
		h->good = nb_knock(a, cell.pci, 0, &h->knock);
		return;
	}
	const bool first = x.kind == RESPONSE;
	a->first -= 1000, a->late = (double)(first ? knock.late : ue.late), a->hz += (double)(first ? knock.hz : ue.hz);	/* times from the subframe the device sends in */
	if (x.kind == MSG4 || x.kind == DOWN) h->ack = (int8_t)nb_ack(a, &x.up, &h->r);
	else h->good = nb_up(a, &x.up, work, h->pdu, &h->r);
}

void nb_site_heard(const struct nb_heard *h)
{
	const enum kind kind = x.kind;
	const uint8_t *const pdu = h->pdu;
	if (h->n % KNOCK_EVERY == KNOCK_AT) {
		const struct nb_knock *k = &h->knock;
		if (!h->good) return;
		nb_site_count.knocks++;
		P("nb: a knock: tone %d, %.1f us late, %.0f Hz off, %.1f dB\n", k->tone, (double)k->late, (double)k->hz, (double)k->snr);
		knock.waits = true, knock.tone = k->tone, knock.from = h->n - KNOCK_AT, knock.late = k->late, knock.hz = k->hz;
		return;
	}
	if (kind == IDLE || h->n != x.ear) return;
	if (kind == RESPONSE) ue.late = knock.late, ue.hz = knock.hz;	/* (a connected device that knocks again is the same one) */
	if (kind == MSG4 || kind == DOWN) {
		nb_site_count.down += h->ack == 1, nb_site_count.down_bad += h->ack != 1;
		if (h->ack != 1) P("nb: %s, try %u: %s (%.1f dB)\n", names[kind], x.tries, h->ack ? "no answer" : "not read", (double)h->r.snr);
		const bool cut = h->ack != 1 && kind == DOWN && knock.waits;	/* (a device that knocks hears nothing else) */
		if (cut) held.n = (uint8_t)(x.bits / 8U), memcpy(held.pdu, x.pdu, held.n);
		if (h->ack == 1 || cut || x.tries++ == DOWN_TRIES) {
			if (h->ack == 0 && kind == MSG4) ue.rnti = 0;	/* without any answer it may have read it: it is asked, and the core gives up in time */
			x.kind = IDLE;
		} else place();
		return;
	}
	nb_site_count.up += h->good, nb_site_count.up_bad += !h->good;
	if (!h->good || kind != UP)
		P("nb: %s, try %u: %s, %.1f dB, %.0f Hz, level %.0f\n", names[kind == RESPONSE ? MSG3 : kind], x.tries, h->good ? "read" : "BAD", (double)h->r.snr, (double)(h->r.hz + ue.hz), (double)h->r.level);
	if (!h->good && x.tries++ < UP_TRIES && !(knock.waits && kind == UP)) {	/* (a device that knocks hears no grants) */
		if (kind == RESPONSE) x.kind = MSG3, x.rnti = x.up.rnti, x.ndi = 0;
		place();
		return;
	}
	x.kind = IDLE;
	if (!h->good) return;
	if (kind == UP) return received(pdu, x.up.bits / 8U);
	switch (tower_conn_nb_msg3(pdu, 11, ue.rnti)) {
	case TOWER_MSG3_REQUEST: setup(pdu + 2); break;
	case TOWER_MSG3_CRNTI: P("nb: it is the connected device\n"); ue.owes = true; if (tower_conn_live(&conn)) received(pdu, 11); break;
	default: P("nb: neither a request nor the device that is connected: %02x %02x %02x\n", pdu[0], pdu[1], pdu[2]);
	}
}

static void text_in(void *context, unsigned who, const char *to, const char *text) { (void)context, P("text: from card %u to %s: %s\n", who, to, text); }
int nb_site_text(const char *to, const char *text) { return tower_text(&net, to, text); }
void nb_site_ping(uint32_t seconds) { ping.every = 1000U * seconds, ping.last = next; }

void nb_site_begin(const struct nb_cell *c, struct tower_sub *subs, unsigned count, void (*random)(void *, size_t))
{
	cell = *c, entropy = random;
	nb_dl_init(&cell);
	net = (struct tower_net){.ue_ip = {10, 45, 0, 2}, .ip = {10, 45, 0, 1}, .tac = {(uint8_t)(c->tac >> 8), (uint8_t)c->tac}, .mme = {0x80, 1, 1}, .tmsi = {0xc0, 0, 0, 1}, .t3412 = 0xe0, .cipher = true, .nb = true,
		.apn = "\3lab", .host = "\5tower\3lab", .ues = kept, .post = {.boxes = boxes, .count = count, .console = "15550100", .text_in = text_in}};
	memset(kept, 0, sizeof(kept)), memset(boxes, 0, sizeof(boxes)), memset(&ping, 0, sizeof(ping)), memset(&link, 0, sizeof(link));
	for (unsigned i = 0; i < count; i++) memcpy(boxes[i].number, "99910001", 9), boxes[i].number[7] = (char)('1' + i);	/* as in the other cells */
	if (count) (void)tower_plmn(subs[0].imsi, net.plmn);
	conn = (struct tower_conn){.link = &link, .net = &net, .subs = subs, .count = (uint8_t)count};
	tower_conn_start(&conn);
	memset(&x, 0, sizeof(x)), memset(&ue, 0, sizeof(ue)), knock.waits = false, next = 0;
	nb_site_count = (struct nb_site_count){0};
}
