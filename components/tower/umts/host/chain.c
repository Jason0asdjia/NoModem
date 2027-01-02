/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell without its radio against phones of our own code: phone (umts_ue.c) -> the ear's words when its decoder would be done -> umts_cell.c, the
 * layers above it, and wcdma_dl.c, restarted after each silence -> FACH blocks back to the phone, in the frame they are sent in. Built twice: for a cell
 * on one board (turns.h) and for one with a second board as ear, which has calls. The far end and the internet's answers are made up here.
 *   chain [runs a case [case]]   exit code 1 if a case fails. TRACE=1: what the cell prints, with its time
 *   chain bch                    the 16 blocks of the system information's cycle, for sysinfo_check.py */
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdr_os.h"
#include "tower_host.h"
#include "umts_cell.h"
#include "umts_dch.h"
#include "umts_sec.h"
#include "umts_ue.h"

int esp_sdr_tx_power(int step) { return 4 * step; }

#define KEY "fec86ba6eb707ed08905757b1bb44b8f"		/* a made-up card, keys of TS 35.208 test set 3 */
#define OPC "1006020f0a478bf6b699f15c062e42b3"

enum { bank_us = 400, frame_us = 10000, half_us = TURNS_HALF * frame_us, read_us = 31600 /* from the message's silence to its block, on the board */, talk_us = 3000000 };
static struct way { const char *name; int loss /* % of messages, FACH and paging blocks */, ahead /* so far is the card's count beyond the cell's */, data /* then packets */, texts /* then, from idle, a text
	each way */, big, cipher, two /* phones: 1 together, 2 the second 5 s later */, call /* 1: the phone calls and hangs up, 2: it is called,
	the far end hangs up, 3: an emergency call, 4: one asked for as a call, 5: a short number, 6: it calls and is gone */, fast /* packets on a dedicated channel */,
	refuses /* the phone cannot; 2: not blocks of 488 bits; 3: nor of 360 */, back /* after the packets: 1: it is quiet until the cell sends it away, 2: it is out of reach for 5 s; then a packet again */, rate /* 10 s of packets as fast as they go: 1 down,
	2 up, 3 both */; } w;
static int64_t now;					/* us; frame 0 begins at 0 */
static int64_t chip_us(int64_t chip) { return chip * frame_us / 38400; }
static uint32_t ms(void) { return (uint32_t)(now / 1000); }
static bool lost(void) { return rand() % 100 < w.loss; }

struct item { int64_t due; uint8_t size, b[82]; char kind; };	/* kind: umts_line.h's; down: r: on the FACH */
struct queue { struct item at[256]; unsigned in, out; };
static void push(struct queue *q, int64_t due, const uint8_t *b, unsigned size, char kind) { struct item *const i = &q->at[q->in++ % 256]; i->due = due, i->size = (uint8_t)size, i->kind = kind, memcpy(i->b, b, size); }
static struct item *pop(struct queue *q) { return q->out != q->in && q->at[q->out % 256].due <= now ? &q->at[q->out++ % 256] : NULL; }

/* The phones: ordinary ones, which obey the AICH. */
static struct phone {
	struct umts_ue u;
	struct s3_softsim_profile card;
	struct s3_softsim_sequence seq;
	struct queue down;
	uint8_t block[UMTS_BLOCK], page[30];		/* on its way up; a paging block on its way down */
	bool sending, out, gone;
	int64_t at, knock, first, page_due, start, done, since, next;	/* knock: the half period + 1 of its last one; first: when this access began; next: its next block or frame on the channel */
	unsigned came;					/* bytes of the last packet it got */
	void (*takes)(void *context, unsigned rb, uint8_t *sdu, size_t size);	/* a picky one's own */
	int step, res;					/* res: -2 while the run goes on, then ms or -1 */
} ph[2], *p = ph;
static int phones;

/* The cell, on the PC */
static struct wcdma_dl cell;
static struct queue up;
static uint32_t coding;					/* the frame being coded */
static char text_there[8];				/* the last text that came, at either end */
static unsigned blocks, lost_blocks, dark, refusals, both, said, heard, heard_bad;
static int call_state;
static bool ear_dch, ear_found;				/* the ear is on one channel at a time: on the call's at the cell's word, back when it finds nobody in 5 s or the phone has left */
static int64_t ear_since;
void wcdma20_run_plain(struct wcdma_job *j) { (void)j; }
void wcdma20_run_sch(struct wcdma_job *j) { (void)j; }
static void *room(size_t n) { return aligned_alloc(16, (n + 79) & ~15UL); }
void umts_cell_random(void *to, size_t n) { for (uint8_t *q = to; n--;) *q++ = (uint8_t)(rand() >> 6); }

/* The far end's frame k: speech, now and then a silence descriptor or nothing. */
static unsigned speech(unsigned k, uint8_t b[32])
{
	const unsigned kind = k % 16 == 15 ? 15 : k % 8 == 7 ? 8 : 7;
	for (int i = 0; i < 32; i++) b[i] = (uint8_t)(k * 37 + (unsigned)i * 11);
	b[0] = (uint8_t)(kind << 3 | 4);
	return kind == 7 ? 32 : kind == 8 ? 6 : 1;
}

void umts_cell_said(const char *what, const uint8_t *b, unsigned size)
{
	uint8_t want[32];
	const int64_t due = (int64_t)frame_us * (coding + (what[1] == 'd' && !UMTS_TURNS ? 4 : 1)) + 3000;	/* the interval's last frame is over */
	if (!strcmp(what, "sdown")) { heard_bad += speech(heard, want) != size || memcmp(b, want, size), heard++; return; }
	if (UMTS_TURNS && !umts_cell_look) dark += turns_dark(coding) || (*what == 'p' && turns_page(coding - 1) != coding - 1);		/* it is not heard */
	for (struct phone *q = ph; q < ph + phones; q++) {
		uint32_t pi;
		if (*what != 'p') { if (!lost()) push(&q->down, due, b, size, *what == 'f' ? 'd' : what[1] == 'd' ? 'u' : 'r'); continue; }
		if (wcdma_page_frame(strtoull(q->card.imsi, NULL, 10), coding - 1, &pi) == coding && cell.ring[coding % WCDMA_RING].pi == pi && !lost()) q->page_due = due, memcpy(q->page, b, 30);
	}
}

/* The console: what the cell prints; the PC's side of the internet, which sends each UDP packet back to its phone. */
static struct { uint8_t ip[1600], answer[2 + 1600]; size_t got, size, at; unsigned long up, down; } net;	/* up, down: bytes of whole packets, for the rate */
static size_t make(uint8_t *ip, int protocol, size_t size, bool up);
int64_t esp_timer_get_time(void) { return now; }
void sdr_sleep_us(uint32_t us) { (void)us; }
int sdr_console_getc(void) { return net.at < net.size ? net.answer[net.at++] : -1; }
int sdr_console_write(const char *s, size_t n)
{
	if (s[2] == '+') net.got = 0;
	for (size_t i = 3; i + 1 < n && s[i] != '\n'; i += 2) { unsigned v = 0; sscanf(s + i, "%2x", &v), net.ip[net.got++ % sizeof(net.ip)] = (uint8_t)v; }
	if (net.got >= 20 && net.got == (size_t)(net.ip[2] << 8 | net.ip[3])) net.up += net.got;
	return n;
}
int sdr_console_printf(const char *fmt, ...)
{
	char s[400];
	va_list a;
	va_start(a, fmt);
	const int n = vsnprintf(s, sizeof(s), fmt, a);
	va_end(a);
	if (getenv("TRACE")) printf("%.3f %s", (double)now / 1e6, s);
	if ((!strcmp(s, "S\n") || !strcmp(s, "D\n")) && !(ear_dch && ear_found)) ear_dch = true, ear_found = false, ear_since = now;
	if (!strncmp(s, "call ", 5) && s[6] == ' ') call_state = atoi(s + 7);
	if (!strncmp(s, "text: from", 10)) snprintf(text_there, 6, "%s", strrchr(s, ':') + 2);
	if (!strncmp(s, "ip?", 3)) {
		const bool whole = net.got >= 28 && net.got == (size_t)(net.ip[2] << 8 | net.ip[3]) && net.ip[9] == 17 && net.got <= TOWER_HOST_MTU;
		net.at = 0, net.size = 2 + (whole ? net.got : 0), net.answer[0] = (uint8_t)((net.size - 2) >> 8), net.answer[1] = (uint8_t)(net.size - 2);
		memcpy(net.answer + 2, net.ip, net.size - 2), net.got = 0;
		if (w.rate & 1 && phones == 1 && ph->u.online) net.size = 2 + make(net.answer + 2, 17, (size_t)atoi(s + 4), false), net.answer[0] = (uint8_t)((net.size - 2) >> 8), net.answer[1] = (uint8_t)(net.size - 2);
		else
		if (whole) memcpy(net.answer + 14, net.ip + 16, 4), memcpy(net.answer + 18, net.ip + 12, 4);
	}
	return n;
}

/* The radio by turns. listens, answer, seen: the half period + 1 in which the cell listens, whose knock it will answer, whose answer was on the AICH. */
static int64_t listens, answer, seen;
static bool asked;			/* a knock heard where it listens gets the answer */
static int64_t later;			/* the second table is so much later: us */
static bool hears[16], deaf[16];	/* frame f: the cell hears its phone on the dedicated channel; a message's silence is over it */
static bool heard_all(unsigned f, unsigned n) { unsigned k = 0; for (unsigned i = 0; i < n; i++) k += hears[(f / n * n + i) & 15]; return 2 * k >= n; }	/* half of its frames */

static void to_ear(struct phone *q, int64_t due) { const unsigned size = umts_block_size(q->block); if (lost()) lost_blocks++; else push(&up, due + rand() % 1000, q->block, size, 'r'); }

/* True when its message has just ended: messages() says what the ear makes of it. */
static bool knocks(void)
{
	const int64_t turn = (now - later) / half_us * half_us + later, place = turn + chip_us(TURNS_KNOCK);
	/* The block is chosen before the knock (slot 5 of frame 1; with two phones in every other half only after the listened place: the first knock is
	 * then the answered one). It sends the message with its next knock only if an answer was on the AICH, whoever's knock that was for; if not, it knocks
	 * on, with the same block. */
	const int64_t decide = turn + (phones == 2 && (turn / half_us * 5 / 3 & 1) ? 36000 : 13333);
	if (!p->sending && p->at < turn && now >= decide && now < decide + bank_us) {
		p->at = now;
		if (umts_ue_tx(&p->u, ms(), p->block)) p->sending = true, blocks++, p->first = now;
	} else if (p->sending && p->knock <= turn && now >= place) {
		p->knock = turn + 1;
		if (p->first > place || listens != turn + 1 || lost()) return false;	/* begun after it; not heard */
		umts_cell_heard = ms() | 1U;
		if (asked) answer = turn + 1;
	} else if (p->sending && seen == turn + 1 && now >= turn + chip_us(TURNS_KNOCK + TURNS_ANSWER + 20480 + 76800)) return p->sending = false, true;
	return false;
}
/* The messages that have just ended: none without the answer's silence; of two at once one is read: they have the same signature. */
static void messages(struct phone **sent, int n)
{
	const int64_t turn = (now - later) / half_us * half_us + later;
	if (seen != turn + 1) { lost_blocks += (unsigned)n; return; }
	both += n == 2;
	to_ear(sent[n == 2 ? rand() >> 4 & 1 : 0], turn + chip_us(TURNS_FROM2) + read_us), lost_blocks += n == 2;
}

/* The radio with an ear that hears all the time: every chance to knock, each 16 ms, is answered; the message lasts 20 ms; the block goes through the PC.
 * On the dedicated channel: a signalling block in each interval of 40 ms, one of packets in each frame, and the ear's word twice a second. */
static void always(void)
{
	char line[64];
	uint8_t d[UMTS_BODY];
	const bool there = (p->u.speech || p->u.link.fast) && !p->gone;
	if (UMTS_TURNS && !there) return;
	if (UMTS_TURNS) p->sending = false;		/* what it had begun on the RACH is over */
	if (UMTS_TURNS && umts_cell_look != 1) ear_dch = umts_cell_look, ear_found = false, umts_cell_look = umts_cell_look ? 1 : 0;
	if (ear_dch && there) ear_found = true;
	else if (ear_dch && (ear_found || now - ear_since > 5000000)) ear_dch = false;
	if (there && !p->sending) {
		const int64_t each = UMTS_TURNS ? 2 * frame_us : frame_us;	/* the block's interval */
		if (now / each != (now - bank_us) / each && umts_link_data(&p->u.link, ms(), d)) {
			if (ear_dch && !lost()) push(&up, now + each + 3000, d, DCH_UP, 'd');
			else lost_blocks++;
		}
		if (ear_dch && now / 500000 != (now - bank_us) / 500000 && (ear_found = true)) line[umts_line_end(line, sprintf(line, "v 20")) - 1] = 0, umts_cell_line(line, ms());
		const int64_t word = UMTS_TURNS ? 20000 : 40000;		/* the signalling's */
		if (now / word == p->at / word || (p->at = now, !umts_ue_tx(&p->u, ms(), p->block)) || !umts_dch_from(p->block, p->u.link.crnti, d)) return;
		blocks++;
		if (ear_dch && !lost()) push(&up, now + word + (UMTS_TURNS ? 3000 : 5000), d, UMTS_DCH, 'u');
		else lost_blocks++;
	} else if (!p->sending && !p->gone && now >= p->next + 25000 /* a phone needs so long between two messages: 16 a second at most, measured */ && now / frame_us != p->at / frame_us && (p->at = now, umts_ue_tx(&p->u, ms(), p->block))) p->sending = true, blocks++, p->next = (now / 16000 + 1) * 16000 + 25333;
	else if (p->sending && now >= p->next) {
		p->sending = false;
		if (ear_dch) lost_blocks++;
		else to_ear(p, now + 8000);
	}
}

static void hex(const char *s, uint8_t *to) { for (int i = 0; i < 16; i++) { unsigned v; sscanf(s + 2 * i, "%2x", &v), to[i] = (uint8_t)v; } }
static unsigned added(const uint8_t *q, size_t n, unsigned s) { for (size_t i = 0; i < n; i++) s += i % 2 ? q[i] : (unsigned)q[i] << 8; while (s >> 16) s = (s & 0xffff) + (s >> 16); return s; }
static void ip_in(void *context, const uint8_t *ip, size_t size)	/* as strict as a real one: address, length, checksum */
{
	struct phone *const q = context;
	net.down += size;
	if (size >= 28 && ip[0] == 0x45 && (size_t)(ip[2] << 8 | ip[3]) == size && !memcmp(ip + 16, q->u.ip, 4) && added(ip, 20, 0) == 0xffff) q->came = (unsigned)size;
}
static bool text_at_phone(void *context, const char *from, const char *text) { (void)context, (void)from, snprintf(text_there, 6, "%s", text); return true; }
static struct nr_inbox inbox = {.in = text_at_phone};
/* A ping of the cell (protocol 1), or a UDP packet to a place outside (17). */
static size_t make(uint8_t *ip, int protocol, size_t size, bool up)
{
	unsigned s;
	memset(ip, 0, size);
	memcpy(ip, (const uint8_t[]){0x45, 0, (uint8_t)(size >> 8), (uint8_t)size, 0, 1, 0, 0, 64, (uint8_t)protocol}, 10);
	memcpy(ip + (up ? 12 : 16), up ? p->u.ip : ph->u.ip, 4), memcpy(ip + (up ? 16 : 12), protocol == 1 ? (const uint8_t[]){10, 45, 0, 1} : (const uint8_t[]){192, 0, 2, 7}, 4);
	s = ~added(ip, 20, 0), ip[10] = (uint8_t)(s >> 8), ip[11] = (uint8_t)s;
	if (protocol == 1) ip[20] = 8, s = ~added(ip + 20, size - 20, 0), ip[22] = (uint8_t)(s >> 8), ip[23] = (uint8_t)s;
	else ip[21] = 7, ip[23] = 7, ip[24] = (uint8_t)((size - 20) >> 8), ip[25] = (uint8_t)(size - 20);
	return size;
}
static int packet(int protocol, size_t size)
{
	static uint8_t ip[1500];
	p->came = 0;
	return umts_ue_send_ip(&p->u, ip, make(ip, protocol, size, true));
}
static const struct { int protocol; unsigned size; } packets[] = {{1, 84}, {17, 100}, {1, 576}, {17, 1500} /* too long to come back: it must only not be in the way */, {17, 576}, {1, 84}};
enum { n_packets = sizeof(packets) / sizeof(packets[0]) };
static void line(const char *s) { char copy[100]; snprintf(copy, sizeof(copy), "%s", s); if (!umts_cell_line(copy, ms())) exit(3); }
static bool in(void) { return p->u.side[0].registered && p->u.side[1].registered; }
static void go(int step) { p->step = step, p->since = now, p->out = false; }

/* One phone's run, a round: -2 while it goes on; else ms from its start to both sides registered, or -1 if a step does not end. */
static int live(void)
{
	static const char *const dial[] = {NULL, "15550123", NULL, "112", "911", "117", "15550123"};
	struct umts_ue *const u = &p->u;
	const bool idle = u->state == UMTS_UE_IDLE;
	const int good = (int)((p->done - p->start) / 1000);
	if (p->start < 0) {
		if (now <= 100000 + rand() % 50000 + (p > ph && w.two == 2 ? 5000000 : 0)) return -2;
		p->start = now;
	}
	if (p->done < 0) {
		if (idle && !p->sending && now % 1000000 < bank_us) umts_ue_start(u, (u->side[0].registered ? 0 : UMTS_WANT_CS) | (u->side[1].registered ? 0 : UMTS_WANT_PS), ms());
		if (in()) p->done = now, refusals += u->refusals, go(0);
		return now - p->start > 60000000 ? -1 : -2;
	}
	if (now - p->since > (w.data ? 90000000 : 40000000)) return -1;
	const bool rested = idle && now - p->since > 1000000;
	if (w.rate) {
		if (p->step == 0) umts_ue_start(u, UMTS_WANT_DATA, ms()), go(1);
		else if (p->step == 1) { if (u->online && now - p->since > 1000000) net.up = net.down = 0, go(2); }
		else if (now - p->since > 10000000) return printf("  %.1f kB/s down, %.1f up\n", (double)net.down / 1e4, (double)net.up / 1e4), good;
		else if (w.rate & 2) while (packet(17, 1400) == 0) { }
	} else if (p->step >= 10) {			/* the packets are through; back again? */
		if (p->step == 10 && w.back == 2) go(11), p->gone = true;
		else if (p->step == 10 && idle) go(12), umts_ue_start(u, UMTS_WANT_DATA, ms());
		else if (p->step == 11 && now - p->since > 5000000) go(10), p->gone = false, w.back = 1, umts_ue_lost(u, ms());
		else if (p->step == 12 && !p->out) p->out = u->online && packet(1, 84) == 0;
		else if (p->step == 12 && p->came == 84) return good;
	} else if (w.data) {
		if (p->step == 0) umts_ue_start(u, UMTS_WANT_DATA, ms()), go(1);
		else if (p->step == 1) { if (u->online) go(2); }
		else if (packets[p->step - 2].protocol == 17 && p->out && (now - p->since) % 30000000 < bank_us && now > p->since + bank_us) p->out = false;	/* (the PC here keeps one packet: of two phones' at once one is lost, as it may be anywhere) */
		else if (!p->out) p->out = packet(packets[p->step - 2].protocol, packets[p->step - 2].size) == 0;	/* else its store is full: later */
		else if (p->came == packets[p->step - 2].size || packets[p->step - 2].size > 1400) { if (w.refuses > 1 && u->link.big != 3 - w.refuses) return -1; if (p->step - 1 < n_packets) go(p->step + 1); else if (w.back) go(10); else return good; }
	} else if (w.texts) {
		if (p->step == 0 && rested) text_there[0] = 0, line("t 99910001 Hello"), go(1);
		else if (p->step == 1 && !strcmp(text_there, "Hello")) go(2);
		else if (p->step == 2 && rested) text_there[0] = 0, umts_ue_send_text(u, "15550100", "World", 0, ms()), go(3);
		else if (p->step == 3 && u->text_state == NR_TEXT_REPORT) return strcmp(text_there, "World") ? -1 : good;
	} else if (w.call) {
		if (p->step == 0 && rested) {
			said = heard = heard_bad = 0;
			if (w.call == 2) line("o 99910001 15550100");
			else if (umts_ue_call(u, dial[w.call], ms())) return -1;
			go(1);
		} else if (p->step == 1 && w.call > 2 && w.call < 6 && u->call_cause == (w.call == 3 ? UMTS_CAUSE_NO_SERVICE : UMTS_CC_NO_CHANNEL) && idle) return u->speech || call_state ? -1 : good;
		else if (p->step == 1 && u->call == UMTS_CALL_ACTIVE && call_state == UMTS_CALL_ACTIVE && u->speech) go(w.call == 6 ? 5 : 2), p->next = now, p->gone = w.call == 6;
		else if (p->step == 2) {			/* the far end speaks; then somebody hangs up */
			uint8_t b[32];
			char h[80];
			if (now < p->since + talk_us) for (; p->next <= now; p->next += 20000) *strchr(h, (umts_line_hex(h, 'h', b, speech(said++, b)), '*')) = 0, line(h);
			else if (now > p->since + talk_us + 500000) {
				if (heard != said || heard_bad || strcmp(w.call == 2 ? u->caller : "15550100", "15550100")) return -1;
				if (w.call == 2) line("e");
				else umts_ue_hangup(u);
				go(3);
			}
		} else if (p->step == 3 && idle && !u->call && !call_state) {	/* is the cell still there? a call that is refused */
			if (now - p->since > 2000000) { if (umts_ue_call(u, "117", ms())) return -1; go(4); }
		} else if (p->step == 4 && u->call_cause == UMTS_CC_NO_CHANNEL && idle) return good;
		else if (p->step == 5 && !call_state) return now - p->since < 17000000 ? good : -1;	/* the cell hangs up by itself */
	} else if (idle) return good;		/* released too */
	return -2;
}

/* A phone that refuses a bearer with long blocks */
static void picky(void *context, unsigned rb, uint8_t *sdu, size_t size)
{
	struct umts_ue *const u = context;
	struct umts_rrc r;
	uint8_t no[40];
	if (rb != UMTS_SRB_CMD || umts_rrc_read(UMTS_DL_DCCH, sdu, 8 * size, &r) || r.kind != UMTS_BEARER_SETUP || r.big <= 3 - w.refuses) { p->takes(context, rb, sdu, size); return; }
	r = (struct umts_rrc){.kind = UMTS_BEARER_FAILURE, .transaction = r.transaction};
	(void)umts_link_send(&u->link, UMTS_SRB_CMD, no, (size_t)umts_rrc_write(&r, true, no, sizeof(no)));
}

/* A run of the case w; the longest sign-in in ms, or -1 if a phone fails. */
static int run(void)
{
	char cards[200] = "999700000000001 " KEY " " OPC;
	static uint32_t bank[16384] __attribute__((aligned(16)));
	uint32_t filled = 0, base = 0, msg = 0, was = 0;
	int64_t round = 0;
	phones = w.two ? 2 : 1;
	if (phones == 2) strcat(cards, " 999700000000002 " KEY " " OPC);
	memset(&up, 0, sizeof(up)), memset(ph, 0, sizeof(ph)), memset(&net, 0, sizeof(net));
	now = listens = answer = seen = 0, umts_cell_heard = 0, call_state = 0, ear_dch = ear_found = false;
	if (umts_cell_cards(cards) != phones) exit(2);
	umts_cell_begin(&cell, &(struct umts_cell_set){.big = w.big, .cipher = w.cipher, .fast = w.fast, .starts = 7});
	for (p = ph; p < ph + phones; p++) {
		for (int i = 0; i < 32; i++) p->seq.slots[i] = (uint64_t)w.ahead;
		p->start = p->done = p->at = -1, p->res = -2;
		hex(KEY, p->card.key), hex(OPC, p->card.opc), strcpy(p->card.imsi, p > ph ? "999700000000002" : "999700000000001");
		p->u.uia = umts_f9, p->u.uea = umts_f8, p->u.ip_in = ip_in, p->u.inbox = &inbox, p->u.context = p, p->u.dch = !w.refuses;
		umts_ue_init(&p->u, &p->card, &p->seq), umts_ue_cell(&p->u, 999, 70, 2, 8);
		if (w.refuses > 1) p->takes = p->u.link.deliver, p->u.link.deliver = picky;
	}
	for (uint32_t k = 0; now < 240000000; k++) {
		now = 100 + (int64_t)k * bank_us;
		if (now >= round) {				/* the app's round on core 0 */
			while ((int32_t)(filled - (k + 2) / WCDMA_FRAME_BANKS) < 4) coding = filled, umts_cell_frame(filled++, ms());
			if (k == 0) wcdma_dl_start(&cell, 0);
			(void)tower_host_down((const uint8_t[4]){0}, NULL, 0);
			char l[2 * UMTS_BIG + 8];
			for (struct item *i; (i = pop(&up));) {
				if (UMTS_TURNS && i->kind == 'r') { umts_cell_up(i->b, i->size, ms()); continue; }
				if (UMTS_TURNS && !heard_all((unsigned)((i->due - 23000) / frame_us), 2)) { lost_blocks++; continue; }
				umts_line_hex(l, i->kind, i->b, i->size), l[strlen(l) - 1] = 0;
				if (!umts_cell_line(l, ms())) exit(3);
			}
			round = now + 5000 + rand() % 3000;
		}
		/* The bank being built, as the board's loop does it: the cell's code is started anew after each silence, in the middle of a frame too; the
		 * answer is asked after that. */
		const uint32_t f = (k + 2) / WCDMA_FRAME_BANKS, b = (k + 2) % WCDMA_FRAME_BANKS, two = cell.ring[f % WCDMA_RING].turns, first = k + 2 - (two ? TURNS_DCH_LATER : 0), hb = first % (WCDMA_FRAME_BANKS * TURNS_HALF);
		later = two ? TURNS_DCH_LATER * bank_us : 0;
		const int64_t turn = (int64_t)(first / (WCDMA_FRAME_BANKS * TURNS_HALF)) * half_us + later;
		if (b == 0) hears[(f + 1) & 15] = deaf[(f + 1) & 15] = false;
		if (two == 2 && b == TURNS_DCH_BANK && !msg) hears[f & 15] = true;
		if (two && f % 8 == 7 && b == TURNS_DCH_BANK && hears[f & 15]) listens = turn + 1, asked = true;
		if (two && msg && hb >= (TURNS_FROM2 - 384) / 1536) deaf[f & 15] = true;
		cell.ai_slot = two ? 12 : TURNS_AICH;
		if (UMTS_TURNS && !two && hb == (TURNS_FROM - 384) / 1536 && (!(f & TURNS_HALF) || umts_cell_two == f / TURNS_PERIOD + 1)) listens = turn + 1, asked = turns_answered(f);
		const uint32_t silent = UMTS_TURNS && ((two == 2 && b - TURNS_DCH_BANK < TURNS_DCH_BANKS && hears[f & 15]) || (!two && listens == turn + 1 && hb >= (TURNS_FROM - 384) / 1536 && hb < (TURNS_TO - 384) / 1536) || (msg && hb >= (TURNS_FROM2 - 384) / 1536 && hb < (TURNS_TO2 - 384) / 1536));
		if (hb >= (TURNS_TO2 - 384) / 1536) msg = 0;
		if (!silent) {
			if (was) wcdma_dl_start(&cell, f), base = k + 2 - b;
			if (UMTS_TURNS && hb == (TURNS_TO - 384) / 1536 + 2 && answer == turn + 1) cell.aich = 16 | WCDMA_RACH_SIGNATURE, msg = 1;
			wcdma_dl_bank(&cell, k + 2 - base, bank);
			if (cell.missing || (UMTS_TURNS && cell.ai_on != (msg && hb >= (TURNS_KNOCK + TURNS_ANSWER + 12800 - 384) / 1536))) exit(4);	/* the answer in its banks, and nowhere else */
			if (UMTS_TURNS && cell.ai_on) seen = turn + 1;
		}
		was = silent;
		struct phone *sent[2];
		int n = 0, going = 0, most = 0;
		for (p = ph; p < ph + phones; p++) {
			for (struct item *i; (i = pop(&p->down));) {
				uint8_t d[UMTS_BLOCK] = {0};
				const unsigned f = (unsigned)(i->due / frame_us - 1);	/* it came in frame f, or ended there */
				if (UMTS_TURNS && i->kind == 'r') dark += cell.ring[f % WCDMA_RING].turns == 2;
				if (UMTS_TURNS && later && deaf[f & 15]) continue;
				if (i->kind == 'd') {
					struct umts_mac m = {.rb = UMTS_RB_DATA, .size = DCH_DOWN};
					memcpy(m.pdu, i->b, sizeof(m.pdu));
					if (!p->gone && p->u.link.fast) umts_link_rx(&p->u.link, &m, ms());
					continue;
				}
				memcpy(d, i->b, i->size), d[UMTS_BIG] = i->size;
				if (i->kind == 'u') umts_dch_to(i->b, true, p->u.link.crnti, d);
				if (!p->gone && (i->kind == 'r' || p->u.speech || p->u.link.fast)) umts_ue_rx(&p->u, d, ms());
			}
			if (p->page_due && p->page_due <= now) p->page_due = 0, (void)umts_ue_paged(&p->u, p->page, ms());
			if (p->start < 0 || p->gone) { }
			else if (!UMTS_TURNS || p->u.link.fast) always();
			else if (knocks()) sent[n++] = p;
		}
		if (n) messages(sent, n);
		for (p = ph; p < ph + phones; p++) {
			if (p->res == -2) p->res = live();
			if (p->res == -1) return -1;
			going |= p->res == -2;
			if (p->res > most) most = p->res;
		}
		if (!going) return most;
	}
	return -1;
}

int main(int argc, char **argv)
{
	static const struct way ways[] = {
		{.name = "sign-in, then released"},
		{.name = "  10 % of messages and FACH blocks lost", .loss = 10},
		{.name = "  20 % lost", .loss = 20},
		{.name = "  the card's count is ahead", .ahead = 5000},
		{.name = "then packets, in blocks of 168 bits", .data = 1},
		{.name = "  5 % lost", .loss = 5, .data = 1},
		{.name = "packets in blocks of 360 bits", .data = 1, .big = 1},
		{.name = "  5 % lost", .loss = 5, .data = 1, .big = 1},
		{.name = "packets in blocks of 488 bits", .data = 1, .big = 2},
		{.name = "  5 % lost", .loss = 5, .data = 1, .big = 2},
		{.name = "  20 % lost", .loss = 20, .data = 1, .big = 2},
		{.name = "  with the cipher", .data = 1, .big = 2, .cipher = 1},
		{.name = "  a phone that refuses them: 360 bits", .data = 1, .big = 2, .refuses = 2},
		{.name = "  one that refuses these, too: 168 bits", .data = 1, .big = 2, .refuses = 3},
		{.name = "  the same, 5 % lost, with the cipher", .loss = 5, .data = 1, .big = 2, .cipher = 1, .refuses = 3},
		{.name = "then a text each way (the phone idle: paged)", .texts = 1},
		{.name = "  5 % lost, with the cipher", .loss = 5, .texts = 1, .cipher = 1},
#if UMTS_TURNS
		{.name = "two phones together", .two = 1},
		{.name = "  the second 5 s after the first, then both send packets", .two = 2, .data = 1},
		{.name = "  5 % lost, together", .loss = 5, .two = 1, .data = 1},
		{.name = "a phone on the channel; 5 s later a second one signs in", .two = 2, .data = 1, .big = 2, .fast = 1},
		{.name = "  5 % lost, with the cipher", .loss = 5, .two = 2, .data = 1, .big = 2, .cipher = 1, .fast = 1},
#else
		{.name = "then the phone calls, 3 s of speech, it hangs up", .call = 1},
		{.name = "  5 % of the signalling blocks lost", .loss = 5, .call = 1},
		{.name = "then the phone is called, the far end hangs up", .call = 2},
		{.name = "  5 % lost", .loss = 5, .call = 2},
		{.name = "then an emergency call: refused at once", .call = 3},
		{.name = "  asked for as a call (EMERGENCY SETUP): refused", .call = 4},
		{.name = "  a short number by an ordinary SETUP: refused", .call = 5},
		{.name = "the phone calls and is gone: the cell ends the call", .call = 6},
#endif
		{.name = "packets on a dedicated channel", .data = 1, .big = 2, .fast = 1},
		{.name = "  5 % lost, with the cipher", .loss = 5, .data = 1, .big = 1, .cipher = 1, .fast = 1},
		{.name = "  a phone that cannot: on the common channels", .data = 1, .big = 1, .fast = 1, .refuses = 1},
		{.name = "  quiet for 30 s, then a packet again", .data = 1, .big = 1, .fast = 1, .back = 1},
		{.name = "  out of reach for 5 s, then a packet again", .data = 1, .big = 1, .fast = 1, .back = 2},
		{.name = "the rate, down: the common channels", .big = 2, .rate = 1},
		{.name = "  up", .big = 2, .rate = 2},
		{.name = "  a dedicated channel: down", .big = 1, .fast = 1, .rate = 1},
		{.name = "  both at once", .big = 1, .fast = 1, .rate = 3},
		{.name = "  1 % lost, both at once", .loss = 1, .big = 1, .fast = 1, .rate = 3},
	};
	if (argc > 1 && !strcmp(argv[1], "bch")) {
		uint8_t b[31];
		(void)umts_cell_cards((char[]){"001010000000001 " KEY " " OPC}), umts_cell_begin(&cell, &(struct umts_cell_set){.big = 2, .starts = 5});
		for (unsigned sfn = 0; sfn < 32; sfn += 2, printf("\n")) { wcdma_bch_block(sfn, b); for (int i = 0; i < 31; i++) printf("%02x", b[i]); }
		return 0;
	}
	const int runs = argc > 1 ? atoi(argv[1]) : 10, only = argc > 2 ? atoi(argv[2]) : -1;
	static double work[WCDMA_WORK / sizeof(double)];
	bool bad = false;
	if (wcdma_dl_init(&cell, 173, room, work)) return 1;
	tower_host_console = NULL;
	printf("%-58s %9s %7s %7s %9s %6s %5s\n", UMTS_TURNS ? "a cell on one board" : "a cell with a second board as ear", "good", "mean s", "most s", "blocks up", "lost", "two");
	for (int i = 0; i < (int)(sizeof(ways) / sizeof(ways[0])); i++) {
		int ok = 0, most = 0;
		double sum = 0;
		if (only >= 0 && i != only) continue;
		w = ways[i], blocks = lost_blocks = refusals = dark = both = 0;
		for (int r = 0; r < runs; r++) {
			w = ways[i];
			srand((unsigned)(100 * i + r + 1));
			const int took = run();
			ok += took >= 0, sum += took < 0 ? 0 : took;
			if (took > most) most = took;
		}
		const bool fails = ok != runs || dark || refusals != (w.ahead ? (unsigned)runs : 0);	/* a card that is ahead refuses once, not once a side */
		bad |= fails;
		printf("%-58s %3d of %2d %7.2f %7.2f %9.1f %6.1f %5.1f%s\n", w.name, ok, runs, ok ? sum / ok / 1000 : 0, most / 1000., (double)blocks / runs, (double)lost_blocks / runs, (double)both / runs, fails ? "  FAIL" : "");
		fflush(stdout);
	}
	printf("CHAIN %s\n", bad ? "FAILED" : "PASSES");
	return bad;
}
