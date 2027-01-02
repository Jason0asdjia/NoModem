/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell on one board (apps/umts_cell/main/cell.c, as it is) with an ordinary phone beside it: one that sends and hears at the same time and has a dedicated
 * channel. What it sends on that channel reaches the cell's receiver chip by chip, over whatever comes on the cable (another phone: phone.c). What it hears are
 * the cell's blocks, but not those of a frame in which the cell was silent. Its random access goes by blocks: phone.c does that chip by chip.
 * Environment: BUSY: bytes a second it wants to send; LOUD: its strength (1); REST: ms without a word, then a ping again; else a ping each 0.5 s. */
#define app_main cell_main
#include "../../../../apps/umts_cell/main/cell.c"
#undef app_main
#include "umts_dch.h"
#include "umts_rrc.h"
#include "umts_sec.h"
#include "umts_ue.h"

#define KEY "fec86ba6eb707ed08905757b1bb44b8f"
#define OPC "1006020f0a478bf6b699f15c062e42b3"
enum { ITEMS = 256, LATE = 3 };
static struct { int64_t due; unsigned frames, size; char kind; uint8_t b[82]; } item[ITEMS];
static unsigned in, out;
static struct umts_ue ue;
static struct s3_softsim_profile card;
static struct s3_softsim_sequence seq;
static struct { uint8_t bits[DCH_FRAME]; uint32_t tfci; unsigned frame; bool on; } wave[8];      /* the frames of the channel as they are sent */
static bool deaf[64];
static unsigned pings, answers, slowest, sum, wrong, lost_down;
static int64_t asked, good;              /* when its last ping went out; when its last good block on the channel came */
extern double board_first, board_off;      /* when the cell's first bank began, in samples of 40 MS/s; how far its clock is off by now: a phone follows it */

static double chip_at(double t) { return (t - board_first - board_off) * 12 / 125 + 384; }

void umts_cell_said(const char *what, const uint8_t *b, unsigned size)
{
	if (*what == 'p' || *what == 's') return;
	const unsigned f = g.filled, n = 1;
	item[in % ITEMS].due = (int64_t)((((double)(f + n) * WCDMA_FRAME - 384) * 125 / 12 + board_first) / 40e3) + 4, item[in % ITEMS].frames = f << 3 | n;
	item[in % ITEMS].kind = *what == 'f' ? 'd' : what[1] == 'd' ? 'u' : 'r', item[in % ITEMS].size = size, memcpy(item[in % ITEMS].b, b, size), in++;
}

/* The phone's part of what the cell receives: n values from t on, in the units of the DAC. */
void board_extra(double t, double step, uint32_t n, float (*xy)[2])
{
	static const uint8_t pilot[15] = {0x1f, 0x19, 0x2d, 0x09, 0x2b, 0x1f, 0x0f, 0x0b, 0x1d, 0x3f, 0x2d, 0x3b, 0x0b, 0x39, 0x39};
	static struct wcdma_prach code;
	static bool made;
	const float a = 9 * (getenv("LOUD") ? (float)atof(getenv("LOUD")) : 1.0f);
	if (!made) wcdma_prach_code(&code, UMTS_UL_CODE), made = true;
	for (uint32_t s = 0; s < n; s++, t += step) {
		const double c = chip_at(t) - 1024 - LATE;
		xy[s][0] = xy[s][1] = 0;
		if (c < 0) continue;
		const uint64_t chip = (uint64_t)c;
		const unsigned f = (unsigned)(chip / WCDMA_FRAME), i = (unsigned)(chip % WCDMA_FRAME), slot = i / 2560, k = i % 2560 / 256;
		if (!wave[f % 8].on || wave[f % 8].frame != f) continue;
		const unsigned q = k < 6 ? pilot[slot] >> k & 1U : k < 8 ? wave[f % 8].tfci >> (2 * slot + k - 6) & 1U : slot & 1U, b = wave[f % 8].bits[i / (WCDMA_FRAME / DCH_FRAME)];
		const float d = b == 2 ? 0 : (b ^ (i >> 1 & 1U) ? -15 : 15), p = q ? -dch_up[DCH_PACKETS].control : dch_up[DCH_PACKETS].control;
		const float sign = code.c1[i >> 5] >> (i & 31U) & 1U ? -a : a, wn = code.w[i >> 5] >> (i & 31U) & 1U ? -1 : 1;
		xy[s][0] = sign * (d - p * wn), xy[s][1] = sign * (p + d * wn);
	}
}

static unsigned added(const uint8_t *q, size_t n) { unsigned s = 0; for (size_t i = 0; i < n; i++) s += i % 2 ? q[i] : (unsigned)q[i] << 8; while (s >> 16) s = (s & 0xffff) + (s >> 16); return s; }
static void ip_in(void *context, const uint8_t *ip, size_t size)
{
	(void)context;
	if (size < 28 || ip[0] != 0x45 || (size_t)(ip[2] << 8 | ip[3]) != size || added(ip, 20) != 0xffff || ip[9] != 1 || added(ip + 20, size - 20) != 0xffff) { wrong++; return; }
	if (ip[27] != (uint8_t)pings || !asked) return;
	const unsigned took = (unsigned)(sdr_uptime_ms() - asked);
	answers++, sum += took, asked = 0;
	if (took > slowest) slowest = took;
	if (getenv("REST")) P("big: ping %u answered after %u ms\n", pings, took);
}
static int packet(int protocol, size_t size)
{
	uint8_t ip[576] = {0x45, 0, (uint8_t)(size >> 8), (uint8_t)size, 0, 1, 0, 0, 64, (uint8_t)protocol};
	unsigned s;
	memcpy(ip + 12, ue.ip, 4), memcpy(ip + 16, protocol == 1 ? (const uint8_t[]){10, 45, 0, 1} : (const uint8_t[]){192, 0, 2, 7}, 4);
	s = ~added(ip, 20), ip[10] = (uint8_t)(s >> 8), ip[11] = (uint8_t)s;
	if (protocol == 1) ip[20] = 8, ip[27] = (uint8_t)pings, s = ~added(ip + 20, size - 20), ip[22] = (uint8_t)(s >> 8), ip[23] = (uint8_t)s;
	else ip[21] = 7, ip[23] = 7, ip[24] = (uint8_t)((size - 20) >> 8), ip[25] = (uint8_t)(size - 20);
	return umts_ue_send_ip(&ue, ip, size);
}

/* Frame f of its channel: what it has to say. */
static void frame(unsigned f)
{
	static uint8_t x[DCH_TRCHS][2 * DCH_TTI + 1000];
	static bool signals, data;
	uint8_t d[UMTS_BODY], b[UMTS_BLOCK] = {0}, held[UMTS_DCH];
	uint32_t z[DCH_BITS];
	const uint32_t now = (uint32_t)sdr_uptime_ms();
	if (f % 2 == 0 && (data = umts_link_data(&ue.link, now, d))) (void)wcdma_encode(d, 8 * DCH_UP, 16, dch_up[DCH_PACKETS].t[0].rate, x[0]);
	if (f % 2 == 0 && (signals = umts_ue_tx(&ue, now, b) && umts_dch_from(b, ue.link.crnti, held))) held[18] &= 0xf0, (void)wcdma_encode(held, 148, 16, 3, x[3]);
	const unsigned j = data + 2U * signals, n = dch_ul_code(&dch_up[DCH_PACKETS], f % 256, j, (const uint8_t *const[]){x[0], x[1], x[2], x[3]}, z);
	for (unsigned k = 0; k < DCH_FRAME; k++) wave[f % 8].bits[k] = n ? z[k * n / DCH_FRAME >> 5] >> (k * n / DCH_FRAME & 31U) & 1U : 2;
	wave[f % 8].tfci = wcdma_tfci_word(j), wave[f % 8].frame = f, wave[f % 8].on = true;
}

static void hex(const char *s, uint8_t *to) { for (int i = 0; i < 16; i++) { unsigned v; sscanf(s + 2 * i, "%2x", &v), to[i] = (uint8_t)v; } }

static void phone(void *arg)
{
	unsigned done = 0;
	int64_t rach = 0, sent = 0, told = 0;
	const int64_t rest = getenv("REST") ? atoi(getenv("REST")) : 500;
	const unsigned busy = getenv("BUSY") ? (unsigned)atoi(getenv("BUSY")) : 0;
	(void)arg;
	hex(KEY, card.key), hex(OPC, card.opc), strcpy(card.imsi, getenv("SECOND") ? "999700000000002" : "999700000000001");
	ue.uia = umts_f9, ue.uea = umts_f8, ue.ip_in = ip_in, ue.dch = true;
	umts_ue_init(&ue, &card, &seq);
	for (;; vTaskDelay(1)) {
		const int64_t now = sdr_uptime_ms();
		if (!g.on || g.k < 10) continue;
		if (!ue.route) umts_ue_cell(&ue, 999, 70, 2, 8), ue.route |= 0x8000;
		const unsigned f = (unsigned)(g.k + g.off) / WCDMA_FRAME_BANKS;
		deaf[(f + 8) % 64] = false;
		if (ear.on && ear.kind == MESSAGE) deaf[f % 64] = true;
		while (out != in && item[out % ITEMS].due <= now) {
			uint8_t b[UMTS_BLOCK] = {0};
			const unsigned i = out++ % ITEMS, first = item[i].frames >> 3, n = item[i].frames & 7;
			unsigned bad = 0;
			for (unsigned k = 0; k < n; k++) bad += deaf[(first + k) % 64], wrong += cell.ring[(first + k) % WCDMA_RING].turns == 2;          /* any part of a block where the cell is silent: a phone reads noise there */
			if (bad) { lost_down++; continue; }
			if (item[i].kind == 'r') {
				memcpy(b, item[i].b, item[i].size), b[UMTS_BIG] = (uint8_t)item[i].size;
			} else if (item[i].kind == 'u') umts_dch_to(item[i].b, true, ue.link.crnti, b);
			else {
				struct umts_mac m = {.rb = UMTS_RB_DATA, .size = DCH_DOWN};
				memcpy(m.pdu, item[i].b, DCH_DOWN);
				good = now;
				if (ue.link.fast) umts_link_rx(&ue.link, &m, (uint32_t)now);
				continue;
			}
			if (item[i].kind == 'u') good = now;
			umts_ue_rx(&ue, b, (uint32_t)now);
		}
		if (now % 1000 == 0 && ue.state == UMTS_UE_IDLE && (!ue.side[0].registered || !ue.side[1].registered)) umts_ue_start(&ue, UMTS_WANT_CS | UMTS_WANT_PS, (uint32_t)now);
		const bool in_ = ue.side[0].registered && ue.side[1].registered;
		if (in_ && !ue.online && now % 500 == 0 && (!sent || now - sent > rest)) umts_ue_start(&ue, UMTS_WANT_DATA, (uint32_t)now);
		if (!ue.link.fast || !good) good = ue.link.fast ? now + 1500 : 0;         /* (the cell hears it first) */
		if (good && now - good > 2000) P("big: LINK LOST: no good block for 2 s, all the others are noise\n"), wrong++, good = now;          /* 25.214 4.3.1.2, N313; T313 is not waited for */
		if (!ue.link.fast) {
			uint8_t b[UMTS_BLOCK] = {0};
			if (now - rach >= 90 && umts_ue_tx(&ue, (uint32_t)now, b)) rach = now, umts_cell_up(b, umts_block_size(b), (uint32_t)now);
			done = 0;
		} else {
			const unsigned mine = (unsigned)((chip_at((double)now * 40e3) - 1024 - LATE) / WCDMA_FRAME) + 1;       /* the next one to begin */
			if (!done) done = mine;
			for (; done <= mine; done++) frame(done);
		}
		static double owed;
		owed += busy / 1000.0;
		if (ue.online && owed > 576) { if (packet(17, 576) == 0) owed -= 576; else if (owed > 1500) owed = 1500; }
		if (asked && now - asked > 15000) P("big: ping %u: no answer in 15 s\n", pings), asked = 0;
		if (ue.online && !asked && now - sent > rest) { pings++; if (packet(1, 84) == 0) asked = sent = now; else pings--; }
		if (now - told < 5000) continue;
		told = now;
		P("big: %s%s, pings %u, answered %u, mean %u ms, slowest %u; blocks down lost %u, wrong %u\n", in_ ? "signed in" : "not signed in", ue.link.fast ? ", on the channel" : ue.online ? ", online" : "", pings, answers, answers ? sum / answers : 0, slowest, lost_down, wrong);
	}
}

void app_main(void) { cell_main(), xTaskCreatePinnedToCore(phone, "phone", 0, NULL, 1, NULL, 2); }
