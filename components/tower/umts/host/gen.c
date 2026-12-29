/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A cell that sends all the time and a phone, for the hearing board (apps/umts_cell/main/ear.c) on the made-up cable (board.h): random access messages
 * at the places the cell allows, then from the third second on a call's dedicated channel (25.211 5.2.1.1, 25.213 4.2.1, 4.3.2.2) with speech frames and
 * signalling for 2.5 s, then messages again. What the ear must say goes to the console in its own words. With PACKETS=1: a channel of packets' blocks and signalling.
 * With PAIR=<dB>: for a cell on one board: a shop phone and our own at once, a chip apart, the shop phone so much stronger. */
#include "../../../common/umts/dch.c"	/* its rate matching, the other way round */
#include "board.h"
#include "umts_line.h"
#include "umts_tx.h"
#include "umts_rrc.h"
#include "wcdma_dl.h"

enum { BANK = 16000, LATE = 3 /* chips the phone is late */, CALL = 300, CALL_END = 550 /* frames */, STEP = 3 /* messages: one in so many 80 ms */, MESSAGES = TX_BANKS - TURNS_ANSWER / 1536 };
static struct wcdma_dl cell;
static struct wcdma_prach code;
static struct umts_burst burst;
static uint32_t bank[16384] __attribute__((aligned(16))), up[BANK + 16];

static uint64_t samples(uint64_t chip) { return (chip * 125 + 11) / 12; }
static void *room(size_t n) { return heap_caps_malloc(n, 0); }
static void expect(char kind, const uint8_t *b, unsigned size) { char line[2 * DCH_UP + 8]; sdr_console_write(line, (size_t)umts_line_hex(line, kind, b, size)); }

static const struct dch_cfg *cfg = &dch_up[DCH_CALL];
/* The call: the 1200 data bits (each repeated so often that there are 1200) and the format of frame f. */
static unsigned speech, signalling;
static uint8_t frames_before[DCH_UP];	/* packets: the last frame's block */
static uint8_t frame[32], block[20];
static unsigned data(unsigned f, uint8_t out[DCH_FRAME])
{
	static uint8_t x[DCH_TRCHS][2 * DCH_TTI];
	uint8_t y[DCH_FRAME + 100], z[DCH_FRAME];
	struct plan p;
	unsigned n = 0;
	if (cfg != dch_up) {
		uint8_t b[DCH_UP];
		if (speech && f > CALL) expect('d', frames_before, DCH_UP);
		speech = f + 1 < CALL_END && rand() % 4096 < 3000;		/* (the last one's would not be told) */
		for (int i = 0; i < DCH_UP; i++) b[i] = (uint8_t)(rand() >> 7);
		memcpy(frames_before, b, DCH_UP), memset(x[0], 0, sizeof(x[0])), (void)wcdma_encode(b, 8 * DCH_UP, 16, 2, x[0]);
	} else if (f % 2 == 0) {
		uint8_t b[DCH_TRCHS][20] = {0};
		speech = f / 2 % 16 == 15 ? 0 : f / 2 % 8 == 7 ? 1 : 2;
		for (int i = 0; i < 32; i++) frame[i] = (uint8_t)(rand() >> 7);
		const unsigned bits = speech == 2 ? 244 : 39;
		frame[0] = (uint8_t)((speech == 2 ? 7 : 8) << 3 | 4);
		for (unsigned k = bits; k < 248; k++) frame[1 + k / 8] &= (uint8_t)~(0x80 >> k % 8);
		for (unsigned i = 0, at = 0; i < 3 && speech; at += i ? 103 : 81, i++) {
			const unsigned size = i ? (unsigned)dch_up[0].t[i].bits[1] : speech == 2 ? 81 : 39;
			for (unsigned k = 0; k < size; k++) b[i][k / 8] |= (uint8_t)((frame[1 + (at + k) / 8] >> (7 - (at + k) % 8) & 1) << (7 - k % 8));
			memset(x[i], 0, sizeof(x[i])), (void)wcdma_encode(b[i], size, dch_up[0].t[i].crc, dch_up[0].t[i].rate, x[i]);
		}
	} else if (speech) expect('h', frame, speech == 2 ? 32 : 6);
	if (f % 4 == 0) {
		signalling = f / 4 % 5 == 1;
		for (int i = 0; i < 19; i++) block[i] = (uint8_t)(rand() >> 7);
		block[18] &= 0xf0, memset(x[3], 0, sizeof(x[3])), (void)wcdma_encode(block, 148, 16, 3, x[3]);
	} else if (f % 4 == 3 && signalling) expect('u', block, 19);
	const unsigned j = speech + (cfg == dch_up ? 3U : 2U) * signalling;
	ul_plan(cfg, j, &p);
	for (unsigned i = 0; i < DCH_TRCHS; i++) {
		const struct dch_trch *const t = &cfg->t[i];
		const unsigned col = column(t)[f % t->frames];
		const int minus = 2 * abs(p.dn[i]), plus = 2 * p.n[i];
		int e = p.dn[i] ? e_ini(p.n[i], p.dn[i], t->frames, col) : 1;
		for (unsigned m = 0; m < p.n[i]; m++) {
			const uint8_t v = x[i][m * t->frames + col];
			e -= minus;
			if (p.dn[i] < 0) { if (e <= 0) e += plus; else y[n++] = v; }
			else for (y[n++] = v; e <= 0; e += plus) y[n++] = v;
		}
	}
	for (unsigned k = 0; k < p.data; k++) z[k] = y[k % (p.data / 30U) * 30U + wcdma_col30[k / (p.data / 30U)]];
	for (unsigned k = 0; k < DCH_FRAME; k++) out[k] = p.data ? z[k * p.data / DCH_FRAME] : 2;
	return j;
}

/* The channel's DAC words from chip `from` of the call on. */
static void channel(uint64_t first, unsigned n, uint32_t *w)
{
	static const uint8_t pilot[15] = {0x1f, 0x19, 0x2d, 0x09, 0x2b, 0x1f, 0x0f, 0x0b, 0x1d, 0x3f, 0x2d, 0x3b, 0x0b, 0x39, 0x39};	/* 25.211 Table 3 */
	static uint8_t bits[DCH_FRAME];
	static uint32_t tfci;
	static uint64_t last = UINT64_MAX;
	for (unsigned s = 0; s < n; s++) {
		const uint64_t chip = (first + s) * 12 / 125;
		const unsigned f = (unsigned)(chip / WCDMA_FRAME), i = (unsigned)(chip % WCDMA_FRAME), slot = i / 2560, k = i % 2560 / 256;
		if (f != last) last = f, tfci = wcdma_tfci_word(data(CALL + f, bits));
		const unsigned c = k < 6 ? pilot[slot] >> k & 1U : k < 8 ? tfci >> (2 * slot + k - 6) & 1U : slot & 1U, b = bits[i / 32];
		const int d = b == 2 ? 0 : (b ^ (i >> 1 & 1U) ? -15 : 15), q = c ? -cfg->control : cfg->control, a = code.c1[i >> 5] >> (i & 31U) & 1U ? -9 : 9, wn = code.w[i >> 5] >> (i & 31U) & 1U ? -1 : 1;
		w[s] = esp_sdr_tx_word((int16_t)(a * (d - q * wn)), (int16_t)(a * (q + d * wn)));		/* (d + j q) a (1 + j w) */
	}
}

static void generator(void *arg)
{
	(void)arg;
	enum { START = 4000000 };
	static double work[WCDMA_WORK / sizeof(double)];
	int on = -1;
	if (wcdma_dl_init(&cell, UMTS_PSC, room, work)) exit(1);
	wcdma_sysinfo_init(&(struct wcdma_sysinfo_cell){.mcc = 999, .mnc = 70, .mnc_digits = 2, .lac = 1, .rac = 1, .cell_id = 1, .psc = UMTS_PSC, .barred = 1});
	wcdma_prach_code(&code, UMTS_UL_CODE);
	uint64_t burst_at = 0;
	for (uint32_t k = 0;; k++) {
		const uint32_t f = k / WCDMA_FRAME_BANKS;
		const uint64_t t = START + (uint64_t)k * BANK, zero = START - samples(384);		/* zero: frame 0's first chip */
		uint8_t bch[31];
		for (uint32_t g = k ? f + 1 : 0; k % WCDMA_FRAME_BANKS == 0 && g <= f + 1; g++) wcdma_bch_block(g & 4094U, bch), wcdma_frame_code(&cell.ring[g % WCDMA_RING], g, bch, NULL, NULL, 0, 0, NULL);
		if (k == 0) wcdma_dl_start(&cell, 0);
		wcdma_dl_bank(&cell, k, bank);
		wave_put(WAVE_DOWN, t, bank, WCDMA_PLAYED);
		/* The phone. A knock at a place of sub-channel 0 (frame 2 of 8, slot 13), but the first 0.8 s; its message is over 2.6 frames later. */
		const uint64_t call_from = zero + samples((uint64_t)CALL * WCDMA_FRAME + 1024 + LATE), call_to = call_from + samples((uint64_t)(CALL_END - CALL) * WCDMA_FRAME);
		if (k % (8 * WCDMA_FRAME_BANKS) == 0 && f >= 80 && f / 8 % STEP == 0 && (f + 8 < CALL || f > CALL_END + 30)) {
			uint8_t b[21];
			for (int i = 0; i < 21; i++) b[i] = (uint8_t)(rand() >> 7);
			umts_burst_init(&burst, &code, WCDMA_RACH_SIGNATURE, b, 0, 0);
			burst_at = zero + samples((uint64_t)f * WCDMA_FRAME + 2 * WCDMA_FRAME + 33280 + LATE), on = 0;
			expect('r', b, 21);
		}
		for (; on >= 0 && on < MESSAGES && burst_at + (uint64_t)on * BANK < t + BANK; on++)
			if (umts_burst_bank(&burst, (unsigned)on + TURNS_ANSWER / 1536, up)) wave_put(WAVE_UP, burst_at + (uint64_t)on * BANK, up, BANK);	/* the second knock and the message */
		if (t + BANK > call_from && t < call_to) {
			const uint64_t from = t > call_from ? t : call_from, to = t + BANK < call_to ? t + BANK : call_to;
			channel(from - call_from, (unsigned)(to - from), up);
			wave_put(WAVE_UP, from, up, (unsigned)(to - from));
		}
		sdr_sleep_us(400);
	}
}

/* Two phones that send in every period in which the cell answers. */
static void pair(void *arg)
{
	static struct umts_burst two[2];
	static uint32_t w[2][16400];
	const uint64_t zero = wave_begins(WAVE_DOWN) - samples(384);
	const float weak = powf(10, -(float)atof(getenv("PAIR")) / 20);
	(void)arg;
	wcdma_prach_code(&code, UMTS_UL_CODE);
	for (unsigned f = 16;; f += turns_answered(f + 18) ? 16 : 32) {
		for (int i = 0; i < 2; i++) {
			uint8_t b[21];
			for (int k = 0; k < 21; k++) b[k] = (uint8_t)(rand() >> 7);
			umts_burst_init(&two[i], &code, i ? TURNS_OWN : WCDMA_RACH_SIGNATURE, b, 0, i ? 0 : 600);
		}
		const uint64_t at = zero + samples((uint64_t)f * WCDMA_FRAME + TURNS_KNOCK + LATE);
		while (esp_timer_get_time() * 40 < (int64_t)at - 40000) sdr_sleep_us(200);
		for (unsigned k = 0; k < TX_BANKS; k++) {
			const bool on = umts_burst_bank(&two[0], k, w[0]);
			(void)umts_burst_bank(&two[1], k, w[1]);
			for (int s = 0; s < BANK && on; s++) {
				const uint32_t a = w[0][s], b = s < 10 ? 0 : w[1][s - 10];		/* (a chip later; its first is lost) */
				up[s] = esp_sdr_tx_word((int16_t)(((int32_t)(a << 22) >> 22) + lrintf(weak * (float)((int32_t)(b << 22) >> 22))), (int16_t)(((int32_t)(a << 12) >> 22) + lrintf(weak * (float)((int32_t)(b << 12) >> 22))));
			}
			if (on) wave_put(WAVE_UP, at + (uint64_t)k * BANK, up, BANK);
		}
	}
}

void app_main(void) { cfg += getenv("PACKETS") != NULL, xTaskCreatePinnedToCore(getenv("PAIR") ? pair : generator, "gen", 0, NULL, 1, NULL, 0); }
