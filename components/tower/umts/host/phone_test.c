/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* How the phone reads a cell: the system information and the common channel of ours, as its sender makes them; and of another one (phone_test.py | phone_test). */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "umts_fach.h"
#include "wcdma.h"
#include "wcdma_dl.h"

void wcdma20_run_plain(struct wcdma_job *j) { (void)j; }	/* (no signal is made here) */
void wcdma20_run_sch(struct wcdma_job *j) { (void)j; }
static int wrong;
#define IS(what, is) do { if (!(is)) wrong++, printf("  WRONG: %s\n", what); } while (0)
static uint8_t work[WCDMA_WORK_BYTES], want[8][61], came_from[8];
static unsigned wanted, came, blocks;
static void put(uint8_t *bit, int *at, unsigned v, int n) { while (n--) bit[(*at)++] = v >> n & 1; }
static void out(void *context, unsigned channel, const uint8_t *b, unsigned bits, bool good)
{
	(void)context, blocks++;
	came += good && came < wanted && came_from[came] == channel && !memcmp(want[came], b, bits / 8);
}
/* bit: a frame's, 2: not sent; noise on top */
static void listen(struct umts_fach *f, unsigned frame, const uint8_t *bit, unsigned n)
{
	int8_t soft[WCDMA_S_BITS];
	for (unsigned k = 0; k < n; k++) soft[k] = (int8_t)((bit[k] == 2 ? 0 : bit[k] ? -32 : 32) + rand() % 41 - 20);
	umts_fach_frame(f, soft, frame, work, out, NULL);
}

static void ours(uint8_t big)
{
	static struct umts_si s;
	static struct umts_fach f;
	struct umts_sccpch c;
	memset(&s, 0, sizeof(s));
	wcdma_sysinfo_init(&(struct wcdma_sysinfo_cell){.mcc = 999, .mnc = 70, .mnc_digits = 2, .lac = 0x1234, .rac = 7, .cell_id = 1, .psc = 173, .pilot_dbm = UMTS_TURNS ? 34 : 40, .big = big, .turn = 3});
	for (unsigned sfn = 0; sfn < 32; sfn += 2) {
		uint8_t b[31], bit[246];
		wcdma_bch_block(sfn, b);
		for (int i = 0; i < 246; i++) bit[i] = b[i / 8] >> (7 - i % 8) & 1;
		(void)umts_si_block(&s, bit);
	}
	const struct umts_rach *const r = &s.rach;
	IS("our cell: network, area, classes", umts_si_ready(&s) && s.mcc == 999 && s.mnc == 70 && s.mnc_digits == 2 && s.area[0] == 0x12 && s.area[1] == 0x34 && s.routing == 7 && !s.barred && s.closed == 1U << 10 && s.persistence == 1);
	IS("our cell: access", r->signatures == 1U << WCDMA_RACH_SIGNATURE && r->places == 1U << WCDMA_RACH_SUBCHANNEL && r->aich == WCDMA_CODE_AICH && r->late == WCDMA_AICH_TIMING && r->aich_db == -6 && r->tries == 32 && !r->word &&
	   r->c.sf == 64 && r->c.tfcs == 1 + big && r->c.t[0].bits[0] == 168 && (!big || r->c.t[0].bits[r->c.tfc[1][0]] == 360) && (big < 2 || (r->c.t[0].bits[r->c.tfc[2][0]] == 488 && r->gain[2][0] == 7)) && r->c.t[0].frames == 2 && r->gain[0][0] == 11 && r->gain[0][1] == 15);
	IS("our cell: S-CCPCH", !umts_si_sccpch(&s, true, 5, &c) && c.log2sf == 6 && c.code == WCDMA_CODE_SCCPCH && c.pch && c.trchs == 2 && c.tfcs == 4 + big && c.flexible && !c.offset);
	umts_fach_plan(&f, &c);
	blocks = 0;
	for (unsigned frame = 0; frame < 40; frame++) {
		static struct wcdma_frame fr;
		uint8_t bch[31] = {0}, bit[WCDMA_S_BITS];
		const bool pch = frame & 1, fach = frame & 2, long_ = big && fach && !pch;
		const int bits = !long_ ? 168 : big == 2 && frame & 4 ? 488 : 360;
		wanted = came = 0;
		if (pch) came_from[wanted++] = 0;
		if (fach) came_from[wanted++] = 1;
		for (unsigned i = 0; i < wanted; i++) for (int k = 0; k < 61; k++) want[i][k] = (uint8_t)(rand() >> 7);
		wcdma_frame_code(&fr, frame, bch, pch ? want[0] : NULL, fach ? want[pch] : NULL, bits, 0, NULL);
		for (unsigned k = 0; k < WCDMA_S_BITS; k++) bit[k] = fr.on ? fr.sccpch[k / 8] >> (k & 7) & 1 : 2;
		listen(&f, frame, bit, WCDMA_S_BITS);
		IS("our cell: a block", came == wanted);
	}
	printf("  our cell%s: read, %u blocks\n", big == 2 ? " with blocks of 360 and 488 bits" : big ? " with those of 360" : "", blocks);
}

int main(void)
{
	static struct umts_si s;
	static struct umts_fach f[3];
	static char line[4000];
	struct umts_sccpch c;
	ours(0), ours(1), ours(2);

	/* The other one's type 5, cut into segments of 222 bits */
	static char hex[1000];
	unsigned bits;
	if (scanf("sib5 %u %999s ", &bits, hex) != 2) return 1;
	const unsigned segments = (bits + 221) / 222;
	s.have = 0x17, s.tag = 1;
	for (unsigned k = 0; k < segments; k++) {
		uint8_t bit[246 + 32] = {0};
		int at = 11;
		put(bit, &at, k == 0 ? 1 : k < segments - 1 ? 2 : 10, 4), put(bit, &at, 5, 5), put(bit, &at, k ? k - 1 : segments - 1, 4);
		for (unsigned i = 222 * k; i < 222 * k + 222; i++) {
			const char h = i < bits ? hex[i / 4] : '0';
			bit[at++] = (uint8_t)((h <= '9' ? h - '0' : h - 'a' + 10) >> (3 - i % 4) & 1);
		}
		IS("another cell: segments", umts_si_block(&s, bit) == (k == segments - 1));
	}
	const struct umts_rach *const r = &s.rach;
	/* The second access channel: signatures 4 to 7 and 12 to 15, of these the 5th to the 7th for us; places 1, 3, .., of these every fourth from 1 on */
	IS("another cell: access", umts_si_ready(&s) && r->signatures == 0x7000 && r->places == 0x082 && r->word == 3 && r->aich == 6 && !r->late && r->aich_db == -7 && r->tries == 20 && r->c.sf == 128 && r->c.tfcs == 2 &&
	   r->c.t[0].bits[1] == 360 && r->gain[0][0] == 10 && r->gain[1][0] == 11);
	IS("another cell: the first paging channel", !umts_si_sccpch(&s, true, 4, &c) && c.log2sf == 7 && c.code == 5 && c.offset == 30 && c.trchs == 1 && c.tfcs == 2 && c.tfci == 2);
	IS("another cell: the second one", !umts_si_sccpch(&s, true, 5, &c) && c.log2sf == 8 && c.code == 9 && c.pilot == 8 && !c.flexible && c.trchs == 2);
	IS("another cell: spreading factor 32", umts_si_sccpch(&s, false, 5, &c) == -ENOTSUP);
	for (unsigned i = 0; i < 2; i++) {
		IS("another cell: a FACH", !umts_si_sccpch(&s, false, i, &c));
		umts_fach_plan(&f[i], &c);
	}
	/* and one that is in no cell: the turbo code repeated and punctured */
	c = (struct umts_sccpch){.log2sf = 6, .tfci = 8, .flexible = true, .trchs = 2, .tfcs = 4, .tfc = {{0, 0}, {1, 0}, {0, 1}, {1, 1}},
		.t = {{.frames = 1, .crc = 16, .tfs = 2, .rm = 130, .tf = {{360, 0}, {360, 1}}}, {.frames = 1, .crc = 16, .tfs = 2, .rm = 200, .tf = {{168, 0}, {168, 2}}}}};
	umts_fach_plan(&f[2], &c);
	blocks = 0;
	while (fgets(line, sizeof(line), stdin)) {
		static uint8_t bit[WCDMA_S_BITS];
		unsigned which, frame, tfci;
		int used;
		if (sscanf(line, "frame %u %u %u %n", &which, &frame, &tfci, &used) != 3) return 1;
		char *p = strtok(line + used, " \n");
		const unsigned n = (unsigned)strlen(p), slot = n / 15, own = f[which - 1].c.tfci;
		const uint32_t word = wcdma_tfci_word(tfci);
		for (unsigned k = 0; k < n; k++) bit[k] = p[k] == 'T' ? word >> ((k / slot * own + k % slot) & 31) & 1 : p[k] == '0' ? 0 : p[k] == '1' ? 1 : 2;
		for (wanted = came = 0; (p = strtok(NULL, " \n")); wanted++) {
			came_from[wanted] = (uint8_t)atoi(p), p = strtok(NULL, " \n");
			for (unsigned k = 0; p[2 * k]; k++) { unsigned v; sscanf(p + 2 * k, "%2x", &v), want[wanted][k] = (uint8_t)v; }
		}
		listen(&f[which - 1], frame, bit, n);
		IS("another cell: a frame", came == wanted);
	}
	printf("  another cell: read, %u blocks\n", blocks);
	return wrong != 0;
}
