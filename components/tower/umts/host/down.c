/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Frames of the packets' dedicated channel (dch.c), as DAC words of the whole downlink (wcdma_dl.c and its vector code), for a reader outside: down.py.
 *   down <frames> <words' file>    what is in each frame goes to the console */
#include "board.h"
#include "umts_rrc.h"
#include "wcdma_dl.h"

static struct wcdma_dl cell;
static uint32_t bank[16384] __attribute__((aligned(16)));
static void *room(size_t n) { return heap_caps_malloc(n, 0); }
static void hex(const uint8_t *b, unsigned n) { printf(" "); while (n--) printf("%02x", *b++); }

void app_main(void) { }
int main(int argc, char **argv)
{
	static double work[WCDMA_WORK / sizeof(double)];
	static uint8_t tti[4 * 600];
	const struct dch_cfg *const c = &dch_down[DCH_PACKETS];
	const unsigned frames = (unsigned)atoi(argv[1]), most = DCH_BLOCKS;
	struct dch_dl plan;
	bool signals = false;
	const unsigned each = c->t[DCH_SIGNALLING].frames;
	FILE *const out = fopen(argv[2], "wb");
	if (argc != 3 || !out || wcdma_dl_init(&cell, UMTS_PSC, room, work)) return 1;
	wcdma_sysinfo_init(&(struct wcdma_sysinfo_cell){.mcc = 999, .mnc = 70, .mnc_digits = 2, .lac = 1, .rac = 1, .cell_id = 1, .psc = UMTS_PSC});
	dch_dl_plan(&plan, c);
	if (plan.h[DCH_SIGNALLING] > (UMTS_TURNS ? 752 : 600)) return fprintf(stderr, "umts_cell.c's dd.tti is too short: %u bits a frame\n", plan.h[DCH_SIGNALLING]), 1;
	for (unsigned f = 0; f <= frames + 1; f++) {
		uint8_t bch[31], held[19], blocks[DCH_BLOCKS * (DCH_DOWN + 2)], fach[21];
		const uint8_t *part[DCH_TRCHS] = {NULL};
		const unsigned n = f < most + 2 ? (f + most) % (most + 1) : (unsigned)rand() % (most + 1), tpc = (unsigned)rand() & 0x7fff;
		for (unsigned i = 0; i < sizeof(blocks); i++) blocks[i] = (uint8_t)(rand() >> 7);
		for (unsigned i = 0; i < sizeof(fach); i++) fach[i] = (uint8_t)(rand() >> 7);
		printf("%u %u %04x", f, n + (f % each ? signals : (signals = f / each % 3 != 2)) * (most + 1), tpc);
		if (f % each == 0) {
			for (int i = 0; i < 19; i++) held[i] = (uint8_t)(rand() >> 7);
			held[18] &= 0xf0, dch_dl_tti(&plan, DCH_SIGNALLING, signals, held, tti);
		}
		hex(held, 19);
		for (unsigned i = 0; i < n; i++) hex(blocks + i * (DCH_DOWN + 2), DCH_DOWN);
		printf("\n");
		part[DCH_SIGNALLING] = tti + f % each * plan.h[DCH_SIGNALLING];
		struct wcdma_frame *const fr = &cell.ring[f % WCDMA_RING];
		dch_dl_frame(&plan, part, n + signals * (most + 1), tpc, cell.dpch[f % 4]);
		if (n) dch_dl_turbo(&plan, blocks, n, cell.dpch[f % 4]);
		wcdma_bch_block(f & 4094U, bch), wcdma_frame_code(fr, f, bch, NULL, fach, 168, 0, c);
		if (f == 0) wcdma_dl_start(&cell, 0);
		for (unsigned b = 0; f && b < WCDMA_FRAME_BANKS; b++) memset(bank, 0, sizeof(bank)), wcdma_dl_bank(&cell, (f - 1) * WCDMA_FRAME_BANKS + b, bank), fwrite(bank, 4, 16000, out);
	}
	return fclose(out);
}
