/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nb_pie.S in the interpreter against nb_ref.c: every bank of some subframes, word for word, and whatever lies behind a bank stays. pie <nb_pie.S> */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nb_dl.h"
#define nb_sum(j) ref_sum(j)
#define nb_line(j) ref_line(j)
#include "nb_ref.c"
#undef nb_sum
#undef nb_line
#include "pie_emu.h"

static bool vector;
void nb_sum(const struct nb_sum *j) { if (vector) pie_emu_call("nb_sum", (uint32_t)j); else ref_sum(j); }
void nb_line(const struct nb_line *j) { if (vector) pie_emu_call("nb_line", (uint32_t)j); else ref_line(j); }

int main(int argc, char **argv)
{
	static struct nb_cell c = {.pci = 2, .mcc = 1, .mnc = 1};
	static struct nb_wave w;
	static uint32_t a[14400], b[14400] __attribute__((aligned(16)));
	struct nb_tone s[NB_SYMBOLS][NB_TONES];
	if (argc != 2 || pie_emu_load(argv[1])) return 2;
	nb_dl_init(&c), nb_wave_init();
	for (uint32_t n = 0; n < 12; n++) {
		nb_dl_subframe(&c, n, s);
		if (n == 11) for (int l = 0; l < NB_SYMBOLS; l++) for (int k = 0; k < NB_TONES; k++) s[l][k] = (struct nb_tone){1.3f, 0};	/* over the top */
		nb_wave_make(&w, s, 0.1 * n, 0.2);
		for (int k = 0; k < NB_WAVE_BANKS; k++) {
			memset(a, 0x55, sizeof(a)), memset(b, 0x55, sizeof(b));
			vector = false, nb_wave_bank(&w, k, a);
			vector = true, nb_wave_bank(&w, k, b);
			if (memcmp(a, b, sizeof(a))) return printf("FAIL subframe %u bank %d\n", n, k), 1;
			for (int i = NB_WAVE_COUNT(k) + 15; i < 14400; i++) if (b[i] != 0x55555555) return printf("FAIL: written behind bank %d\n", k), 1;
		}
	}
	printf("PASS the vector code\n");
	/* The holes for crystals from -30 to 30 ppm, also after two hours: never under the driver's 84 cycles, and each bank within a cycle of its time. */
	for (int ppb = -30000; ppb <= 30000; ppb++) {
		const int64_t step = 240000LL * ppb;
		for (uint32_t k = 0; k < 21600000; k += k == 300 ? 21599400 : 1) {
			const int hole = 6 * NB_WAVE_SEAM + (int)(nb_wave_drift(k + 1, step) - nb_wave_drift(k, step));
			const double off = (double)nb_wave_drift(k, step) - k * 80000e-9 * ppb;
			if (hole < 84 || hole > 96 || off < -1 || off > 1) return printf("FAIL the crystal: %d ppb, bank %u: a hole of %d cycles, %.1f off\n", ppb, k, hole, off), 1;
		}
	}
	return printf("PASS the holes for crystals from -30 to 30 ppm\n"), 0;
}
