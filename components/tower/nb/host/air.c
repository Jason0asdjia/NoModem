/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The cell's DAC words, subframe by subframe, as a receiver at 1.92 MS/s gets them. air <file> <ms> <PCI> <offset in Hz> <noise under a tone, dB>;
 * the holes in the stream are silent. Prints the messages, and the largest word. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nb_dl.h"

enum { SF = 40000, REACH = 80, OUT = 1920 };

static float gauss(void) { return sqrtf(-2 * logf(((float)rand() + 1) / ((float)RAND_MAX + 2))) * cosf(6.2831853f * (float)rand() / (float)RAND_MAX); }

int main(int argc, char **argv)
{
	if (argc < 6) return 2;
	static struct nb_cell c = {.mcc = 1, .mnc = 1, .tac = 0x1234, .id = 0x1a2b301, .nrs_dbm = -9};
	static float x[2][SF + 2 * REACH], taps[125][2 * REACH];
	static uint32_t word[3][15000] __attribute__((aligned(16)));
	static struct nb_wave w;
	struct nb_tone s[NB_SYMBOLS][NB_TONES];
	FILE *f = fopen(argv[1], "wb");
	const int ms = atoi(argv[2]);
	const double hz = atof(argv[4]), noise = 42 * pow(10, atof(argv[5]) / 20) * sqrt(128 / 2.0);
	int top = 0;
	double phase = 0;
	const double turns = argc > 6 ? atof(argv[6]) * 1e-3 : 0;	/* the synthesizer is so many Hz too low: `hz` with it is what remains */
	c.pci = (uint16_t)atoi(argv[3]);
	nb_dl_init(&c), nb_wave_init();
	for (int p = 0; p < 125; p++)		/* output m lies at 125 m / 6: its fraction p / 6 */
		for (int i = 0; i < 2 * REACH; i++) {
			const double t = i - REACH - p / 6.0 + 1, v = t / REACH, a = M_PI * t * 1.6 / 40;	/* cut off at 0.8 MHz */
			taps[p][i] = fabs(v) < 1 ? (float)((fabs(t) < 1e-9 ? 1 : sin(a) / a) * 1.6 / 40 * (0.5 + 0.5 * cos(M_PI * v))) : 0;
		}
	uint8_t b[26];
	memset(b, 0, sizeof(b)), printf("mib %d ", nb_mib(&c, 0, b));
	for (int i = 0; i < 5; i++) printf("%02x", b[i]);
	memset(b, 0, sizeof(b)), printf("\nsib1 %d ", nb_sib1(&c, 0, b));
	for (int i = 0; i < NB_SIB1_BITS / 8; i++) printf("%02x", b[i]);
	memset(b, 0, sizeof(b)), printf("\nsib2 %d ", nb_sib2(&c, b));
	for (int i = 0; i < NB_SI_BITS / 8; i++) printf("%02x", b[i]);
	for (int n = 0; n < ms; n++) {
		for (int i = 0; i < 2; i++) memmove(x[i], x[i] + SF, 2 * REACH * sizeof(float)), memset(x[i] + 2 * REACH, 0, SF * sizeof(float));
		const bool open = nb_dl_subframe(&c, (uint32_t)n, s);
		static uint8_t dci[NB_DCI_CODED], block[3 * (328 + 24)];
		static int at = -1, to;		/* now and then a grant for device 0x1234 and its block of 328 bits in two subframes, whose bytes count from the subframe's number on */
		if (open && n % 40 >= 32 && at < 0 && nb_dl_free((uint32_t)n + 5) && nb_dl_free((uint32_t)n + 6)) {	/* (srsRAN does not know which subframes the system information takes) */
			uint8_t b[41] = {0};
			struct nb_pen p = {b, 0};
			nb_put(&p, 2, 2), nb_put(&p, 0, 3), nb_put(&p, 1, 3), nb_put(&p, 10, 4), nb_put(&p, 0, 4), nb_put(&p, 1, 1), nb_put(&p, 3, 4), nb_put(&p, 0, 2);
			nb_dl_dci(b, NB_DCI_BITS, 0x1234, dci), nb_dl_send(&c, s, dci, NB_DCI_CODED, 0, (uint32_t)n, 0);
			at = n + 5, to = n + 6;
			for (int i = 0; i < 41; i++) b[i] = (uint8_t)(at + i);
			nb_dl_block(b, 328, block);
		} else if (n == at || n == to) {
			nb_dl_send(&c, s, block, sizeof(block), n == to, (uint32_t)at, 0x1234);
			if (n == to) at = -1;
		}
		nb_wave_make(&w, s, phase, turns), phase += turns, phase -= floor(phase);
		for (int k = 0; k < NB_WAVE_BANKS; k++) {
			nb_wave_bank(&w, k, word[k]);
			for (int i = 0; i < NB_WAVE_COUNT(k); i++) {
				const int32_t v = (int32_t)word[k][i], at = 2 * REACH + nb_wave_from[k] + NB_WAVE_SEAM + i;
				const int re = (v << 22) >> 22, im = (v << 12) >> 22;
				x[0][at] = (float)re, x[1][at] = (float)im;
				if (abs(re) > top) top = abs(re);
				if (abs(im) > top) top = abs(im);
			}
		}
		float o[2 * OUT];
		for (int m = 0; m < OUT; m++) {	/* everything 2 us late */
			const int at = 125 * m / 6;
			double re = 0, im = 0, a = 2 * M_PI * hz * (n * 1e-3 + m / 1.92e6);
			for (int i = 0; i < 2 * REACH; i++) re += (double)(taps[125 * m % 6][i] * x[0][at + i]), im += (double)(taps[125 * m % 6][i] * x[1][at + i]);
			o[2 * m] = (float)((re * cos(a) - im * sin(a) + noise * (double)gauss()) / 500), o[2 * m + 1] = (float)((re * sin(a) + im * cos(a) + noise * (double)gauss()) / 500);
		}
		fwrite(o, sizeof(o), 1, f);
	}
	printf("\ntop %d\n", top);
	return fclose(f);
}
