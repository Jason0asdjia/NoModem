/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See nb_dl.h. The twelve tones are summed at 2.5 MS/s, a bank at a time, and joined by straight lines at the DAC's 40 MS/s (the error: -58 dB).
 * A symbol begins where a bank does or on a step of 16 samples; the tones' phases are turned to fit. The end of every symbol is
 * whole; the next one's cyclic prefix gives up to 0.4 us for it. */
#include <math.h>

#include "nb_dl.h"

#define TAU 6.28318530717958647692
enum { STEP = 16, BLOCKS = 23 /* of 8 steps: a symbol of 138 / 1.92 us */, SIZE = 42 * 64 /* a tone: 12 of them in phase are 504 DAC steps, in 1/64 */ };

/* A subframe is 1920 samples at 1.92 MS/s: symbols of 137, the first of a slot 138. The holes: before symbols 0, 5 and 10. */
static const uint8_t first[NB_WAVE_BANKS + 1] = {0, 5, 10, NB_SYMBOLS};
const uint16_t nb_wave_from[NB_WAVE_BANKS + 1] = {0, 14292, 28584, 40000};
static int start(int l) { return 137 * l + (l > 0) + (l > 7); }

static int16_t table[BLOCKS + 1 /* read ahead */][12][8] __attribute__((aligned(16)));	/* cos, sin of the tones 7.5, 22.5 ... 82.5 kHz */
static const int16_t half[8] __attribute__((aligned(16))) = {32, 32, 32, 32, 32, 32, 32, 32};
static const int16_t ramp[24] __attribute__((aligned(16))) = {0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 1, 1, 1, 1, 1, 1, 1, 1};
static struct nb_tone turn[NB_SYMBOLS][NB_TONES];
static uint16_t steps[NB_SYMBOLS + 1];				/* a symbol's first step in its bank */

void nb_wave_init(void)
{
	for (int n = 0; n < 8 * BLOCKS; n++)
		for (int t = 0; t < 6; t++) {
			const double a = TAU * (t + 0.5) * 15e3 * n / 2.5e6;
			table[n / 8][2 * t][n % 8] = (int16_t)lrint(32767 * cos(a));
			table[n / 8][2 * t + 1][n % 8] = (int16_t)lrint(32767 * sin(a));
		}
	for (int b = 0; b < NB_WAVE_BANKS; b++)
		for (int l = first[b]; l < first[b + 1]; l++) {
			const double lo = nb_wave_from[b] + NB_WAVE_SEAM;
			steps[l] = l == first[b] ? 0 : (uint16_t)ceil((start(l) * 125 / 6.0 - lo) / STEP);
			const double t = (lo + STEP * steps[l]) / 40e6 - (start(l) + 9 + (l % 7 == 0)) / 1.92e6;
			for (int k = 0; k < NB_TONES; k++) {
				const double a = TAU * (k - 5.5) * 15e3 * t;
				turn[l][k] = (struct nb_tone){(float)(SIZE * cos(a)), (float)(SIZE * sin(a))};
			}
		}
}

void nb_wave_make(struct nb_wave *w, struct nb_tone s[NB_SYMBOLS][NB_TONES], double phase, double turns)
{
	for (int l = 0; l < NB_SYMBOLS; l++) {
		const double at = TAU * (phase + turns * (start(l) + 73) / 1920);	/* the symbol's middle: within it the phase stands */
		const struct nb_tone z = {cosf((float)at), sinf((float)at)};
		for (int t = 0; t < 6; t++) {
			struct nb_tone a[2];
			for (int k = 0; k < 2; k++) {	/* the tone above the middle and the one below */
				const struct nb_tone v = s[l][k ? 5 - t : 6 + t], x = {v.re * z.re - v.im * z.im, v.re * z.im + v.im * z.re}, y = turn[l][k ? 5 - t : 6 + t];
				a[k] = (struct nb_tone){x.re * y.re - x.im * y.im, x.re * y.im + x.im * y.re};
			}
			w->f[l][0][2 * t] = (int16_t)lrintf(a[0].re + a[1].re);
			w->f[l][0][2 * t + 1] = (int16_t)lrintf(a[1].im - a[0].im);
			w->f[l][1][2 * t] = (int16_t)lrintf(a[0].im + a[1].im);
			w->f[l][1][2 * t + 1] = (int16_t)lrintf(a[0].re - a[1].re);
		}
	}
}

void nb_wave_bank(const struct nb_wave *w, int b, uint32_t *to)
{
	static int16_t x[2][8 * BLOCKS] __attribute__((aligned(16)));
	for (int l = first[b]; l < first[b + 1]; l++) {
		const int end = l + 1 < first[b + 1] ? steps[l + 1] : (NB_WAVE_COUNT(b) + STEP - 1) / STEP, n = end - steps[l];
		for (int i = 0; i < 2; i++) nb_sum(&(struct nb_sum){x[i], w->f[l][i], table[0][0], (uint32_t)n / 8 + 1, half});
		nb_line(&(struct nb_line){x[0], x[1], to + STEP * steps[l], (uint32_t)n, ramp});
	}
}
