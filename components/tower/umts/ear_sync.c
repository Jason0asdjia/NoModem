/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See ear.h: the cell's downlink pilot, for the ear's own clock (25.213 5.2.2, 25.211 5.3.3.1). */
#include "ear.h"

#include <math.h>

enum { WORDS = 4296, CHIPS = 1024 };
static const float TAU = 6.2831853f, CHIP_S = 1.0f / 3.84e6f;

/* A receive word (Q in bits 9:0, I in 19:10, the rest is not the sample's) as I x 65536 + Q. */
static inline int32_t pk(uint32_t w) { return ((int32_t)(w << 12) >> 22) * 65536 + ((int32_t)(w << 22) >> 22); }

/* The chip sums of a piece, half a chip apart: e[k] is the chip that begins k half-chips after sample t (a fraction). A half-chip is two samples, or
 * three when its end lies beyond them (25/12 samples each). */
static void front(const uint32_t *w, double t, int n, int32_t *e)
{
	const double first = ceil(t);
	const int32_t step = (int32_t)lrint(25.0 / 12.0 * 16777216.0);
	int32_t u = (int32_t)lrint((t - first) * 16777216.0), si = 0, sq = 0, prev = 0;

	for (int k = 0; k < 4096; k++) si += (int32_t)(w[k] << 12) >> 22, sq += (int32_t)(w[k] << 22) >> 22;
	const int32_t dc = ((si / 256 + 8) >> 4) * 65536 + ((sq / 256 + 8) >> 4);
	w += (long)first;
	for (int k = -1; k < n; k++) {
		int32_t h = pk(w[0]) + pk(w[1]) - 2 * dc;

		w += 2, u += step - (2 << 24);
		if (u > 0) h += pk(*w++) - dc, u -= 1 << 24;
		if (k >= 0) e[k] = prev + h;
		prev = h;
	}
}

/* CHIPS chips from sample t of the capture = chip `first` of a slot, against slot `slot` of the cell's code (-1: all 15, the best is taken): z: the
 * pilot in 8 sums of 128 chips. */
static int pilot(const uint32_t *zi, const uint32_t *zq, ear_copy_fn *copy, const void *cap, double t, int slot, unsigned first, struct ear_work *wk, float z[8][2], float *ratio)
{
	const long from = (long)floor(t) - 8;
	int best = slot;
	float top = 0, second = 0;

	copy(cap, (uint32_t)from, WORDS, wk->w);
	front(wk->w, t - (double)from, 2 * CHIPS, wk->e);
	for (int j = slot < 0 ? 0 : slot; j < (slot < 0 ? 15 : slot + 1); j++) {
		float v[8][2], p = 0;

		for (unsigned m = 0; m < 8; m++) {
			int32_t re = 0, im = 0;

			for (unsigned k = 128U * m; k < 128U * m + 128U; k++) {     /* chip times the conjugate code */
				const unsigned c = (unsigned)j * WCDMA_SLOT + first + k;
				const int32_t q = (int16_t)wk->e[2 * k], i = (wk->e[2 * k] - q) >> 16;
				const int32_t a = zi[c >> 5] >> (c & 31U) & 1U ? -1 : 1, b = zq[c >> 5] >> (c & 31U) & 1U ? -1 : 1;

				re += a * i + b * q, im += a * q - b * i;
			}
			v[m][0] = (float)re, v[m][1] = (float)im;
		}
		for (int m = 0; m < 8; m += 2) {        /* by power over 256 chips */
			const float re = v[m][0] + v[m + 1][0], im = v[m][1] + v[m + 1][1];

			p += re * re + im * im;
		}
		if (p > top) {
			second = top, top = p, best = j;
			for (int m = 0; m < 8; m++) z[m][0] = v[m][0], z[m][1] = v[m][1];
		} else if (p > second) second = p;
	}
	if (ratio) *ratio = top / (second + 1e-9f);
	return best;
}

/* The turn (xr, xi) seen over `chips` chips says the offset modulo 3.84 MHz / chips: the multiple nearest to hz is taken. */
static float refine(float hz, float xr, float xi, float chips)
{
	const float span = chips * CHIP_S;

	return hz + remainderf(atan2f(xi, xr) - TAU * hz * span, TAU) / (TAU * span);
}

/* The sum of z[from .. from + n) with the offset hz taken out, relative to piece `from`. */
static void sum(float z[8][2], int from, int n, float hz, float out[2])
{
	out[0] = out[1] = 0;
	for (int m = 0; m < n; m++) {
		const float a = -TAU * hz * 128.0f * CHIP_S * (float)m, c = cosf(a), d = sinf(a);

		out[0] += z[from + m][0] * c - z[from + m][1] * d, out[1] += z[from + m][0] * d + z[from + m][1] * c;
	}
}

bool ear_sync_find(const uint32_t *zi, const uint32_t *zq, ear_copy_fn *copy, const void *cap, uint32_t samples, int64_t t_slot, float hz, struct ear_work *wk, struct ear_cell *out)
{
	const double chip = 25.0 / 6.0, slot = 2560.0 * chip;
	double ta = (double)t_slot / 12.0;
	float z[3][8][2], xr, xi, a[2], b[2];

	ta -= slot * floor((ta - 48.0) / slot);                 /* the first slot that begins 48 samples in or later */
	if (ta + 2.0 * slot + WORDS > (double)samples) return false;
	out->slot = pilot(zi, zq, copy, cap, ta, -1, 0, wk, z[0], &out->ratio);
	pilot(zi, zq, copy, cap, ta + 1024.0 * chip, out->slot, 1024, wk, z[1], NULL);
	pilot(zi, zq, copy, cap, ta + 2.0 * slot, (out->slot + 2) % 15, 0, wk, z[2], NULL);
	out->t = ta;

	/* The pilot's turn over 128 chips (the slot search's figure says which 30 kHz), over 512, between the two
	 * pieces of the first slot (1024), and over the two slots (5120 chips, 1.33 ms): each step some times finer. */
	for (int lag = 1; lag <= 4; lag *= 4) {
		xr = xi = 0;
		for (int p = 0; p < 3; p++)
			for (int m = 0; m + lag < 8; m++)
				xr += z[p][m + lag][0] * z[p][m][0] + z[p][m + lag][1] * z[p][m][1], xi += z[p][m + lag][1] * z[p][m][0] - z[p][m + lag][0] * z[p][m][1];
		hz = refine(hz, xr, xi, 128.0f * (float)lag);
	}
	sum(z[0], 0, 8, hz, a), sum(z[1], 0, 8, hz, b);
	hz = refine(hz, b[0] * a[0] + b[1] * a[1], b[1] * a[0] - b[0] * a[1], 1024.0f);
	sum(z[0], 0, 8, hz, a), sum(z[2], 0, 8, hz, b);
	out->hz = refine(hz, b[0] * a[0] + b[1] * a[1], b[1] * a[0] - b[0] * a[1], 5120.0f);
	return true;
}
