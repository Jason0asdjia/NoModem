/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See ear.h: the knock's detector (25.213 4.3.3). */
#include "ear.h"

#include <math.h>
#include <string.h>

void ear_code_init(struct ear_code *c, unsigned n)
{
	wcdma_prach_code(&c->p, n);
	for (unsigned i = 0; i < EAR_SEGS * EAR_SEG; i++) c->pre[i / EAR_SEG][i & 15U][i % EAR_SEG >> 4] = (int16_t)-(int)(c->p.c1[i >> 5] >> (i & 31U) & 1U);
}

/* One piece of 512 chips at one timing: e[0], e[2], .. are its chips. m: the code as 0 or -1, [chip mod 16][32].
 * Out: the piece against each of the 16 signatures. A preamble's chip k is code x signature x j^k (and a turn of
 * 45 degrees that changes nothing here), and 16 divides by 4: so the chips are added per k mod 16 with the code's
 * sign only, each sum is turned by (-j)^(k mod 16), and a 16-point Hadamard transform gives the signatures. */
static WCDMA_HOT void piece(const int32_t *e, const int16_t *m, int32_t z[16][2])
{
	for (int b = 0; b < 16; b++, e += 2) {
		const int32_t *p = e;
		int32_t si = 0, sq = 0;

		for (int q = 0; q < 4; q++) {           /* 8 packed chips: the halves stay within 16 bits */
			int32_t a = 0;

			for (int i = 0; i < 8; i++, p += 32) {
				const int32_t x = *m++;

				a += (*p ^ x) - x;
			}
			const int32_t lo = (int16_t)a;

			sq += lo, si += (a - lo) >> 16;
		}
		switch (b & 3) {
		case 0: z[b][0] = si, z[b][1] = sq; break;
		case 1: z[b][0] = sq, z[b][1] = -si; break;
		case 2: z[b][0] = -si, z[b][1] = -sq; break;
		default: z[b][0] = -sq, z[b][1] = si; break;
		}
	}
	for (int h = 1; h < 16; h <<= 1)            /* 25.213 Table 3 is the Hadamard matrix in its natural order */
		for (int i = 0; i < 16; i += 2 * h)
			for (int k = i; k < i + h; k++)
				for (int q = 0; q < 2; q++) {
					const int32_t a = z[k][q], b = z[k + h][q];

					z[k][q] = a + b, z[k + h][q] = a - b;
				}
}

WCDMA_HOT void ear_prach(const struct ear_code *c, const int32_t *e, int count, struct ear_hit *hit, int own, struct ear_hit *mine)
{
	*hit = (struct ear_hit){.sig = -1};
	if (mine) *mine = *hit;
	for (int h = 0; h < count; h++) {
		int32_t z[EAR_SEGS][16][2];
		float pw[16] = {0}, noise = 0, best = 0;
		int g, sig = 0;

		for (g = 0; g < EAR_SEGS; g++) {
			piece(e + h + 2 * EAR_SEG * g, c->pre[g][0], z[g]);
			for (int s = 0; s < 16; s++) pw[s] += (float)z[g][s][0] * (float)z[g][s][0] + (float)z[g][s][1] * (float)z[g][s][1];
			if (!(g & 1)) continue;
			noise = 1e-9f, best = 0;
			for (int s = 0; s < 8; s++) {
				noise += pw[s + 8] / 8.0f;
				if (pw[s] > best) best = pw[s], sig = s;
			}
			if (best < 3.0f * noise) break;         /* given up after two pieces: no signature has three times the noise */
		}
		if (g < EAR_SEGS) continue;
		for (struct ear_hit *t = hit; t; t = t == hit ? mine : NULL) {      /* the strongest of all; of the own signature */
			if (t == mine) sig = own, best = pw[own];
			if (best <= t->ratio * noise) continue;

			float xr = 0, xi = 0;           /* the turn from piece to piece is the carrier offset */

			for (g = 1; g < EAR_SEGS; g++) {
				const float ar = (float)z[g][sig][0], ai = (float)z[g][sig][1], br = (float)z[g - 1][sig][0], bi = (float)z[g - 1][sig][1];

				xr += ar * br + ai * bi, xi += ai * br - ar * bi;
			}
			*t = (struct ear_hit){sig, h, best / noise, atan2f(xi, xr) * (3.84e6f / EAR_SEG / 6.2831853f)};
		}
	}
}
