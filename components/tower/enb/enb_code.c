/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See enb_code.h. The inverse of the decoders in common/lte_phy/dl_rar.c. */
#include "enb_code.h"

#include <string.h>

uint32_t enb_crc(const uint8_t *bits, int n, int length, uint32_t poly)
{
	uint32_t crc = 0;
	for (int i = 0; i < n; i++) crc = crc << 1 ^ (((crc >> (length - 1)) ^ bits[i]) & 1U ? poly : 0);
	return crc & ((1U << length) - 1U);
}

/* K = 7, rate 1/3: 0133, 0171, 0165; the state (the 6 newest bits, the newest on top) starts with the last 6. */
void enb_conv(const uint8_t *bits, int n, uint8_t *w)
{
	static const uint8_t poly[3] = {0133, 0171, 0165},
			     perm[32] = {1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31,
					 0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30};
	const int rows = (n + 31) / 32, dummies = rows * 32 - n;
	for (int stream = 0; stream < 3; stream++)
		for (int col = 0; col < 32; col++)
			for (int at = perm[col] - dummies; at < n; at += 32) {
				if (at < 0) continue;
				unsigned reg = 0;
				for (int i = 0; i < 7; i++) reg |= (unsigned)bits[(at - i + n) % n] << (6 - i);
				*w++ = (uint8_t)__builtin_parity(reg & poly[stream]);
			}
}

/* From column 24 rv + 2 of the circular buffer (32 columns of R of stream 0, then 32 of pairs of streams 1 and 2), skipping the nd dummies. */
void enb_dematch(const int8_t *llr, int E, int step, unsigned rv, int8_t *d, int K)
{
	static const uint8_t perm[32] = {0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30,
					 1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31};
	const int n = K + 4, R = (n + 31) / 32, nd = 32 * R - n;
	int c = 24 * (int)rv + 2;
	if (c >= 32) c = 32 + (c - 32) / 2;
	memset(d, 0, (size_t)(3 * n));
	const int8_t *p = llr;
	for (int e = 0;; c = (c + 1) % 64)
		for (int r = 0; r < R; r++)
			for (int s = c >= 32; s <= 2 * (c >= 32); s++) {
				int y = 32 * r + perm[c % 32] + (s == 2) - nd;
				if (y == n) y = -nd;
				if (y < 0) continue;
				if (e == E) return;
				int8_t *o = d + s * n + y;
				const int v = *o + *p;
				*o = (int8_t)(v > 127 ? 127 : v < -127 ? -127 : v);
				p += e++ % 2 ? step : 1;	/* the pair, then the next one, then the next row */
				if (p >= llr + E) p -= E - 2;
			}
}
