/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* nb_pie.S in C, the same words. */
#include "nb_dl.h"

static int sat(int64_t v) { return v > 32767 ? 32767 : v < -32768 ? -32768 : (int)v; }

void nb_sum(const struct nb_sum *j)
{
	for (uint32_t b = 0; b < j->blocks; b++)
		for (int i = 0; i < 8; i++) {
			int64_t v = 0;
			for (int t = 0; t < 12; t++) v += j->table[96 * b + 8 * t + i] * j->f[t];
			j->to[8 * b + i] = (int16_t)sat(sat(v >> 15) + j->half[i]);
		}
}

void nb_line(const struct nb_line *j)
{
	for (uint32_t n = 0; n < j->steps; n++)
		for (int m = 0; m < 16; m++) {
			const int i = sat(j->i[n] + ((j->i[n + 1] - j->i[n]) * 4 * m >> 6)), q = sat(j->q[n] + ((j->q[n + 1] - j->q[n]) * 4 * m >> 6));
			j->to[16 * n + m] = (uint32_t)(i >> 6 & 0x3ff) | (uint32_t)(q >> 6 & 0x3ff) << 10;
		}
}
