/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See ear.h: the recorder. ear_rec_put() runs inside the receive stream: it must cost less than the samples take. */
#include "ear.h"

#include <math.h>
#include <string.h>

/* A value v (the sum of three samples less the offset; for v < 0: -v - 1) lies in step k when t[k] * unit <= v < t[k + 1] * unit; ear_value: twice its
 * middle (for the top step: by guess). */
const int16_t ear_value[16] = {3, 9, 17, 30, 52, 90, 154, 262, -3, -9, -17, -30, -52, -90, -154, -262};

void ear_rec_init(struct ear_rec *r, float unit, int dc_i, int dc_q)
{
	static const uint8_t t[8] = {0, 3, 6, 11, 19, 33, 57, 97};

	for (int s = 0; s < 3 * 1024; s++)
		for (int axis = 0; axis < 2; axis++) {
			const int v = s - 3 * 512 - (3 * (axis ? dc_q : dc_i) + 8) / 16, a = v < 0 ? -v - 1 : v;
			int k = 0;

			while (k < 7 && (float)a >= (float)t[k + 1] * unit) k++;
			if (axis) r->tq[s] = (uint8_t)((v < 0 ? 8 : 0) | k);
			else r->ti[s] = (uint8_t)(((v < 0 ? 8 : 0) | k) << 4);
		}
	for (int b = 0; b < 256; b++) r->pw[b] = (uint32_t)(ear_value[b >> 4 & 7] * ear_value[b >> 4 & 7] + ear_value[b & 7] * ear_value[b & 7]);
	r->total = r->len[0] + r->len[1];
	r->at = r->count = r->acc_i = r->acc_q = r->have = r->sum = r->n = r->run0 = r->runs = r->trig = r->loud = 0;
	r->rose = false, r->floor = r->last = 0;
}

float ear_rec_level(const uint32_t *w, int n, int *dc_i, int *dc_q)
{
	int64_t si = 0, sq = 0, pw = 0;
	const int m = n / 3;

	for (int k = 0; k < m; k++, w += 3) {
		int32_t i = 0, q = 0;

		for (int j = 0; j < 3; j++) i += (int32_t)(w[j] << 12) >> 22, q += (int32_t)(w[j] << 22) >> 22;
		si += i, sq += q, pw += i * i + q * q;
	}
	const double mi = (double)si / m, mq = (double)sq / m, var = (double)pw / m - mi * mi - mq * mq;

	*dc_i = (int)lrint(mi * 16.0 / 3.0), *dc_q = (int)lrint(mq * 16.0 / 3.0);
	return (float)sqrt(var > 0 ? var / 2.0 : 0) / 9.2f;         /* so the steps fit */
}

WCDMA_HOT void ear_rec_put(struct ear_rec *r, const uint32_t *w, uint32_t n)
{
	const uint32_t turn = 0x80200U;         /* the two sign bits: a field is then the sample + 512 */

	while (n) {
		const int first = r->at < r->len[0];
		uint8_t *const p = first ? r->seg[0] + r->at : r->seg[1] + (r->at - r->len[0]);
		uint32_t m = (first ? r->len[0] : r->total) - r->at;

		if (r->have || n < 3) {                 /* a sum that lies over the end of a piece of the stream */
			const uint32_t x = *w++ ^ turn;

			r->acc_i += x >> 10 & 0x3ffU, r->acc_q += x & 0x3ffU, n--;
			if (++r->have < 3) continue;
			*p = r->ti[r->acc_i] | r->tq[r->acc_q];
			r->acc_i = r->acc_q = r->have = 0, m = 1;
		} else {
			const uint8_t *const ti = r->ti, *const tq = r->tq;

			if (m > n / 3) m = n / 3;
			for (uint32_t k = 0; k < m; k++, w += 3) {
				const uint32_t a = w[0] ^ turn, b = w[1] ^ turn, c = w[2] ^ turn;

				p[k] = ti[(a >> 10 & 0x3ffU) + (b >> 10 & 0x3ffU) + (c >> 10 & 0x3ffU)] | tq[(a & 0x3ffU) + (b & 0x3ffU) + (c & 0x3ffU)];
			}
			n -= 3 * m;
			for (uint32_t k = 0; k < m; k += 4) r->sum += r->pw[p[k]], r->n++;
		}
		r->count += m, r->at += m;
		if (r->at == r->total) r->at = 0;
	}
}

WCDMA_HOT uint32_t ear_rec_look(const struct ear_rec *r, const uint32_t *w, uint32_t n, uint32_t *sum)
{
	const uint32_t turn = 0x80200U;
	uint32_t k = 0, s = 0;

	for (uint32_t j = 0; j + 2 < n; j += 32, k++) {
		const uint32_t a = w[j] ^ turn, b = w[j + 1] ^ turn, c = w[j + 2] ^ turn;

		s += r->pw[r->ti[(a >> 10 & 0x3ffU) + (b >> 10 & 0x3ffU) + (c >> 10 & 0x3ffU)] | r->tq[(a & 0x3ffU) + (b & 0x3ffU) + (c & 0x3ffU)]];
	}
	*sum += s;
	return k;
}

WCDMA_HOT void ear_rec_skip(struct ear_rec *r, const uint32_t *w, uint32_t n)
{
	for (; r->have && n; n--) ear_rec_put(r, w++, 1);       /* a sum that was begun is ended (its byte is written) */
	const uint32_t m = n / 3;

	r->count += m, r->at = (r->at + m) % r->total;
	if (n > 3 * m) ear_rec_put(r, w + 3 * m, n - 3 * m);    /* and the next one begun */
}

void ear_rec_blank(struct ear_rec *r, uint32_t m)
{
	for (uint32_t p = (r->at + r->total - m) % r->total; m; ) {
		const int first = p < r->len[0];
		uint32_t k = (first ? r->len[0] : r->total) - p;

		if (k > m) k = m;
		memset(first ? r->seg[0] + p : r->seg[1] + (p - r->len[0]), 0, k);
		m -= k, p = (p + k) % r->total;
	}
}


WCDMA_HOT bool ear_rec_run(struct ear_rec *r)
{
	const float p = r->n ? (float)r->sum / (float)r->n : r->last;
	const uint32_t run0 = r->run0;

	r->sum = r->n = 0, r->run0 = r->count, r->last = p, r->runs++;
	if (r->rose) {
		if (r->count - r->trig >= 109700) r->rose = false, r->loud = 0;     /* 20.57 ms */
	} else if (r->runs <= 2) r->floor = p;          /* the first run has the receiver's start in it */
	else if (p > 2.5f * r->floor) {
		if (!r->loud++) r->trig = run0;
		return r->rose = r->loud == 5;
	} else r->loud = 0, r->floor += (p - r->floor) * (p < r->floor ? 0.25f : 0.02f);
	return false;
}
