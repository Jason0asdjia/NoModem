/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NR+: what both directions know, and the sender (dect_phy.h). */
#include "dect_priv.h"
#include "rm_dematch.h"

const int8_t dect_stf[14] = {1, -1, 1, 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1};
const int8_t dect_drs[14] = {1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, 1, 1, 1};	/* every fourth of 5.2.3's sequence: stream 0 */
const int8_t dect_cover[7] = {1, -1, 1, 1, -1, -1, -1};

struct dect_shape dect_shape(const uint8_t *c, int type)
{
	const int n = (c[0] & 15) + 1;
	return (struct dect_shape){(uint8_t)(c[0] & 16 ? 2 * n : n), c[4] & (type == 1 ? 7 : 15)};
}

static int elements(struct dect_shape s) { return (5 * s.subslots - 2) * tones - 14 * s.subslots - pcc_bits / 2; }	/* tones for data */

/* 5.3: the bits with all their CRCs, a multiple of 8 to 64. */
static int coded_from(struct dect_shape s)
{
	static const uint8_t quarters[] = {2, 2, 3, 2, 3};
	if (s.mcs > 4 || s.subslots < 1 || s.subslots > DECT_MOST) return 0;
	const int bits = elements(s) * dect_bps[s.mcs] * quarters[s.mcs] / 4, m = bits <= 512 ? 8 : bits <= 1024 ? 16 : bits <= 2048 ? 32 : 64;
	return bits / m * m;
}

int dect_bytes(struct dect_shape s)
{
	const int bits = coded_from(s), n = bits > 2048 ? (bits - 24 + 2023) / 2024 : 0;
	return bits > 24 ? bits / 8 - 3 * (n + 1) : 0;
}

struct dect_blocks dect_blocks(struct dect_shape s)
{
	const int bits = dect_bytes(s) * 8 + 24, n = bits <= 2048 ? 1 : (bits + 2023) / 2024, all = bits + (n > 1 ? 24 * n : 0), e = elements(s);
	const int i = srsran_cbsegm_cbindex((uint32_t)((all + n - 1) / n)), large = srsran_cbsegm_cbsize((uint32_t)i), less = i ? srsran_cbsegm_cbsize((uint32_t)i - 1) : 0;
	return (struct dect_blocks){n, (n * large - all) / (large - less), {less, large}, e / n * dect_bps[s.mcs], e % n};
}

struct dect_match dect_match(int k)
{
	const int rows = (k + 4 + NCOLS_RM - 1) / NCOLS_RM;
	return (struct dect_match){.kp = rows * NCOLS_RM, .rows = rows, .dummies = rows * NCOLS_RM - k - 4, .column = 2};
}
/* The buffer: the first stream column by column, then the other two in turns, the third one place on. */
void dect_next(struct dect_match *m)
{
	do {
		int at = RMPERM[m->column] + NCOLS_RM * m->row + m->odd;
		if (at == m->kp) at = 0;
		m->place = at - m->dummies, m->stream = m->half + m->odd;
		if (m->half && !m->odd) {
			m->odd = 1;
			continue;
		}
		m->odd = 0;
		if (++m->row < m->rows) continue;
		m->row = 0;
		if (++m->column == NCOLS_RM) m->column = 0, m->half ^= 1;
	} while (m->place < 0);
}

uint32_t dect_crc(uint32_t r, const uint8_t *b, int bytes, uint32_t poly, int order)
{
	for (int i = 0; i < 8 * bytes; i++) r = r << 1 ^ (((r >> (order - 1)) ^ (uint32_t)b[i / 8] >> (7 - i % 8)) & 1U ? poly : 0U);
	return r & (0xffffffffU >> (32 - order));
}
static void put_crc(uint8_t *b, int bytes, uint32_t poly, int order)
{
	const uint32_t r = dect_crc(0, b, bytes, poly, order);
	for (int i = 0; i < order / 8; i++) b[bytes + i] = (uint8_t)(r >> (order - 8 - 8 * i));
}

/* k bits (with their CRC) to `air` bits from bit `at` of out, which is 0 there; returns at + air. */
static int encode(const uint8_t *in, int k, int air, uint8_t *out, int at, uint8_t *work)
{
	struct dect_match m = dect_match(k);
	lte_turbo_encode(in, k, work);
	for (int i = 0; i < air; i++, at++) dect_next(&m), out[at / 8] |= (uint8_t)(work[3 * m.place + m.stream] << (7 - at % 8));
	return at;
}

int dect_send(struct dect_send *s, const uint8_t *control, int type, uint32_t network, const uint8_t *block, float hz, uint8_t *work)
{
	enum { pdc = 25 };
	const struct dect_shape shape = dect_shape(control, type);
	const int size = dect_bytes(shape), part = 5 * type;
	if (!size || shape.subslots < 2) return 0;
	const struct dect_blocks b = dect_blocks(shape);
	uint8_t *const in = work, *const mem = work + DECT_BYTES + 3 * 3 + 32;
	memset(s, 0, sizeof(*s));
	s->symbols = (uint8_t)(5 * shape.subslots - 1), s->mcs = shape.mcs, s->hz = hz;
	memcpy(in, control, (size_t)part);
	put_crc(in, part, crc16, 16);
	(void)encode(in, 8 * part + 16, pcc_bits, s->bits, 0, mem);
	srsran_sequence_apply_packed(s->bits, s->bits, pcc_bits, pcc_seed);
	const uint32_t whole = dect_crc(0, block, size, crc24a, 24);
	int at = 8 * pdc;
	for (int i = 0, from = 0; i < b.n; i++) {
		const int k = b.k[i >= b.small], bytes = k / 8 - (b.n > 1 ? 3 : 0);
		for (int j = 0; j < bytes; j++, from++) in[j] = from < size ? block[from] : (uint8_t)(whole >> (16 - 8 * (from - size)));
		if (b.n > 1) put_crc(in, bytes, crc24b, 24);
		at = encode(in, k, b.air + (i >= b.n - b.more ? dect_bps[shape.mcs] : 0), s->bits, at, mem);
	}
	srsran_sequence_apply_packed(s->bits + pdc, s->bits + pdc, (uint32_t)at - 8 * pdc, dect_scrambling(type, network));
	return s->symbols;
}

/* The first DAC word at or after a sample: 625 words to 108 samples. */
static int word_at(int sample) { return (sample * 625 + 107) / 108; }
int dect_send_words(int symbols, int bank, int hole)
{
	const int from = DECT_BANK_SYMBOLS * bank, to = symbols < from + DECT_BANK_SYMBOLS ? symbols : from + DECT_BANK_SYMBOLS;
	return to <= from ? 0 : word_at(begins(to)) - word_at(begins(from)) - (bank ? hole : 0);
}

/* The data tones before symbol l. */
static int carried(int l) { return (l - 3) * tones - 14 * ((l + 3) / 5 - 1); }

void dect_send_symbol(const struct dect_send *s, int l, uint32_t *const bank[3], int hole, int16_t *room)
{
	/* 1. The tones, for a forward transform at the mirrored bins. A tone of full size is 12000. */
	enum { full = 12000 };
	static const int16_t level[4] = {(int16_t)(full * 0.31623), (int16_t)(full * 0.94868), -(int16_t)(full * 0.31623), -(int16_t)(full * 0.94868)};
	const int one = (int)(full * 0.70711), n = l ? symbol_samples : stf_samples, bps = l < 3 ? 2 : dect_bps[s->mcs];
	int16_t *const x = room + 2 * (stf_samples - points), *const first = l ? x - 2 * prefix : room;
	int at = l < 3 ? (l - 1) * 2 * (tones - 14) : 200 + carried(l) * bps;
	memset(x, 0, 4 * points);
	for (int i = 0; i < tones; i++) {
		int16_t *const y = x + 2 * (-tone(i) & (points - 1));
		if (!l) {
			const int k = i < tones / 2 ? i : i - 3;
			if (k % 4 == 0) y[0] = y[1] = (int16_t)(dect_stf[k / 4] * one);	/* half its size: doubled below */
		} else if (is_pilot(l, i)) y[0] = (int16_t)(dect_drs[i / 4] * full);
		else {
			unsigned b = 0;
			for (int j = 0; j < bps; j++, at++) b = b << 1 | (s->bits[at / 8] >> (7 - at % 8) & 1U);
			if (bps == 4) y[0] = level[(b >> 3) * 2 + (b >> 1 & 1)], y[1] = level[(b >> 2 & 1) * 2 + (b & 1)];
			else y[0] = (int16_t)(b >> (bps - 1) ? -one : one), y[1] = (int16_t)(b & 1 ? -one : one);
		}
	}
	fft256_fwd_sc16(x);
	/* 2. The prefix; the STF's seven quarters with their signs. */
	if (l) memcpy(first, x + 2 * (points - prefix), 4 * prefix);
	else {
		int16_t quarter[128];
		memcpy(quarter, x, sizeof(quarter));
		for (int i = 0; i < 2 * stf_samples; i++) room[i] = (int16_t)(2 * dect_cover[i / 128] * quarter[i % 128]);
	}
	if (s->hz != 0) {
		int16_t fine[32] __attribute__((aligned(16)));
		uint32_t coarse[stf_samples / 16];
		const float step = s->hz / 6.912e6f;
		nr_phasors(fine, 16, 32767, 0, step);
		nr_phasors((int16_t *)coarse, n / 16, 32767, step * (float)begins(l), 16 * step);
		const struct pie_rotate_job job = {first, (uint32_t)n / 16, 0, coarse, fine, 15};
		pie_rotate_core(&job);
	}
	first[2 * n] = l ? first[2 * prefix] : first[2 * n - 2], first[2 * n + 1] = l ? first[2 * prefix + 1] : first[2 * n - 1];	/* the wave goes on beyond the last one */
	/* 3. To 40 MS/s along straight lines, x 0.4: 140 counts rms. */
	enum { most = 1280, scale = 26139 /* 0.4, 16 bits */, slope = 4517 /* a word's part of the way to the next sample: x 108 / 625 */ };
	const int b = l / DECT_BANK_SYMBOLS, base = word_at(begins(b * DECT_BANK_SYMBOLS)) + (b ? hole : 0), end = word_at(begins(l) + n);
	int j = word_at(begins(l));
	if (j < base) j = base;
	uint32_t *w = bank[b] + (j - base), *const last = w + (end - j);
	int part = j * 108 - begins(l) * 625;
	const int16_t *p = first + 2 * (part / 625);
	part %= 625;
	int i0 = p[0] > most ? most : p[0] < -most ? -most : p[0], q0 = p[1] > most ? most : p[1] < -most ? -most : p[1];
	while (w < last) {
		p += 2;
		const int i1 = p[0] > most ? most : p[0] < -most ? -most : p[0], q1 = p[1] > most ? most : p[1] < -most ? -most : p[1];
		const int di = (i1 - i0) * slope, dq = (q1 - q0) * slope, on = part * 2677 >> 6;	/* scale / 625 */
		int i = i0 * scale + (i1 - i0) * on + (1 << 15), q = q0 * scale + (q1 - q0) * on + (1 << 15), count = part < 625 - 540 ? 6 : 5;
		part += 108 * count - 625;
		if (count > last - w) count = (int)(last - w);
		for (; count; count--, i += di, q += dq) *w++ = ((uint32_t)i >> 16 & 0x3ffU) | ((uint32_t)q >> 6 & 0xffc00U);	/* as esp_sdr_tx_word() */
		i0 = i1, q0 = q1;
	}
}
