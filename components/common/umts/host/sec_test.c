/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* KASUMI, f8, f9 against 3GPP's test data (vectors.h), and f9 over a string of single bits written out as 35.201 4.5 draws it, for every length to
 * 1100 bits: the published lengths leave out most ends. */
#include <stdio.h>
#include <stdlib.h>

#include "../umts_sec.c"
#include "vectors.h"

static int failures;
static void check(bool ok, const char *what) { printf("  %-128s %s\n", what, ok ? "ok" : "FAIL"), failures += !ok; }
static unsigned hex(const char *s, uint8_t *out) { unsigned n = 0; for (unsigned v; sscanf(s + 2 * n, "%2x", &v) == 1; n++) out[n] = (uint8_t)v; return n; }
static struct block load(const uint8_t *p) { return (struct block){word(p), word(p + 4)}; }
static void noise(uint8_t *p, size_t n) { while (n--) *p++ = (uint8_t)(rand() >> 7); }

static void published(void)
{
	uint8_t key[16], in[200], out[200];
	unsigned good[3] = {0};
	struct keys s;
	for (unsigned i = 0; i < 4; i++) {
		hex(kasumi_vectors[i].key, key), hex(kasumi_vectors[i].in, in), hex(kasumi_vectors[i].out, out);
		struct block b = load(in), want = load(out);
		schedule(&s, key, 0);
		for (unsigned k = 0; k < kasumi_vectors[i].times; k++) b = kasumi(&s, b);
		good[0] += b.l == want.l && b.r == want.r;
	}
	for (unsigned i = 0; i < 5; i++) {
		hex(f8_vectors[i].key, key);
		const unsigned n = hex(f8_vectors[i].in, in);
		hex(f8_vectors[i].out, out);
		umts_f8(key, f8_vectors[i].count, f8_vectors[i].bearer, f8_vectors[i].down, in, f8_vectors[i].bits);
		const bool there = !memcmp(in, out, n);
		umts_f8(key, f8_vectors[i].count, f8_vectors[i].bearer, f8_vectors[i].down, in, f8_vectors[i].bits);
		hex(f8_vectors[i].in, out);
		good[1] += there && !memcmp(in, out, n);
	}
	for (unsigned i = 0; i < 5; i++) {
		hex(f9_vectors[i].key, key), hex(f9_vectors[i].in, in);
		good[2] += umts_f9(key, f9_vectors[i].count, f9_vectors[i].fresh, f9_vectors[i].down, in, f9_vectors[i].bits) == f9_vectors[i].mac;
	}
	check(good[0] == 4, "TS 35.203: KASUMI, 4 of 4 (one of them 50 times over)");
	check(good[1] == 5, "TS 35.203: f8, 5 of 5, both ways: 798, 510, 120, 253, 837 bits");
	check(good[2] == 5, "TS 35.203: f9, 5 of 5: 189, 254, 319, 384, 1000 bits");
}

static void lengths(void)
{
	static uint8_t bit[1300], msg[140], copy[140];
	unsigned good = 0, f8_good = 0;
	for (unsigned bits = 0; bits <= 1100; bits++) {
		uint8_t key[16];
		uint32_t v[2];
		struct keys s;
		noise(key, 16), noise((uint8_t *)v, 8), noise(msg, sizeof(msg));
		const bool down = rand() >> 9 & 1;
		unsigned n = 0;
		for (unsigned i = 0; i < 64; i++) bit[n++] = v[i / 32] >> (31 - i % 32) & 1;
		for (unsigned i = 0; i < bits; i++) bit[n++] = msg[i / 8] >> (7 - i % 8) & 1;
		bit[n++] = down, bit[n++] = 1;
		while (n % 64) bit[n++] = 0;
		struct block a = {0, 0}, b = {0, 0};
		schedule(&s, key, 0);
		for (unsigned at = 0; at < n; at += 64) {
			struct block p = {0, 0};
			for (unsigned i = 0; i < 32; i++) p.l = p.l << 1 | bit[at + i], p.r = p.r << 1 | bit[at + 32 + i];
			a = kasumi(&s, (struct block){a.l ^ p.l, a.r ^ p.r});
			b.l ^= a.l, b.r ^= a.r;
		}
		schedule(&s, key, 0xaa);
		uint8_t *const exact = malloc((bits + 7) / 8 + !bits);		/* the sanitizer sees a byte too far */
		memcpy(exact, msg, (bits + 7) / 8);
		good += umts_f9(key, v[0], v[1], down, exact, bits) == kasumi(&s, b).l;
		/* f8 over fewer bits is the beginning of f8 over more; the bits behind stay */
		memcpy(copy, msg, sizeof(msg));
		umts_f8(key, v[0], bits & 31, down, copy, 1120), umts_f8(key, v[0], bits & 31, down, exact, bits);
		bool ok = true;
		for (unsigned i = 0; i < (bits + 7) / 8 * 8; i++) ok &= ((exact[i / 8] ^ (i < bits ? copy : msg)[i / 8]) >> (7 - i % 8) & 1) == 0;
		f8_good += ok;
		free(exact);
	}
	check(good == 1101, "f9 of 0 to 1100 bits, each length: as the standard's drawing, bit by bit");
	check(f8_good == 1101, "f8 of 0 to 1100 bits: the same stream, not a bit more changed");
}

int main(void)
{
	bool seen7[128] = {0}, seen9[512] = {0};
	unsigned n = 0;
	for (unsigned i = 0; i < 128; i++) n += !seen7[s7[i]], seen7[s7[i]] = true;
	for (unsigned i = 0; i < 512; i++) n += !seen9[s9[i]], seen9[s9[i]] = true;
	check(n == 640, "both tables hold every number once");
	published();
	lengths();
	printf("  sec_test: %d failures\n", failures);
	return failures != 0;
}
