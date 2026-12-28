/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "umts_sec.h"

#include <string.h>

#include "s3_lte_sec.h"		/* wipe() */

static const uint8_t s7[128] = {
	54, 50, 62, 56, 22, 34, 94, 96, 38, 6, 63, 93, 2, 18, 123, 33, 55, 113, 39, 114, 21, 67, 65, 12, 47, 73, 46, 27, 25, 111, 124, 81,
	53, 9, 121, 79, 52, 60, 58, 48, 101, 127, 40, 120, 104, 70, 71, 43, 20, 122, 72, 61, 23, 109, 13, 100, 77, 1, 16, 7, 82, 10, 105, 98,
	117, 116, 76, 11, 89, 106, 0, 125, 118, 99, 86, 69, 30, 57, 126, 87, 112, 51, 17, 5, 95, 14, 90, 84, 91, 8, 35, 103, 32, 97, 28, 66,
	102, 31, 26, 45, 75, 4, 85, 92, 37, 74, 80, 49, 68, 29, 115, 44, 64, 107, 108, 24, 110, 83, 36, 78, 42, 19, 15, 41, 88, 119, 59, 3,
};
static const uint16_t s9[512] = {
	167, 239, 161, 379, 391, 334, 9, 338, 38, 226, 48, 358, 452, 385, 90, 397, 183, 253, 147, 331, 415, 340, 51, 362, 306, 500, 262, 82, 216, 159, 356, 177,
	175, 241, 489, 37, 206, 17, 0, 333, 44, 254, 378, 58, 143, 220, 81, 400, 95, 3, 315, 245, 54, 235, 218, 405, 472, 264, 172, 494, 371, 290, 399, 76,
	165, 197, 395, 121, 257, 480, 423, 212, 240, 28, 462, 176, 406, 507, 288, 223, 501, 407, 249, 265, 89, 186, 221, 428, 164, 74, 440, 196, 458, 421, 350, 163,
	232, 158, 134, 354, 13, 250, 491, 142, 191, 69, 193, 425, 152, 227, 366, 135, 344, 300, 276, 242, 437, 320, 113, 278, 11, 243, 87, 317, 36, 93, 496, 27,
	487, 446, 482, 41, 68, 156, 457, 131, 326, 403, 339, 20, 39, 115, 442, 124, 475, 384, 508, 53, 112, 170, 479, 151, 126, 169, 73, 268, 279, 321, 168, 364,
	363, 292, 46, 499, 393, 327, 324, 24, 456, 267, 157, 460, 488, 426, 309, 229, 439, 506, 208, 271, 349, 401, 434, 236, 16, 209, 359, 52, 56, 120, 199, 277,
	465, 416, 252, 287, 246, 6, 83, 305, 420, 345, 153, 502, 65, 61, 244, 282, 173, 222, 418, 67, 386, 368, 261, 101, 476, 291, 195, 430, 49, 79, 166, 330,
	280, 383, 373, 128, 382, 408, 155, 495, 367, 388, 274, 107, 459, 417, 62, 454, 132, 225, 203, 316, 234, 14, 301, 91, 503, 286, 424, 211, 347, 307, 140, 374,
	35, 103, 125, 427, 19, 214, 453, 146, 498, 314, 444, 230, 256, 329, 198, 285, 50, 116, 78, 410, 10, 205, 510, 171, 231, 45, 139, 467, 29, 86, 505, 32,
	72, 26, 342, 150, 313, 490, 431, 238, 411, 325, 149, 473, 40, 119, 174, 355, 185, 233, 389, 71, 448, 273, 372, 55, 110, 178, 322, 12, 469, 392, 369, 190,
	1, 109, 375, 137, 181, 88, 75, 308, 260, 484, 98, 272, 370, 275, 412, 111, 336, 318, 4, 504, 492, 259, 304, 77, 337, 435, 21, 357, 303, 332, 483, 18,
	47, 85, 25, 497, 474, 289, 100, 269, 296, 478, 270, 106, 31, 104, 433, 84, 414, 486, 394, 96, 99, 154, 511, 148, 413, 361, 409, 255, 162, 215, 302, 201,
	266, 351, 343, 144, 441, 365, 108, 298, 251, 34, 182, 509, 138, 210, 335, 133, 311, 352, 328, 141, 396, 346, 123, 319, 450, 281, 429, 228, 443, 481, 92, 404,
	485, 422, 248, 297, 23, 213, 130, 466, 22, 217, 283, 70, 294, 360, 419, 127, 312, 377, 7, 468, 194, 2, 117, 295, 463, 258, 224, 447, 247, 187, 80, 398,
	284, 353, 105, 390, 299, 471, 470, 184, 57, 200, 348, 63, 204, 188, 33, 451, 97, 30, 310, 219, 94, 160, 129, 493, 64, 179, 263, 102, 189, 207, 114, 402,
	438, 477, 387, 122, 192, 42, 381, 5, 145, 118, 180, 449, 293, 323, 136, 380, 43, 66, 60, 455, 341, 445, 202, 432, 8, 237, 15, 376, 436, 464, 59, 461,
};

struct block { uint32_t l, r; };			/* 64 bits: l first */
struct keys { uint16_t k[8][8]; };			/* a round: KL1, KL2, KO1, KI1, KO2, KI2, KO3, KI3 */

static uint32_t word(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static uint16_t rol(uint32_t v, unsigned n) { return (uint16_t)(v << n | v >> (16 - n)); }

/* change: what both modes XOR onto each byte of the key for their second key ("key modifier"). */
static void schedule(struct keys *s, const uint8_t key[16], uint8_t change)
{
	static const uint16_t c[8] = {0x0123, 0x4567, 0x89ab, 0xcdef, 0xfedc, 0xba98, 0x7654, 0x3210};
	uint16_t k[8];
	for (unsigned i = 0; i < 8; i++) k[i] = (uint16_t)((key[2 * i] ^ change) << 8 | (key[2 * i + 1] ^ change));
#define K(n) k[(i + (n)) & 7]
#define K_(n) (uint16_t)(K(n) ^ c[(i + (n)) & 7])
	for (unsigned i = 0; i < 8; i++) {
		uint16_t *const r = s->k[i];
		r[0] = rol(K(0), 1), r[1] = K_(2);
		r[2] = rol(K(1), 5), r[3] = K_(4), r[4] = rol(K(5), 8), r[5] = K_(3), r[6] = rol(K(6), 13), r[7] = K_(7);
	}
#undef K
#undef K_
	wipe(k, sizeof(k));
}

static uint32_t fi(uint32_t v, uint32_t key)
{
	uint32_t nine = v >> 7, seven = v & 127;
	nine = s9[nine] ^ seven;
	seven = s7[seven] ^ (nine & 127) ^ key >> 9;
	nine = s9[nine ^ (key & 511)] ^ seven;
	seven = s7[seven] ^ (nine & 127);
	return seven << 9 | nine;
}

static uint32_t fo(uint32_t v, const uint16_t *k)
{
	uint32_t l = v >> 16, r = v & 0xffff;
	l = fi(l ^ k[2], k[3]) ^ r;
	r = fi(r ^ k[4], k[5]) ^ l;
	l = fi(l ^ k[6], k[7]) ^ r;
	return r << 16 | l;
}

static uint32_t fl(uint32_t v, const uint16_t *k)
{
	uint32_t l = v >> 16, r = v & 0xffff;
	r ^= rol(l & k[0], 1);
	l ^= rol(r | k[1], 1);
	return l << 16 | r;
}

static struct block kasumi(const struct keys *s, struct block b)
{
	for (const uint16_t *k = s->k[0]; k < s->k[0] + 64; k += 16) {
		b.r ^= fo(fl(b.l, k), k);
		b.l ^= fl(fo(b.r, k + 8), k + 8);
	}
	return b;
}

uint32_t umts_f9(const uint8_t ik[16], uint32_t count, uint32_t fresh, bool down, const uint8_t *msg, size_t bits)
{
	struct keys s;
	struct block a = {count, fresh}, b = {0, 0};
	uint8_t end[16] = {0};				/* what is left behind the full blocks, the direction, a one, zeros: one block or two */
	const size_t whole = bits / 64 * 8;
	unsigned n = bits % 64;
	memcpy(end, msg + whole, (n + 7) / 8);
	end[n / 8] = (uint8_t)((end[n / 8] & 0xff00U >> n % 8) | down << (7 - n % 8));
	n++;
	end[n / 8] |= (uint8_t)(0x80 >> n % 8);
	schedule(&s, ik, 0);
	for (size_t at = 0; ; at += 8) {
		a = kasumi(&s, a);
		b.l ^= a.l, b.r ^= a.r;
		if (at > whole + n / 64 * 8) break;
		const uint8_t *const p = at < whole ? msg + at : end + (at - whole);
		a.l ^= word(p), a.r ^= word(p + 4);
	}
	schedule(&s, ik, 0xaa);
	b = kasumi(&s, b);
	wipe(&s, sizeof(s));
	return b.l;
}

void umts_f8(const uint8_t ck[16], uint32_t count, unsigned bearer, bool down, uint8_t *data, size_t bits)
{
	struct keys s;
	struct block a, k = {0, 0};
	schedule(&s, ck, 0x55);
	a = kasumi(&s, (struct block){count, bearer << 27 | (uint32_t)down << 26});
	schedule(&s, ck, 0);
	for (size_t at = 0; at < bits; at += 8) {
		if (at % 64 == 0) k = kasumi(&s, (struct block){a.l ^ k.l, a.r ^ k.r ^ (uint32_t)(at / 64)});
		const uint32_t v = (at & 32 ? k.r : k.l) >> (24 - at % 32) & 255;
		data[at / 8] ^= (uint8_t)(bits - at < 8 ? v & 0xff00U >> (bits - at) : v);
	}
	wipe(&s, sizeof(s));
}
