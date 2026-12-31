/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Shared by the sender and the receiver. */
#ifndef DECT_PRIV_H_
#define DECT_PRIV_H_
#include <math.h>
#include <string.h>

#include "dect_phy.h"
#include "nr_dl_priv.h"
#include "nr_ul.h"	/* nr_phasors() */
#include "srsran.h"
#include "turbo.h"

enum { stf_samples = 448, prefix = 32, symbol_samples = 288, points = 256, tones = 56, pcc_bits = 196 };
enum { crc16 = 0x1021, crc24a = 0x864cfb, crc24b = 0x800063, pcc_seed = 0x44454354 };
extern const int8_t dect_stf[14], dect_drs[14], dect_cover[7];
static inline int tone(int i) { return i < tones / 2 ? i - tones / 2 : i - tones / 2 + 1; }	/* the i-th tone's place */
static inline bool has_pilots(int l) { return l % 5 == 1; }
static inline bool is_pilot(int l, int i) { return has_pilots(l) && i % 4 == (l % 10 == 1 ? 0 : 2); }
static inline int begins(int l) { return l ? stf_samples + (l - 1) * symbol_samples : 0; }	/* symbol l's first sample, at 6.912 MS/s */
static const uint8_t dect_bps[] = {1, 2, 2, 4, 4};

/* The code blocks of a packet's data (6.1.3): n of them, the first `small` of k[0] bits, the others k[1]; on the air each has air bits, the last `more` bps more. */
struct dect_blocks { int n, small, k[2], air, more; };
struct dect_blocks dect_blocks(struct dect_shape s);
static inline uint32_t dect_scrambling(int type, uint32_t network) { return type == 1 ? network & 0xffU : network >> 8; }

/* Rate matching (6.1.5), redundancy version 0: stream and place of the next bit on the air among the encoder's 3 (k + 4). */
struct dect_match { int kp, rows, dummies, row, column, half, odd, stream, place; };
struct dect_match dect_match(int k);
void dect_next(struct dect_match *m);
uint32_t dect_crc(uint32_t r, const uint8_t *b, int bytes, uint32_t poly, int order);
#endif
