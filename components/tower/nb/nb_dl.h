/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The NB-IoT cell's downlink (36.211 10.2), standalone: a carrier of 200 kHz of its own, one antenna port. nb_dl.c fills subframes with tones,
 * nb_wave.c makes DAC words of them. */
#ifndef NB_DL_H_
#define NB_DL_H_

#include <stdbool.h>
#include <stdint.h>

#include "srsran.h"

enum {
	NB_DL_MHZ = 2140, NB_UL_MHZ = 1950,	/* band 1, EARFCN 300 and 18300 */
	NB_TONES = 12, NB_SYMBOLS = 14, NB_RES = 160 /* a subframe's for data */, NB_SI_BITS = 208, NB_SIB1_BITS = 208, NB_BLOCK_BITS = 680 };

struct nb_tone { float re, im; };		/* 1: a pilot's or a QPSK tone's size */

struct nb_cell {
	uint16_t pci;
	uint16_t mcc, mnc, tac;	/* mnc: two digits */
	uint32_t id;		/* 28 bits */
	int8_t nrs_dbm;		/* a pilot tone's power at the board's connector */
	bool barred;
	uint32_t starts;	/* times the board was started: the value tag */
	/* made by nb_dl.c */
	int8_t pilot[20][2][4];	/* by slot, symbol (5, 6), then two tones' signs */
	uint8_t mib[150], sib1[3 * (NB_SIB1_BITS + 24)], si[3 * (NB_SI_BITS + 24)];	/* coded */
	int si_from;		/* the subframe in which the SI message being sent began, */
	int si_at;		/* its next subframe of 8; 8: none */
};

/* Bits, the first one on top of the first byte. */
struct nb_pen { uint8_t *b; int at; };
void nb_put(struct nb_pen *p, uint32_t value, int bits);

/* The messages; their sizes in bits. frame: hyper frame * 1024 + frame. */
int nb_mib(const struct nb_cell *c, uint32_t frame, uint8_t *b);	/* 34 */
int nb_sib1(const struct nb_cell *c, uint32_t frame, uint8_t *b);	/* up to NB_SIB1_BITS */
int nb_sib2(const struct nb_cell *c, uint8_t *b);			/* up to NB_SI_BITS */

void nb_dl_init(struct nb_cell *c);
/* Subframe n (from 0 on, in order, each once): everything the cell sends by itself. true: the pilots only, the rest is free, as nb_dl_free(n) says. */
bool nb_dl_subframe(struct nb_cell *c, uint32_t n, struct nb_tone s[NB_SYMBOLS][NB_TONES]);
bool nb_dl_free(uint32_t n);
/* A block or a DCI of n bits: 3 (n + CRC) bits in w. rnti: masks a DCI's CRC. */
void nb_dl_block(const uint8_t *msg, int n, uint8_t *w);
enum { NB_DCI_BITS = 23, NB_DCI_PAGE_BITS = 15 /* format N2 */, NB_DCI_CODED = 3 * (NB_DCI_BITS + 16) };
void nb_dl_dci(const uint8_t *msg, int n, uint16_t rnti, uint8_t w[NB_DCI_CODED]);
/* The n coded bits w on all free tones of a subframe: the i-th one a block fills, which began in subframe `from`; rnti 0: a DCI. */
void nb_dl_send(const struct nb_cell *c, struct nb_tone s[NB_SYMBOLS][NB_TONES], const uint8_t *w, int n, int i, uint32_t from, uint16_t rnti);

/* nb_wave.c. A subframe's tones as the vector functions read them: for each symbol the factors of I, then of Q. */
struct nb_wave { int16_t f[NB_SYMBOLS][2][8 * 2]; } __attribute__((aligned(16)));
enum { NB_WAVE_BANKS = 3, NB_WAVE_SEAM = 15 };	/* the hole before each bank, in a cyclic prefix: 14 samples are the driver's, one for the trim */
extern const uint16_t nb_wave_from[NB_WAVE_BANKS + 1];	/* sample times at 40 MS/s: where a bank's hole begins */
#define NB_WAVE_COUNT(b) (nb_wave_from[(b) + 1] - nb_wave_from[b] - NB_WAVE_SEAM)
/* The clock is wrong by `step` 1e-9 cycles a subframe: how many cycles bank k of the whole run begins later for it, for |step| up to 15e9 (62 ppm: a bank's
 * hole gets at most one sample shorter). Each hole takes its share. */
static inline int64_t nb_wave_drift(uint32_t k, int64_t step) { return (int64_t)k * step / (NB_WAVE_BANKS * 1000000000LL); }
void nb_wave_init(void);
/* The carrier turned by `phase` at its start and by `turns` more until its end (1: once round), for what the synthesizer's steps leave. */
void nb_wave_make(struct nb_wave *w, struct nb_tone s[NB_SYMBOLS][NB_TONES], double phase, double turns);
/* Bank b's words (up to 15 more are written); to: 16-byte aligned. */
void nb_wave_bank(const struct nb_wave *w, int b, uint32_t *to);

/* nb_pie.S; the PC has them in C and runs the vector code in an interpreter (host/). */
struct nb_sum { int16_t *to; const int16_t *f, *table; uint32_t blocks; const int16_t *half; };
void nb_sum(const struct nb_sum *job);		/* to[8 b + i] = (sum over t of table[b][t][i] f[t] >> 15) + half */
struct nb_line { const int16_t *i, *q; uint32_t *to; uint32_t steps; const int16_t *ramp; };
void nb_line(const struct nb_line *job);	/* 16 words a step, on straight lines between i[n], q[n] and i[n + 1], q[n + 1] */

#endif
