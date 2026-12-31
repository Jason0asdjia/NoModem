/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The NB-IoT cell's ear (36.211 10.1): preambles (NPRACH format 0, sent once), data (NPUSCH format 1) and acknowledgements (format 2), each on one tone
 * of 15 kHz. Every tone is measured by its correlation, so nothing needs the sample rate or the start of a capture to fit. */
#ifndef NB_UL_H_
#define NB_UL_H_

#include <stdbool.h>
#include <stdint.h>

/* The radio's words at 16 MS/s (I in bits 19:10, Q in 9:0) as sums of 64: 250 kS/s. */
struct nb_ear { int16_t *iq; uint32_t n, most /* pairs */; uint32_t i, q, have; uint16_t top; /* the largest |I| or |Q| of a word */ };
void nb_ear_put(struct nb_ear *e, const uint32_t *w, uint32_t n);
float nb_ear_level(struct nb_ear *e);	/* takes the steady part out; what is left, rms */

/* A capture and its place in time. */
struct nb_air {
	const int16_t *iq;
	int n;
	double first, step;	/* us: the middle of the first sum after the start of the subframe that times count from; from one to the next */
	double hz;		/* how far the receiver is tuned below the phones' carrier */
	double late;		/* us: how late the phone's signal is, its way and both radios' */
};

struct nb_knock { int tone; float late, hz, snr; };	/* snr: dB, the whole preamble; late: 0 to 40 us beside the air's */
/* A preamble that starts at `at` us on the lowest 12 tones of 3.75 kHz: the strongest, if there is one. */
bool nb_knock(const struct nb_air *a, uint16_t pci, double at, struct nb_knock *k);

struct nb_up { uint16_t pci, rnti; uint32_t subframe; /* the one it starts in: 10 * frame + subframe */ int tone, bits; uint8_t units, order; /* resource units; 1: BPSK, 2: QPSK */ };
struct nb_ear_result { float snr, hz, level; };	/* dB; level: a sum's size */
enum { NB_UP_MOST = 1000, NB_UP_WORK = 9 * (NB_UP_MOST + 24) + (NB_UP_MOST + 24) / 8 + 1088 + 32, NB_UP_SOFT = 10 * 192 };
/* A block that starts at time 0: its bytes into pdu if its CRC is right. work: NB_UP_WORK bytes, 16-byte aligned. */
bool nb_up(const struct nb_air *a, const struct nb_up *u, void *work, uint8_t *pdu, struct nb_ear_result *r);
/* The answer to a downlink block that starts at time 0 (2 ms): 1 yes, 0 no, -1 nothing there. */
int nb_ack(const struct nb_air *a, const struct nb_up *u, struct nb_ear_result *r);

#endif
