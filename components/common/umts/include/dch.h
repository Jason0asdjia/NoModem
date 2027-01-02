/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The transport coding of a dedicated channel (3GPP TS 25.212 4.2, 4.3): the downlink is coded (the sending board), the uplink is decoded (the
 * ear). The transport channels are a table, which the bearer setup (umts_rrc.c) tells the phone. For a call: 25.331 13.7.3, default configuration 3, which
 * every phone must support: speech at 12.2 kbit/s in its classes A, B, C and the signalling at 3.4 kbit/s. For packets: the same signalling, and a channel
 * for bearer 5 with an interval of one frame: up one block, with the convolutional code (together with the signalling under the 640 bits that every
 * phone can), down up to nine with the turbo code, punctured to rate 2/3, which the cell only has to write. A cell on one board (turns.h) sends every
 * other frame and hears in between: there the blocks are shorter, and those up have an interval of two frames. With its
 * 6,052 bits a frame it is for a phone of the 384 kbit/s class (25.306: 6,400, all of them turbo coded). One physical channel; no heap. */
#ifndef DCH_H_
#define DCH_H_
#include <stdbool.h>
#include <stdint.h>
#include "turns.h"

#if UMTS_TURNS	/* one board has no fast memory left for this code: from the flash */
#define DCH_HOT
#else
#define DCH_HOT WCDMA_HOT
#endif

enum { DCH_CALL, DCH_PACKETS /* 72 kB/s down, 5.8 up */, DCH_CONFIGS };
enum {
	DCH_TRCHS = 4, DCH_DATA = 0, DCH_SIGNALLING = 3,    /* channels 0 to 2: classes A, B, C; or 0: packets */
	DCH_TFS = 3, DCH_TFCS = 6,
	DCH_K = 496,                          /* the longest block with its CRC and the convolutional code */
	DCH_TTI = 516,                        /* coded bits of one channel in an interval of more than one frame */
	DCH_FRAME = UMTS_TURNS ? 2400 : 1200, DCH_BITS = (DCH_FRAME + 31) / 32,      /* data bits of a radio frame up at most: spreading factor 16 or 32; words for them, a bit each */
	DCH_WORDS = 1200, DCH_AIR = DCH_WORDS + DCH_WORDS / 8,
	DCH_UP = UMTS_TURNS ? 58 : 60, DCH_DOWN = UMTS_TURNS ? 58 : 82, DCH_BLOCKS = UMTS_TURNS ? 8 : 9,    /* bearer 5's blocks: bytes; of those down so many a frame */
};
struct dch_trch {
	uint8_t frames, crc, rate, tfs;       /* the interval in frames (1, 2, 4); CRC bits (0, 12, 16); code 1/rate (2, 3); formats (0: there is no such channel) */
	uint16_t rm;                          /* rate matching attribute */
	int16_t bits[DCH_TFS];                /* of a format's one block; -1: no block */
	bool turbo;                           /* the turbo code; format n: n blocks of bits[1] */
};
struct dch_cfg {
	struct dch_trch t[DCH_TRCHS];
	uint8_t tfc[DCH_TFCS][DCH_TRCHS];     /* each channel's format in combination j; j is the TFCI (packets down: j itself, blocks + 10 x signalling) */
	uint8_t tfcs, code; uint16_t sf;      /* combinations; down: the code's number; spreading factor (up: the smallest) */
	uint8_t control;                      /* up: gain factor of the control part (data: 15) with the largest combination */
	uint16_t first, data;                 /* down, a slot (25.211 Table 11): data bits before the power command, data bits in all, */
	uint8_t tpc, tfci, pilot;             /* the others */
};
extern const struct dch_cfg dch_up[DCH_CONFIGS], dch_down[DCH_CONFIGS];

/* ---- downlink, fixed positions (4.2.7.2.1) ------------------------------------------------------------------------------ */
struct dch_dl {
	const struct dch_cfg *c;
	uint16_t h[DCH_TRCHS], top[DCH_TRCHS]; int16_t dn[DCH_TRCHS];   /* bits a frame; most coded bits an interval; of them repeated (punctured: < 0) */
	uint16_t at[30];                      /* where each column of the second interleaver is sent */
};
void dch_dl_plan(struct dch_dl *p, const struct dch_cfg *c);
/* One interval of channel i with format tf: frames x h[i] values, frame after frame: 0, 1, or 2 = not sent (DTX). Not for the turbo code. */
void dch_dl_tti(const struct dch_dl *p, unsigned i, unsigned tf, const uint8_t *block, uint8_t *out);
/* One radio frame as wcdma_dl.c adds it: for each 32 chips a byte, a bit for each 8 chips (1: -1), I in the lower four; then a bit for each 32 chips: they are
 * sent. The channel's code is in it, but for spreading factor 8, whose code changes its sign within 8 chips.
 * part[i] = channel i's h[i] values of this frame (NULL: none); tpc: bit s = the command of slot s. */
void dch_dl_frame(const struct dch_dl *p, const uint8_t *const part[DCH_TRCHS], unsigned tfci, unsigned tpc, uint8_t out[DCH_AIR]);
/* Into that frame the packets' channel, interval one frame: n blocks one behind the other, each with 2 bytes behind it for its CRC, which is filled in here. */
void dch_dl_turbo(const struct dch_dl *p, uint8_t *blocks, unsigned n, uint8_t out[DCH_AIR]);

/* ---- uplink (4.2.7.1) ----------------------------------------------------------------------------------------------- */
enum { DCH_WORK = 33 * (DCH_K + 8) + 16 };
struct dch_rx {
	const struct dch_cfg *c;
	uint8_t tf[DCH_TRCHS], got[DCH_TRCHS];   /* the format of the interval under way; its frames taken */
	int8_t soft[DCH_TRCHS * DCH_TTI];        /* channel i's from i x DCH_TTI on (the packets' run into channel 1's, which is not there then) */
	uint8_t *work;                           /* the decoder's: DCH_WORK bytes, 16-aligned, free between two calls */
};
unsigned dch_ul_bits(const struct dch_cfg *c, unsigned j);      /* the data bits of a frame with combination j: 0, 150, 300, .. DCH_FRAME */
/* The other way: the data bits of frame cfn as they are sent, the first is the lowest bit of out[0]. x[i]: channel i's coded interval (wcdma_encode()). Their number. */
unsigned dch_ul_code(const struct dch_cfg *c, unsigned cfn, unsigned j, const uint8_t *const x[DCH_TRCHS], uint32_t out[DCH_BITS]);
/* The data bits of frame cfn as received (soft, positive: 0), sent with combination j: taken apart into the channels' intervals. DCH_FRAME bytes of r->work are used. */
void dch_ul_frame(struct dch_rx *r, unsigned cfn, unsigned j, const int8_t *soft);
void dch_ul_miss(struct dch_rx *r, unsigned cfn);       /* that frame was not heard: the longer intervals may do without it */
/* After the last frame of channel i's interval: its block. -1: nothing was sent, or not all of it came; else: is the CRC right (no CRC: 1)? */
int dch_ul_block(struct dch_rx *r, unsigned i, uint8_t *block);
unsigned dch_tfci(const struct dch_cfg *c, const int8_t soft[30]);        /* which combination: a frame's soft TFCI bits, b_0 first */
#endif
