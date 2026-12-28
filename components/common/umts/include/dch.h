/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The transport coding of a call's dedicated channel (3GPP TS 25.212 4.2, 4.3): the downlink is coded (the sending board), the uplink is decoded (the
 * ear). The transport channels are a table: 25.331 13.7.3, default configuration 3, which every phone must support: speech at 12.2 kbit/s in its
 * classes A, B, C and the signalling at 3.4 kbit/s. One code block a channel, one physical channel; no heap. */
#ifndef DCH_H_
#define DCH_H_
#include <stdbool.h>
#include <stdint.h>

enum {
	DCH_TRCHS = 4, DCH_SIGNALLING = 3,    /* channels 0 to 2: classes A, B, C */
	DCH_TFS = 3, DCH_TFCS = 6,
	DCH_K = 164,                          /* the longest block with its CRC */
	DCH_TTI = 3 * (DCH_K + 8),            /* coded bits of one channel in its interval */
	DCH_FRAME = 600,                      /* data bits of a radio frame: uplink spreading factor 64, downlink 128 */
};
struct dch_trch {
	uint8_t frames, crc, rate, tfs;       /* the interval in frames (2, 4); CRC bits (0, 12, 16); code 1/rate (2, 3); formats */
	uint16_t rm;                          /* rate matching attribute */
	int16_t bits[DCH_TFS];                /* of a format's one block; -1: no block */
};
struct dch_cfg {
	struct dch_trch t[DCH_TRCHS];
	uint8_t tfc[DCH_TFCS][DCH_TRCHS];     /* each channel's format in combination j; j is the TFCI */
};
extern const struct dch_cfg dch_up, dch_down;

/* ---- downlink, fixed positions (4.2.7.2.1), 25.211's slot format 8: spreading factor 128, 6 + 28 data, 2 TPC, 4 pilot bits, no TFCI ---- */
struct dch_dl { uint16_t h[DCH_TRCHS], top[DCH_TRCHS]; int16_t dn[DCH_TRCHS]; };   /* bits a frame; most coded bits an interval; of them repeated (punctured: < 0) */
void dch_dl_plan(struct dch_dl *p);
/* One interval of channel i with format tf: frames x h[i] values, frame after frame: 0, 1, or 2 = not sent (DTX). */
void dch_dl_tti(const struct dch_dl *p, unsigned i, unsigned tf, const uint8_t *block, uint8_t *out);
/* One radio frame: part[i] = channel i's h[i] values of this frame; tpc: bit s = the command of slot s. out: 15 slots of 40 values (0, 1, 2) as they are sent. */
void dch_dl_frame(const struct dch_dl *p, const uint8_t *const part[DCH_TRCHS], unsigned tpc, uint8_t out[DCH_FRAME]);

/* ---- uplink (4.2.7.1) ----------------------------------------------------------------------------------------------- */
struct dch_rx {
	uint8_t tf[DCH_TRCHS], got[DCH_TRCHS];   /* the format of the interval under way; its frames taken */
	int8_t soft[DCH_TRCHS][DCH_TTI];
	uint8_t bits[DCH_K + 8], trace[32 * (DCH_K + 8)];
};
unsigned dch_ul_bits(unsigned j);                /* the data bits of a frame with combination j: 0, 150, 300 or 600 */
/* The data bits of frame cfn as received (soft, positive: 0), sent with combination j: taken apart into the channels' intervals. */
void dch_ul_frame(struct dch_rx *r, unsigned cfn, unsigned j, const int8_t *soft);
/* After the last frame of channel i's interval: its block. -1: nothing was sent, or not all of it came; else: is the CRC right (no CRC: 1)? */
int dch_ul_block(struct dch_rx *r, unsigned i, uint8_t *block);
unsigned dch_tfci(const int8_t soft[30]);        /* which combination: a frame's soft TFCI bits, b_0 first */
#endif
