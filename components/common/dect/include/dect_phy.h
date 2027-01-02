/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NR+ (ETSI TS 103 636-3, version 1.5.1), physical layer: 27 kHz x 56 tones in 1.728 MHz, one antenna, MCS 0 to 4, packets of 2 to 5
 * subslots, no HARQ. A packet: the training field STF, then symbols 1 to 5 n - 2 with pilots in 1, 6, 11 ..., the control field PCC in 1 and 2,
 * the data block PDC from 3 on, and a silent guard. All signal work is done at 6.912 MS/s. Written after the standard's text. */
#ifndef DECT_PHY_H_
#define DECT_PHY_H_
#include <stdbool.h>
#include <stdint.h>

enum {
	DECT_MOST = 5,			/* subslots of 208.33 us */
	DECT_SYMBOLS = 5 * DECT_MOST - 1,	/* with the STF */
	DECT_BYTES = 407,		/* the largest block: MCS 4 */
	DECT_CODED = 4480,		/* its bits on the air */
	DECT_WORK = 25600,		/* bytes of memory for one block's coding or decoding, 16-byte aligned */
	DECT_ROOM = 1728,		/* int16 of memory for one symbol, 16-byte aligned */
	DECT_BANK_SYMBOLS = 9, DECT_BANK_WORDS = 15926,	/* the DAC banks change in a prefix */
};

/* What a control field (5 bytes: type 1, 10: type 2) says of its packet (part 4, 6.2.1). */
struct dect_shape { uint8_t subslots, mcs; };
struct dect_shape dect_shape(const uint8_t *control, int type);
/* Bytes of the block in such a packet; 0: not one we can take or send. */
int dect_bytes(struct dect_shape s);
/* The channel's centre: number n of bands 1 to 12 and 22 (part 2, 5.4.2). */
static inline int32_t dect_khz(int n) { return 450144 + 864 * n; }

void dect_init(void);

/* Sending: once dect_send(), then every symbol l into its bank, in any order and by any core. */
struct dect_send {
	uint8_t bits[(196 + DECT_CODED) / 8 + 4];	/* PCC, at byte 25 the PDC */
	uint8_t symbols, mcs;
	float hz;		/* the carrier up by this */
};
/* block: dect_bytes(); returns the symbols with the STF, 0: not possible. */
int dect_send(struct dect_send *s, const uint8_t *control, int type, uint32_t network, const uint8_t *block, float hz, uint8_t *work);
/* Symbol l as words at 40 MS/s; bank[l / DECT_BANK_SYMBOLS] is filled from its first word on. Banks after the first begin `hole` words late, which are left out. */
void dect_send_symbol(const struct dect_send *s, int l, uint32_t *const bank[3], int hole, int16_t *room);
int dect_send_words(int symbols, int bank, int hole);	/* the words of a bank */

/* Hearing, from a capture at 16 MS/s. */
struct dect_heard {
	const uint32_t *words;
	int count;
	float start, hz;	/* the packet's first sample in the capture; how far the carrier is above the LO */
	float level, snr;	/* counts rms of the signal; dB in the channel, from the pilots */
	struct dect_shape shape;
	uint8_t type, control[10];
	/* the channel: its middle, turns by `slope` a tone and by phase[] at the pilot symbols */
	float h[56][2], phase[DECT_MOST], slope, power;
	int16_t pilot[DECT_MOST][14][2];
	uint8_t pilots;
	float dc[2];
	int16_t four[2];
	int8_t shift;
};
/* The first packet that begins at sample `from` or later: start, hz. false: none before `to`. work: DECT_WORK. */
bool dect_find(struct dect_heard *h, int from, int to, void *work);
/* Its control field: type (0: not read) and shape. */
int dect_control(struct dect_heard *h, void *work, int16_t *room);
/* Its block, bytes; 0: not read. room: twice DECT_ROOM here, for both cores. */
int dect_block(struct dect_heard *h, uint32_t network, uint8_t *out, void *work, int16_t *room);
#endif
