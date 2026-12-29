/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The ear on a phone's dedicated channel, a call's or packets' (uplink DPCCH and DPDCH, 25.211 5.2.1.1, 25.213 4.2.1, 4.3.2.2), out of the recorder's ring, slot by slot while
 * the ring fills: the pilot bits give the channel, the carrier and the time; the TFCI names the frame's format; the data bits go to dch.c, which gives
 * the transport blocks. One finger, no fast power control: the cell holds the phone's power still (umts_cell.c). Nothing is allocated. */
#ifndef EAR_DCH_H_
#define EAR_DCH_H_
#include "dch.h"
#include "ear.h"

struct ear_dch {
	double at, step;                /* the ring's byte where the next slot's first chip begins; bytes a chip */
	uint32_t slot;                  /* that slot, counted from a frame whose connection frame number is 0 (under 256 x 15) */
	float per;                      /* the carrier's offset, radians a chip */
	float h[2], q;                  /* the last slot: its channel, and how much of the pilot symbols' power is the pilot (1: all, 1/6: noise) */
	int bad, seen, slots;           /* frames in a row with a pilot in under half of their slots (noise looks like one in 5 slots of 100); this frame: slots with one, slots read */
	uint32_t frames, blocks, lost;  /* frames read; blocks with a good CRC, with a bad one */
	bool sure;                      /* a good signalling block has been read: the frame count is right */
	unsigned last;                  /* the last frame's combination */
	float snr_db;                   /* its pilot over the noise, a control symbol (256 chips) */
	/* the frame that has just ended (ear_dch_slot() returned true): each channel whose interval ended with it: -1: no block; else: is its CRC right? */
	int8_t came[DCH_TRCHS];
	uint8_t block[DCH_TRCHS][(DCH_K + 7) / 8];
	/* work */
	float sig, noise;
	int16_t data[DCH_FRAME];        /* the frame's data part, a value for each 32 chips */
	int8_t soft[DCH_FRAME], tfci[30];
	struct dch_rx rx;
	uint8_t tmp[3600];              /* a slot's bytes */
	int32_t pk[256];                /* a byte's value, I x 65536 + Q */
};

/* The scrambling code is c's from its first chip (the code number the cell gives the phone: 16 x the primary code + the PRACH's word, so
 * that the PRACH's table serves). */
void ear_dch_init(struct ear_dch *d, const struct dch_cfg *up);
/* Is slot number `slot` (0..14) of a frame at byte `at` of the ring? Returns the pilot's share of its pilot symbols' power, and sets
 * d->per from them (within +-7 kHz). Reads the ring up to byte at + 1536 step + 4. */
float ear_dch_find(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d, double at, int slot);
/* The next slot (d->at, d->slot; the ring must hold the bytes up to d->at + 2562 step + 4). true: a frame has ended. */
bool ear_dch_slot(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d);
#endif
