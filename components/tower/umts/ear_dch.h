/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The ear on a phone's dedicated channel, a call's or packets' (uplink DPCCH and DPDCH, 25.211 5.2.1.1, 25.213 4.2.1, 4.3.2.2), out of the recorder's ring, slot by slot while
 * the ring fills: the pilot bits give the channel, the carrier and the time; the TFCI names the frame's format; the data bits go to dch.c, which gives
 * the transport blocks. A cell on one board hears slots TURNS_DCH_SLOT to _LAST of a frame, and not of each. One finger, no fast power control: the cell holds the phone's power still (umts_cell.c). Nothing is allocated. */
#ifndef EAR_DCH_H_
#define EAR_DCH_H_
#include "dch.h"
#include "ear.h"

enum { EAR_DCH_PIECE = 38400 / DCH_FRAME, EAR_DCH_FIRST = UMTS_TURNS ? TURNS_DCH_SLOT : 0, EAR_DCH_LAST = UMTS_TURNS ? TURNS_DCH_LAST : 14,    /* chips; slots */
       EAR_DCH_FROM = EAR_DCH_FIRST * 2560 / EAR_DCH_PIECE, EAR_DCH_HEARD = (EAR_DCH_LAST + 1) * 2560 / EAR_DCH_PIECE - EAR_DCH_FROM };    /* pieces of a frame that come before the first slot; that are heard */
union ear_dch_work {
	struct {
		int8_t soft[DCH_FRAME];
		uint8_t tmp[3600];              /* a slot's bytes */
		int32_t pk[256];                /* a byte's value, I x 65536 + Q: ear_dch_values(), whenever something else was here */
	};
	uint8_t decode[DCH_WORK];
} __attribute__((aligned(16)));
struct ear_dch {
	double at, step;                /* the ring's byte where the next slot's first chip begins; bytes a chip */
	uint32_t slot;                  /* that slot, counted from a frame whose connection frame number is 0 (under 256 x 15) */
	float per;                      /* the carrier's offset, radians a chip */
	float h[2], q;                  /* the last slot: its channel, and how much of the pilot symbols' power is the pilot (1: all, 1/6: noise) */
	int bad, seen, slots;           /* frames in a row with a pilot in under half of their slots (noise looks like one in 5 slots of 100); this frame: slots with one, slots read */
	uint32_t frames, blocks, lost;  /* frames read; blocks with a good CRC, with a bad one */
	bool sure;                      /* a good signalling block has been read: the frame count is right */
	unsigned last, cfn;             /* the last frame's combination, its number */
	float snr_db;                   /* its pilot over the noise, a control symbol (256 chips) */
	/* the frame that has just ended (ear_dch_end()): each channel whose interval ended with it: -1: no block; else: is its CRC right? */
	int8_t came[DCH_TRCHS];
	uint8_t block[DCH_TRCHS][(DCH_K + 7) / 8];
	/* work */
	float sig, noise;
	int8_t data[EAR_DCH_HEARD], tfci[30];   /* the data part of the slots that are heard, a value for each EAR_DCH_PIECE chips */
	struct dch_rx rx;
	union ear_dch_work *w;          /* the caller's, set after ear_dch_init(); free after a frame's end */
};

/* The scrambling code is c's from its first chip (the code number the cell gives the phone: 16 x the primary code + the PRACH's word, so
 * that the PRACH's table serves). */
void ear_dch_init(struct ear_dch *d, const struct dch_cfg *up);
/* Is slot number `slot` (0..14) of a frame at byte `at` of the ring? Returns the pilot's share of its pilot symbols' power, and sets
 * d->per from them (within +-7 kHz). Reads the ring up to byte at + 1536 step + 4. */
float ear_dch_find(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d, double at, int slot);
/* The next slot (d->at, d->slot; the ring must hold the bytes up to d->at + 2562 step + 4). true: a frame has ended: the caller goes on with ear_dch_soft(), for
 * which it no longer needs the ring, and ear_dch_end(); *w may be used for something else before. */
bool ear_dch_slot(const struct ear_code *c, const struct ear_rec *r, struct ear_dch *d);
void ear_dch_values(union ear_dch_work *w);
void ear_dch_soft(struct ear_dch *d);   /* which combination it was, its data bits to the channels' intervals */
void ear_dch_end(struct ear_dch *d);    /* the blocks of the intervals that end with frame d->cfn */
void ear_dch_skip(struct ear_dch *d);   /* that slot is not in the ring; before the frame's first one too */
/* What a frame brought, as lines of umts_line.h: say() for each. */
void ear_dch_say(const struct ear_dch *d, void (*say)(char kind, const uint8_t *data, unsigned size));
#endif
