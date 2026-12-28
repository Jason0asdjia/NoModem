/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The ear of the cell: a phone's random access and its dedicated channel (ear_dch.h) heard in the 16 MS/s capture (receive only). Written from 3GPP
 * TS 25.211 (5.2.2.1, 7.3), 25.212 (4.2) and 25.213 (4.3). Nothing is allocated. The caller says where the phone's chips lie: the phone takes its time
 * from the cell's downlink. Chip sums are packed: I x 65536 + Q; such words add and negate as numbers, after 8 of them the halves are taken apart. */
#ifndef EAR_H_
#define EAR_H_
#include <stdbool.h>
#include <stdint.h>
#include "wcdma.h"

enum {
	EAR_SEG = 512,                /* a knock (random access preamble) in pieces: the phase is kept inside a piece (133 us), the pieces add by power */
	EAR_SEGS = 4,                 /* so many of its 8 are used */
	EAR_SLOTS = 30,               /* a message's */
	EAR_TB = 360,                 /* largest transport block (the other is of 168 bits); CRC 16, 8 tail bits */
	EAR_NDATA = 1200,             /* data symbols of 64 chips in a message */
	EAR_STEPS = EAR_TB + 24,
};
#define EAR_KNOCK 5.5f                /* a knock's ratio is above this */

/* ---- the recorder: what the receive stream gives, kept as a ring of bytes: three samples summed into one (5.33 MS/s: the 3.84 Mcps signal and its
 * roll-off fit; 1.39 bytes a chip), I in the byte's upper four bits and Q in the lower four, on a scale whose steps grow (sign and 3 bits: 0.33 to
 * 10 times the noise). Byte number j, counted from the stream's start, lies at place j modulo `total`. ------------------------------------------ */
#define EAR_BYTE (25.0 / 18.0)        /* bytes a chip */
struct ear_rec {
	uint8_t ti[3 * 1024], tq[3 * 1024]; /* the sum of three fields (10 bits each, sign bit turned) -> the byte's I half, its Q half */
	uint32_t pw[256];                   /* a byte's power, in (unit / 2)^2 */
	uint8_t *seg[2];                    /* the ring: two pieces of memory */
	uint32_t len[2], total;
	uint32_t at, count;                 /* where the next byte goes; bytes since the start */
	uint32_t acc_i, acc_q, have;        /* an unfinished sum */
	uint32_t sum, n, run0, runs;        /* this run of the stream: power of every fourth byte; count at its start */
	uint32_t trig, loud;                /* the count at the start of the first loud run; loud runs in a row */
	bool rose;                          /* a message is on */
	float floor, last;                  /* the level: a run's mean power */
};
extern const int16_t ear_value[16];         /* a half-byte's value, in half steps */
/* The level of n words: the noise's rms on one axis of the sums of three samples (offset taken out), as the scale's step; the offset of one
 * sample in 1/16 steps. */
float ear_rec_level(const uint32_t *w, int n, int *dc_i, int *dc_q);
/* The ring's memory is set by the caller; it begins empty. */
void ear_rec_init(struct ear_rec *r, float unit, int dc_i, int dc_q);
void ear_rec_put(struct ear_rec *r, const uint32_t *w, uint32_t n);     /* n words of the stream, in time order, in as many calls as it takes */
/* n chip sums half a chip apart, from byte `at` (a fraction: where a chip begins); step: bytes a chip. */
void ear_rec_front(const struct ear_rec *r, double at, double step, int n, int32_t *e);
/* For an ear that hears all the time. After each run of the stream (0.512 ms); true: a phone's 20 ms message has begun, at trig: a knock cannot make more than
 * 4 runs loud, 5 in a row are a message. It is over, and the next may begin, 20.6 ms after trig. */
bool ear_rec_run(struct ear_rec *r);
/* The cheap look of an ear that sleeps: the level of n words as ear_rec_put() would find it, from every 32nd word's sum of three alone. Adds the
 * powers to *sum and returns how many. */
uint32_t ear_rec_look(const struct ear_rec *r, const uint32_t *w, uint32_t n, uint32_t *sum);
void ear_rec_skip(struct ear_rec *r, const uint32_t *w, uint32_t n);    /* words that are not kept: the count of bytes goes on exactly as if they were */
void ear_rec_blank(struct ear_rec *r, uint32_t m);                      /* the m bytes before the next one are set to nothing */

/* ---- the knock ------------------------------------------------------------------------------------------------------ */
struct ear_code {
	struct wcdma_prach p;
	int16_t pre[EAR_SEGS][16][EAR_SEG / 16];        /* the knock's c1 as 0 or -1, [piece][chip mod 16][32] */
};
void ear_code_init(struct ear_code *c, unsigned n);
struct ear_hit {
	int sig, at;                  /* signature 0..15; half-chips after e[0] */
	float ratio;                  /* its power against the mean of signatures 8 to 15, which nobody uses (the noise) */
	float hz;                     /* carrier offset, within +-3.7 kHz */
};
/* Knocks that begin at e[0], e[1], .. e[count - 1] (half a chip apart; e holds 1024 EAR_SEGS + count values): the strongest of signatures 0 to 7.
 * mine (or NULL): in the same pass the strongest of the one signature `own`, which may lie under a stronger knock of another at the same place. */
void ear_prach(const struct ear_code *c, const int32_t *e, int count, struct ear_hit *hit, int own, struct ear_hit *mine);

/* ---- the 20 ms message, one block of 168 or 360 bits ------------------------------------------------------------- */
struct ear_sym {                                /* its symbols, slot by slot */
	float zc[10 * EAR_SLOTS][2];            /* control */
	int16_t zd[EAR_NDATA][2];               /* data: a quarter of the sums (the noise is 60 of these steps then, or 30: thin) */
	uint32_t inner;                         /* the signature's 16 chips, 1: -1 */
	int8_t outer[16];                       /* the control code's sign for each 16 chips */
};
struct ear_desk {                               /* work space of one slot: */
	uint8_t tmp[3600];                      /* its bytes, */
	int32_t pk[256];                        /* a byte's value, I x 65536 + Q */
};
struct ear_msg {
	uint8_t block[(EAR_TB + 7) / 8];        /* first bit = top bit of block[0] */
	int size;                               /* the block's bits: 168 or 360, as the TFCI says */
	float snr_db, hz;                       /* the pilot over the noise, a control symbol (256 chips); the carrier's offset (within +-7 kHz) */
	int8_t coded[2 * EAR_STEPS];            /* the soft bits */
};
enum { EAR_TRACE = 33 * EAR_STEPS };            /* the decoder's work space: its choices, the bits */
/* Slot by slot (s = 0 .. 29) while the ring fills: the message with signature sig whose first chip begins at byte `at`; the ring must hold the bytes
 * to at + 2560 (s + 1) step + 2. thin: from a quarter of the chips, in a third of the time: 6 dB are given away, blocks of 168 bits only. */
void ear_rach_slot(const struct ear_code *c, const struct ear_rec *r, double at, double step, int sig, int s, struct ear_sym *m, struct ear_desk *d);
void ear_rach_thin(const struct ear_code *c, const struct ear_rec *r, double at, double step, int sig, int s, struct ear_sym *m, struct ear_desk *d);
void ear_rach_soft(struct ear_sym *m, struct ear_msg *out);     /* then: the soft bits; m is not needed any more: trace may lie over it */
int ear_rach_end(struct ear_msg *m, uint8_t trace[EAR_TRACE]);  /* and the block: is its CRC right? */

/* ---- the cell's own time, from its downlink, for an ear on a board of its own (ear_sync.c) ------------------------------- */
struct ear_cell { double t; int slot; float ratio, hz; };   /* a slot's start in samples of the capture, its number, the best against the second, the carrier */
struct ear_work { uint32_t w[4400]; int32_t e[2048]; };     /* one piece of the capture at a time */
/* The cell in a stored capture of `samples` words, where copy() reads; t_slot: a slot's start (1/12 sample), hz: the carrier's offset to a few kHz.
 * zi, zq: a frame of the cell's scrambling code. false: too short. */
typedef void ear_copy_fn(const void *capture, uint32_t from, uint32_t count, uint32_t *out);
bool ear_sync_find(const uint32_t *zi, const uint32_t *zq, ear_copy_fn *copy, const void *capture, uint32_t samples, int64_t t_slot, float hz, struct ear_work *wk, struct ear_cell *out);
#endif
