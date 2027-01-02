/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NR+: one side of a link on the air, fixed (FT) or portable (PT): who sends when. Packets out are 2 subslots long, with much data 3, packets in 2 to 4.
 * The fixed side's frames go in pairs, for the time reading and building takes: the even one has the beacon (every tenth), a place up and one down;
 * the odd one the random access and its answers. */
#ifndef DECT_LINK_H_
#define DECT_LINK_H_
#include "dect_mac.h"
#include "esp_sdr/esp_sdr_rx.h"

struct dect_link {
	struct dect_mac mac;
	int32_t khz, ppb;		/* the channel; the crystal's correction in force (dect_air_start()) */
	volatile int32_t wanted;	/* the same by now: set while it runs, the fixed side tunes to it (the portable one follows its partner) */
	float residual_hz;		/* the LO above the channel */
	void *work;			/* DECT_WORK */
	int16_t *room;			/* twice DECT_ROOM */
	/* Before each packet is built, about every 20 ms: may put data into mac.out (its size into mac.waiting), print, set stop. */
	void (*poll)(struct dect_link *l);
	bool stop, load;		/* load: a packet in every place, also an empty one */
	/* The other side's time by our clock: frame `base` begins at t0, a frame lasts 2400000 (1 + slip / 10^9) cycles. */
	uint64_t t0;
	uint32_t base, frame;
	int32_t slip;
	int seen;			/* packets in the mean `hz` */
	uint32_t tuned;			/* the frame of the last tune */
	float hz, late_us, level, snr, quiet;	/* what was heard last: the carrier above the LO, the start against its time, counts rms, dB; the quietest place */
	struct { uint32_t sent, late, busy, tries, links, drops, bad, missed, tunes; } n;	/* packets sent, all kinds; not sent, too late; channel busy; requests; links made and lost; packets not read; beacons not heard in their place; our LO set anew */
	struct dect_send out;
	struct dect_heard in;
	int saw, holes;			/* since the last request: read() came how far, bit by bit; samples looked at that nobody wrote */
	int latest;			/* the last sample of it where to look for a beginning */
	int words[3], tail;		/* waiting in the DAC banks; what bank 1's packet has in bank 2 */
	bool piece;			/* bank 1 has user data */
	float usual, doubt;		/* dB: the other side's SNR over time, and what we take off it */
	int window, pass;		/* the random access's back-off, in possible starts */
};
void dect_link_fixed(struct dect_link *l);
/* seconds: how long to search on this channel. false: nothing found, or stopped. Else it stays until the link is lost or stopped. */
bool dect_link_portable(struct dect_link *l, int seconds);

/* The radio (dect_air.c; on the PC the test's). Times in cycles of the calling core. */
uint64_t dect_air_now(void);
int dect_air_hear(uint64_t at, int count, const uint32_t **words, uint64_t *first);	/* the first word's time; -ETIME: too late */
int dect_air_long(uint64_t at, struct esp_sdr_rx_span *all);	/* ESP_SDR_RX_SPAN_MAX samples without a gap, over all three banks */
void dect_air_clear(void);	/* DECT_AIR_NONE into banks 1 and 2, for the next dect_air_long(): what was sent from there must not pass for a signal */
int dect_air_send(int bank, int words, int tail, uint64_t at);	/* tail: words in the next bank, DECT_AIR_HOLE later. 0: it went out */
extern int32_t dect_air_spare_us;	/* the least time that was left before a packet, after the turn; below 0: too late */
#define DECT_AIR_NONE 0xa5a0055aU		/* no sample looks like this */
enum { DECT_AIR_HOLE = 14 };		/* words of silence between two banks */
uint32_t *dect_air_bank(int bank);	/* 1, 2: free but while they are sent and in dect_air_long(); 0 is where captures go */
void dect_air_wait(uint64_t until);
/* Tunes; the core that calls the others. gain: the receiver's, step: 0 to 17. 0, or what the driver says. */
int dect_air_start(int32_t khz, int32_t ppb, int gain, int step, float *residual_hz);
int dect_air_tune(int32_t ppb, float *residual_hz);	/* another correction for the crystal, 5 ms */
#endif
