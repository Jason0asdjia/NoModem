/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NR+ (ETSI TS 103 636-4, version 1.5.1): the MAC's messages and what one link remembers, for the fixed side (FT, the access point) and the
 * portable side (PT). No security, one link. User data goes as DLC service type 3 (part 5) without routing: one HARQ process, a piece or its
 * segment is repeated until the other side confirms it, so all arrive, once and in order. A block that could not be read is asked for anew (feedback
 * format 6). Data goes at the MCS the other side says it can read, the CQI in its answers. */
#ifndef DECT_MAC_H_
#define DECT_MAC_H_
#include <stdbool.h>
#include <stdint.h>

#include "dect_phy.h"

enum { DECT_PIECE = 256 };
enum dect_what { DECT_NOTHING, DECT_BEACON, DECT_REQUEST, DECT_RESPONSE, DECT_REFUSED, DECT_DATA, DECT_RELEASE };
struct dect_mac {
	bool fixed;
	uint32_t network, device;	/* PT: network 0: that of the first beacon heard */
	uint16_t id;			/* the short one, by chance */
	uint8_t power, mcs;		/* as they are coded; mcs: of data at most */
	/* The other side, and its or our beacon: all lengths in subslots, `every` in frames. */
	bool linked;
	uint32_t peer;
	uint16_t peer_id;
	uint8_t sfn, frame_offset;
	uint16_t beacon_every;
	struct { uint8_t start, length, every, window; bool half; uint16_t cw_min, cw_max; } rach;	/* half: the answer's window begins half a frame after the request, else 3 subslots behind it */
	struct { uint8_t down, down_length, up, up_length, every; } share;	/* the scheduled places */
	/* User data: one piece waits until it is confirmed (then waiting is 0 again); what comes goes to in(). */
	uint8_t out[DECT_PIECE];
	uint16_t waiting;
	void (*in)(void *user, const uint8_t *data, int size);
	void *user;
	uint16_t through, part;		/* bytes of it confirmed, and in the segment on its way */
	bool on_way, held;		/* the segment has been in a packet; that one is out and could not be answered yet: dect_link.c sets and clears it */
	uint8_t tries, on_mcs, now;	/* the segment's packets and MCS; the MCS for the next one */
	bool refused;			/* a NACK came for it: its control field was seen */
	bool new_out, new_in, in_known, in_done;	/* the new data indications; the block of the last one was read */
	uint8_t answer, cqi;		/* to give: 1 ACK, 2 NACK; what we can read, coded */
	uint16_t number, next, sn_out, sn_in;	/* the MAC's of the piece and the next one, the DLC's of the piece and the last one heard */
	uint32_t partner;		/* whom they belong to */
	uint8_t in_part[DECT_PIECE];	/* the segments heard of piece in_number */
	uint16_t in_number, in_have;
	/* Segments sent, repeated; pieces confirmed, heard; packets heard twice, not read; beacons: heard (PT), sent (FT). */
	struct { uint32_t sent, again, done, heard, twice, unread, beacons; } n;
};
/* The most user data that goes in one packet of 2 subslots as the link is now; a longer piece goes in segments. */
int dect_mac_room(const struct dect_mac *m);
/* A packet of 2 subslots: control field and block; returns the control field's type. */
int dect_mac_make(struct dect_mac *m, enum dect_what what, uint8_t control[10], uint8_t *block);
/* A control field of type 2, before its block: takes the other side's answer; good: the block could be read. */
void dect_mac_answer(struct dect_mac *m, const uint8_t *control, bool good);
/* What a packet was, if it is for us; it has changed m already. */
enum dect_what dect_mac_heard(struct dect_mac *m, int type, const uint8_t *control, const uint8_t *block, int size);
#endif
