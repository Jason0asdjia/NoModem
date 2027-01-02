/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT NR+ (ETSI TS 103 636-4, version 1.5.1): the MAC's messages and what one link remembers, for the fixed side (FT, the access point) and the
 * portable side (PT). One link. With keys all packets are ciphered and checked (mode 1, 5.9); without them none. User data goes as DLC service type 3 (part 5) without routing: one HARQ process, a piece or its
 * segment is repeated until the other side confirms it, so all arrive, once and in order. A block that could not be read is asked for anew (feedback
 * format 6). Data goes at the MCS the other side says it can read, the CQI in its answers. */
#ifndef DECT_MAC_H_
#define DECT_MAC_H_
#include <stdbool.h>
#include <stdint.h>

#include "dect_phy.h"

enum { DECT_PIECE = 1296, DECT_LONGEST = 3 };	/* bytes: an IPv6 packet of 1,280 with its headers; subslots of a packet with data: what two DAC banks hold */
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
	uint32_t sink;			/* whose configuration data there are, 0: none (Route Info IE, 6.4.3.2), and their version */
	uint8_t sequence, release;	/* release: the other side's, by its capability */
	uint16_t beacon_every;
	struct { uint8_t start, length, every, from, window; bool half; uint16_t cw_min, cw_max; } rach;	/* half: the answer's window begins half a frame after the request, else 3 subslots behind it */
	struct { uint8_t down, down_length, up, up_length, every; int16_t sfn; } share;	/* the scheduled places, from frame sfn on; -1: from the answer's */
	/* Security: the integrity's key, then the cipher's, 16 bytes each. A packet's count is its HPC and 12 bits of sequence number. */
	bool secure;
	uint8_t keys[32];
	uint32_t hpc, kept, beacon_hpc, beacon_from;	/* the highest we have used or heard; no packet of ours was ever above kept; the last beacon's, and whose it was */
	void (*keep)(struct dect_mac *m);	/* stores kept, for good, now: at a request, and at the fixed side about once an hour */
	uint64_t tx, rx, seen;		/* the last one sent, the highest heard; bit n: rx - n was heard */
	/* User data: one piece waits until it is confirmed (then waiting is 0 again); what comes goes to in(). */
	uint8_t out[DECT_PIECE];
	uint16_t waiting;
	bool routed;			/* it begins with a routing header (part 5, 5.3.4) */
	void (*in)(void *user, const uint8_t *data, int size, bool routed);
	void *user;
	uint16_t through, part;		/* bytes of it confirmed, and in the segment on its way */
	bool brief;			/* the next packet: without data, quick to build; what the other side must know goes along */
	uint8_t tight;			/* so many packets more no longer than 2 subslots: there was no time */
	bool on_way, held;		/* the segment has been in a packet; that one is out and could not be answered yet: dect_link.c sets and clears it */
	uint8_t tries, on_mcs, on_length, now;	/* the segment's packets, MCS and subslots; the MCS for the next one */
	bool refused;			/* a NACK came for it: its control field was seen */
	bool new_out, new_in, in_known, in_done;	/* the new data indications; the block of the last one was read */
	uint8_t answer, cqi;		/* to give: 1 ACK, 2 NACK; what we can read, coded */
	uint64_t number;		/* the packet's count when the segment first went out */
	uint16_t sn_out, sn_in;		/* the DLC's of the piece and the last one heard */
	uint32_t partner;		/* whom they belong to */
	uint8_t in_part[DECT_PIECE];	/* the segments heard of piece in_number */
	uint16_t in_number, in_have;
	/* Segments sent, repeated; pieces confirmed, heard; packets heard twice, not read, not made with our keys; beacons: heard (PT), sent (FT). */
	struct { uint32_t sent, again, done, heard, twice, unread, foreign, beacons; } n;
};
/* Before the first packet, at every start: kept: what keep() stored last, with these keys or others; the first time by chance. */
void dect_mac_secure(struct dect_mac *m, const uint8_t keys[32], uint32_t kept, void (*keep)(struct dect_mac *m));
/* The most user data that goes in one packet as the link is now; a longer piece goes in segments. */
int dect_mac_room(const struct dect_mac *m);
/* A packet of 2 subslots, or up to DECT_LONGEST with data: control field and block; returns the control field's type. */
int dect_mac_make(struct dect_mac *m, enum dect_what what, uint8_t control[10], uint8_t *block);
/* A control field of type 2, before its block: takes the other side's answer; good: the block could be read. */
void dect_mac_answer(struct dect_mac *m, const uint8_t *control, bool good);
/* What a packet was, if it is for us; it has changed m already, and the block. */
enum dect_what dect_mac_heard(struct dect_mac *m, int type, const uint8_t *control, uint8_t *block, int size);
#endif
