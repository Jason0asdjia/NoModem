/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 3G's RRC messages of a sign-in in CELL_FACH, of one data bearer and of a call's bearers on a dedicated channel (TS 25.331, release 99 forms),
 * written and read. Each message is described once, for the phone and the cell, for both directions. */
#ifndef UMTS_RRC_H_
#define UMTS_RRC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "turns.h"

/* A message's number: its channel's, and its place in the channel's CHOICE. */
enum { UMTS_UL_CCCH = 0, UMTS_DL_CCCH = 32, UMTS_UL_DCCH = 64, UMTS_DL_DCCH = 96 };
enum umts_rrc_kind {
	UMTS_CELL_UPDATE = UMTS_UL_CCCH, UMTS_REQUEST,
	UMTS_REJECT = UMTS_DL_CCCH + 1, UMTS_RELEASE_CCCH, UMTS_SETUP,
	UMTS_INITIAL_TRANSFER = UMTS_UL_DCCH + 5, UMTS_BEARER_COMPLETE = UMTS_UL_DCCH + 15, UMTS_BEARER_FAILURE, UMTS_RELEASE_COMPLETE,
	UMTS_SETUP_COMPLETE, UMTS_SECURITY_COMPLETE = UMTS_UL_DCCH + 20, UMTS_SECURITY_FAILURE, UMTS_UPLINK_TRANSFER = UMTS_UL_DCCH + 27, UMTS_MOBILITY_CONFIRM,
	UMTS_CELL_UPDATE_CONFIRM = UMTS_DL_DCCH + 3, UMTS_DOWNLINK_TRANSFER = UMTS_DL_DCCH + 5, UMTS_PAGING2 = UMTS_DL_DCCH + 9,
	UMTS_BEARER_SETUP = UMTS_DL_DCCH + 14, UMTS_RELEASE, UMTS_SECURITY_COMMAND, UMTS_SIDE_RELEASE /* of one side's signalling connection */,
};
enum { UMTS_CS, UMTS_PS };			/* the core network's two sides ("domains") */
enum { UMTS_CELL_DCH, UMTS_CELL_FACH };		/* RRC-StateIndicator */
enum { UMTS_CAUSE_DATA = 2, UMTS_CAUSE_REGISTRATION = 12 };	/* EstablishmentCause */
enum { UMTS_SAME_SERVICE_AREA = 4 };		/* CellUpdateCause: back in the service area */
enum { UMTS_CCCH_BITS = 166 };			/* a message on the RACH's common channel, with its padding */
enum { UMTS_SRB_CMD = 2, UMTS_SRB_NAS = 3, UMTS_SRB_LOW = 4 /* text messages: "SAPI 3" */, UMTS_RB_DATA = 5 };	/* bearers: 0, 1 without acknowledgements, 2 to 4 with, 5 packets */

/* The dedicated channel: the cell's primary scrambling code; the phone's long scrambling code (the PRACH's number: the ear's table serves).
 * The downlink codes (dch.h) are free beside the common channels: wcdma_dl.c. */
enum { UMTS_PSC = 173, UMTS_UL_CODE = 16 * UMTS_PSC };

/* What the bearers of UMTS_SETUP and UMTS_BEARER_SETUP say, and both ends do. */
enum { UMTS_WINDOW = 32, UMTS_POLL_MS = 300, UMTS_STATUS_MS = 200, UMTS_TRIES = 40, UMTS_FAST_WINDOW = 256, UMTS_FAST_POLL_MS = 120 /* the cell's */, UMTS_FAST_STATUS_MS = UMTS_TURNS ? 100 : 50 /* bearer 5 on a dedicated channel, down; both ways; an answer takes 0.1 s on one board: asked sooner, all would be sent twice */ };

struct umts_identity { uint8_t bits, raw[12]; };	/* "initial UE identity" as it is in the message: the answer names the same bits */
struct umts_rrc {
	uint8_t kind, transaction;
	bool speech;			/* bearer setup: the three bearers of a call (dch.h), to the dedicated channel */
	bool fast;			/* bearer setup: the packets' bearer on a dedicated channel */
	uint8_t big;			/* bearer setup: which block size of SIB5 on the RACH: 0, 1, 2: 168, 360, 488 bits */
	bool deaf;			/* read, bearer setup: one with which a commercial phone drops all packets down: see bearer_setup() */
	uint8_t cause;			/* establishment, cell update, release, reject, failure */
	uint8_t domain, state, wait_s, rab;	/* rab: the data bearer's NSAPI */
	bool rlc_error;			/* cell update: bearers 2 to 4 are beyond repair */
	bool modify, integrity;		/* security command: change keys, not start; what it brings */
	uint8_t ciphering;		/* ... 0: nothing about ciphers, else 1 + the algorithm (UEA0, UEA1) */
	uint8_t at[5];			/* ... and its answer: from which RRC number on the new key holds, a bearer */
	uint8_t bearers;		/* ... and its answer: whose blocks change cipher, a bit each; bit 0: one we do not have, or one named twice */
	uint16_t cipher_at[UMTS_RB_DATA + 1];	/* ... from which RLC number on */
	uint16_t crnti;
	uint32_t urnti, fresh, start[2];	/* start: in "bearer complete" the packets' one is the new bearer's */
	uint32_t security;		/* the phone's ciphers << 16 | integrity algorithms */
	uint16_t route;			/* initial transfer: IDNNS, 10 bits */
	struct umts_identity who;
	const uint8_t *nas;		/* write: the message; read: NULL, see umts_rrc_nas() */
	uint16_t nas_bit, nas_size;
};

/* sealed: with room for the integrity check (umts_link.h fills it in). The bytes, or -ENOSPC. */
int umts_rrc_write(const struct umts_rrc *r, bool sealed, uint8_t *out, size_t capacity);
/* channel: UMTS_UL_CCCH ... 0, -EBADMSG, or -ENOTSUP: kind and nothing else is known. Later releases' additions are stepped over. */
int umts_rrc_read(unsigned channel, const uint8_t *msg, size_t bits, struct umts_rrc *r);
uint8_t *umts_rrc_nas(uint8_t *msg, const struct umts_rrc *r);	/* the NAS message, moved in place to a byte border */
void umts_rrc_imsi(const char *imsi, struct umts_identity *who, uint16_t *route);
#endif
