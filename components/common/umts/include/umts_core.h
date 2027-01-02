/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 3G cell above the radio, for one phone each struct umts_core: RRC in CELL_FACH and a core network in small, both sides of it (location updating,
 * attach, 3G's authentication, one IPv4 session, texts, a call). Unknown cards are refused, integrity is always on, the cipher (UEA1) if the owner wants
 * it and the phone can. What the cell gives out is LTE's struct tower_net (tower_attach.h; tac is the location area; post: numbers and texts).
 * No heap, no radio, no clock, no log. now: free running milliseconds. */
#ifndef UMTS_CORE_H_
#define UMTS_CORE_H_
#include "tower_attach.h"
#include "umts_cc.h"
#include "umts_link.h"
#include "umts_nas.h"

/* A card and what the core remembers of its phone between connections. */
struct umts_sub {
	struct tower_sub card;
	bool here[2];			/* known to the circuits' side, attached to the packets' */
	uint8_t nsapi, ti;		/* its data session; 0: none */
	uint8_t ref, pages;		/* its last text's reference; pages in a row */
	char caller[UMTS_NUMBER];	/* a call waits for it, from this number (umts_core_call()); "": none */
	uint32_t paged;			/* when it was called last */
	uint64_t proven;		/* after the highest count it has answered rightly: never go below it again */
};

enum umts_core_state { UMTS_FREE, UMTS_CONNECTING, UMTS_OPEN, UMTS_CLOSING, UMTS_GONE };
enum { UMTS_SIGN_IN_MS = 20000, UMTS_QUIET_MS = 3000, UMTS_DATA_MS = 30000, UMTS_CALL_MS = 3600000 /* a call: the owner ends one that is lost */ };	/* silence before the release: in a sign-in, after it, with a data session */

/* One side's sign-in. */
enum umts_step { UMTS_NOTHING, UMTS_IDENTITY, UMTS_TURN /* wait until the other side's challenge is answered */, UMTS_AUTH, UMTS_KEYS /* wait for our turn to change keys */, UMTS_SECURITY, UMTS_ACCEPTED /* wait for its thanks */, UMTS_DONE };
struct umts_side {
	uint8_t step, request;		/* request: the message that began it */
	uint8_t who, ksi, failures;
	bool served;			/* the phone's own text is done: it has confirmed our report */
	bool asked, secure;
	uint8_t rand[16], xres[8], ik[16], ck[16];
};

struct umts_core {
	/* Set by the owner in each, kept by umts_core_init(). */
	umts_uia uia;
	umts_uea uea;			/* NULL: the cell orders no cipher */
	void (*random)(void *to, size_t size);
	uint8_t big;			/* data in blocks of 1: 360 bits, 2: 488; a phone that refuses them gets the next smaller ones. SIB5 announces them all */
	bool fast;			/* set by the owner at any time: a packet bearer that is set up now gets a dedicated channel.
					 * link.fast: it has it. Its blocks: umts_link_data(), umts_core_data() */
	bool on_dch;			/* to read: this one is on a dedicated channel. Its other bearers' blocks are then those of umts_dch.h: the owner turns
					 * them, and gives the phone's back as RACH blocks */
	bool call_off;			/* set by the owner at any time: no channel for a call now (it is taken, or the cipher is on: speech has none here) */
	uint8_t call;			/* to read: enum umts_call; */
	bool speech;			/* its bearers are set up, or being set up: the owner sends and reads the speech frames (dch.h) */
	char dialled[UMTS_NUMBER];	/* the number the phone called */
	/* To read. */
	uint8_t state;
	uint8_t cause;			/* why the last phone was refused (24.008) */
	uint8_t strangers;		/* refused because the card is none of ours */
	uint8_t refused;		/* the phone refused the dedicated channel for packets: its cause + 1 (25.331 10.3.3.13) */
	struct umts_side side[2];
	struct umts_link link;
	/* Inside. */
	const struct tower_net *net;
	struct umts_sub *subs;
	uint8_t count, turn;
	uint16_t serial;		/* the last C-RNTI given */
	struct umts_identity who;
	uint32_t security;		/* the phone's algorithms */
	uint8_t transaction, repeats;
	uint8_t call_head;		/* the call's transaction, as we name it */
	int8_t changing;		/* the side whose security command is out, or -1 */
	bool texting;			/* its text is out, the report is not here yet */
	bool modify;			/* ... and changes keys that are in use */
	uint8_t pdp[3], pdp_dns;	/* its session's request: TI, NSAPI, SAPI; whether it asks for a DNS server */
	uint32_t heard, sent;		/* when: its last block; the last setup or release */
};

void umts_core_init(struct umts_core *cores, unsigned n, const struct tower_net *net, struct umts_sub *subs, unsigned count);
/* A decoded RACH block. All n connections belong to one cell and one task. */
void umts_core_rx(struct umts_core *cores, unsigned n, const uint8_t block[UMTS_BLOCK], uint32_t now);
/* The next FACH block; false: nothing to send. To be asked every 10 ms: the clock runs in here. */
bool umts_core_tx(struct umts_core *cores, unsigned n, uint32_t now, uint8_t block[UMTS_BLOCK]);
void umts_core_release(struct umts_core *c, uint32_t now);
void umts_core_data(struct umts_core *c, const uint8_t *pdu, uint32_t now);	/* a block of DCH_UP bytes from the packets' dedicated channel */
void umts_core_lost(struct umts_core *c, uint32_t now);				/* the phone on it is gone: the connection ends, on the common channel */
/* A call for the phone with this number, from that one: it is paged, asked (SETUP) and rings. 0, -ENOENT: none of our cards, -EBUSY: there is a call. */
int umts_core_call(struct umts_core *c, const char *to, const char *from);
void umts_core_hangup(struct umts_core *c);	/* the far end ends this connection's call, or gives up calling */
/* A text from the cell's console for the card with this number, wherever its phone is (sms.h: it waits in the card's box). 0, or nr_post_text()'s error. */
int umts_core_text(struct umts_core *c, const char *to, const char *text);
/* A phone that is to be called now, or NULL; block: for the PCH at its next occasion. To be asked every frame, when no other call waits. */
const char *umts_core_page(struct umts_core *cores, unsigned n, uint32_t now, uint8_t block[30]);
#endif
