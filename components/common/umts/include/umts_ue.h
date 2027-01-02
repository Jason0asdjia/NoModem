/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The 3G phone above the radio, in CELL_FACH: from the connection request to location updating, attach and one IPv4 session. Decoded FACH blocks in, RACH
 * blocks out; no heap, no radio, no clock, no log. now: free running milliseconds. All calls from one task. */
#ifndef UMTS_UE_H_
#define UMTS_UE_H_
#include "s3_lte_nas.h"		/* the soft SIM */
#include "umts_cc.h"
#include "umts_link.h"
#include "umts_nas.h"

enum umts_ue_state { UMTS_UE_IDLE, UMTS_UE_ASKING, UMTS_UE_CONNECTED, UMTS_UE_UPDATING /* cell update */, UMTS_UE_LEAVING };
struct umts_ue_side {
	bool registered, asked;		/* asked: its request is out in this connection */
	bool proven, secure;		/* the network has answered for the new key; it is in use */
	uint8_t cause;			/* refused: the network's cause; 20, 21: it did not prove itself, its count did not fit */
	uint8_t doubts;			/* challenges in a row that were not right; at three the cell is taken for a false one and left (24.008 4.3.2.6.1) */
	uint8_t ksi, ik[16], ck[16], tmsi[4];
};
struct umts_ue {
	/* Set by the owner, kept by umts_ue_init(). */
	umts_uia uia;
	umts_uea uea;			/* NULL: "no cipher" is all we can */
	void (*ip_in)(void *context, const uint8_t *ip, size_t size);
	struct nr_inbox *inbox;		/* the texts that come; NULL: none are read */
	void *context;
	bool dch;			/* it can have a dedicated channel for packets (its owner then turns umts_link_data()'s blocks); else it refuses one */
	const char *apn;		/* length-prefixed labels ("\3lab"), NULL: the network's own choice */
	/* To read. */
	uint8_t state;
	uint8_t failures;		/* connections that did not come about */
	bool dedicated;			/* the cell's connection setup was for a dedicated channel: not taken */
	uint8_t refusals;		/* challenges that were not right, of both sides together */
	uint8_t text_state;		/* the last text sent: enum nr_text_kind: _MESSAGE on its way, _REPORT delivered, _FAILED */
	bool mute;			/* the data bearer's setup was not whole: what comes on it is dropped (as one commercial phone seems to do) */
	uint8_t call;			/* enum umts_call */
	uint8_t call_cause;		/* why the last call ended or was refused (24.008 10.5.4.11; 0: not said) */
	bool speech;			/* the call's bearers are set up, on its dedicated channel: the owner turns their blocks (umts_dch.h) and has the speech frames */
	char caller[UMTS_NUMBER];	/* who called us last */
	bool online;			/* a data session, its address and bearer */
	uint8_t ip[4], dns[4];
	struct umts_ue_side side[2];
	struct umts_link link;
	/* Inside. */
	struct umts_pdu store[UMTS_PDUS], in[UMTS_RX_PDUS];
	uint8_t work[UMTS_SDU];
	const struct s3_softsim_profile *sim;
	struct s3_softsim_sequence *sequence;
	uint8_t plmn[3], area[2];
	struct umts_identity who;
	uint16_t route;
	uint8_t want, tries, numbers;	/* want: 1 circuits, 2 packets, 4 data; numbers: of this connection's circuit messages */
	uint8_t size, text[190], ref;	/* the text that is to go */
	bool passing;			/* the text that failed may go again, as it was, after a few seconds; the owner clears it if it gives up */
	char dial[UMTS_NUMBER];		/* the number that is to be called; "": none */
	uint8_t call_head;		/* the call's transaction, as we name it */
	bool session;			/* the network has our session, perhaps without its bearer */
	uint32_t at;			/* the last request, or update */
};

void umts_ue_init(struct umts_ue *u, const struct s3_softsim_profile *sim, struct s3_softsim_sequence *sequence);
void umts_ue_cell(struct umts_ue *u, int mcc, int mnc, int mnc_digits, unsigned area);	/* from its system information */
enum { UMTS_WANT_CS = 1, UMTS_WANT_PS = 2, UMTS_WANT_DATA = 4, UMTS_WANT_TEXT = 8, UMTS_WANT_ANSWER = 16 /* we were called */, UMTS_WANT_CALL = 32 };
int umts_ue_start(struct umts_ue *u, unsigned want, uint32_t now);	/* sign in, open the data session; at any time. -EACCES: refused before */
void umts_ue_rx(struct umts_ue *u, const uint8_t block[UMTS_BLOCK], uint32_t now);
bool umts_ue_tx(struct umts_ue *u, uint32_t now, uint8_t block[UMTS_BLOCK]);	/* the next RACH block; the clock runs in here */
int umts_ue_send_ip(struct umts_ue *u, uint8_t *ip, size_t size);	/* 0, -EAGAIN, -EMSGSIZE, -ENOTCONN: umts_ue_start(UMTS_WANT_DATA) first */
void umts_ue_lost(struct umts_ue *u, uint32_t now);	/* the cell was out of reach and is back: cell update */
/* A call to this number; one that comes is answered at once. 0, -EBUSY, -ENOTCONN. umts_ue_hangup(): ours ends it. */
int umts_ue_call(struct umts_ue *u, const char *number, uint32_t now);
void umts_ue_hangup(struct umts_ue *u);
/* Part 0 and so on of a text; number NULL: "there is room again". 0, -EBUSY, -ENOENT: no such part, -ENOTCONN: not registered with the circuits' side */
int umts_ue_send_text(struct umts_ue *u, const char *number, const char *text, unsigned part, uint32_t now);
bool umts_ue_paged(struct umts_ue *u, const uint8_t block[30], uint32_t now);	/* a block of the PCH; true: it was for us, we come */
void umts_ue_leave(struct umts_ue *u);			/* detach, switched off */
#endif
