/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 3G's layer 2 of one connection in CELL_FACH, the same code for both ends: MAC headers of RACH and FACH (TS 25.321), RLC transparent,
 * unacknowledged and acknowledged (25.322), its cipher, and the integrity protection of the RRC messages in it (25.331 8.5.8, 8.5.10). No heap, no clock of its own. */
#ifndef UMTS_LINK_H_
#define UMTS_LINK_H_
#include "umts_rrc.h"

/* A transport block: RACH 20 ms, FACH 10 ms (SIB5), 168 bits; or 360 or 488, for bearer 5 alone and only when both ends were told ("big": 1, 2).
 * 488 is the longest that every phone must take (25.306 5.2: all of a 12 kbps one's values, 640 bits at once; 25.212: one code block). Of the RACH's common
 * channel the last 166 bits count. In memory it has always UMTS_BLOCK bytes, the last one is its size in bytes; any that cannot be means UMTS_SMALL. */
enum { UMTS_SMALL = 21, UMTS_MID = 45, UMTS_BIG = 61, UMTS_BLOCK };
static inline unsigned umts_block_size(const uint8_t *block) { return block[UMTS_BIG] > UMTS_SMALL && block[UMTS_BIG] <= UMTS_BIG ? block[UMTS_BIG] : UMTS_SMALL; }
static inline unsigned umts_size(unsigned big) { return big == 0 ? UMTS_SMALL : big == 1 ? UMTS_MID : UMTS_BIG; }
enum { UMTS_MAC_HEAD = 3, UMTS_PDU = UMTS_BIG - UMTS_MAC_HEAD /* the longest RLC block */ };
enum { UMTS_RBS = 6, UMTS_SRBS = 5 };
#ifndef UMTS_PDUS
#define UMTS_PDUS 64			/* RLC blocks (16 bytes of a message) in store for what goes out, for all bearers together, and for all of a cell's phones. Our phone: 64, so its longest message
				 * or packet, either way, is UMTS_SDU = 768 bytes; a longer one is dropped */
#endif
#ifndef UMTS_RX_PDUS
#define UMTS_RX_PDUS (UMTS_PDUS + 16)	/* ... for what comes in, for all of a cell's phones: the longest message and a window behind it, or the link may stand still */
#endif
#ifndef UMTS_BODY
#define UMTS_BODY 58			/* UMTS_PDU, the longest block in store; 82 where bearer 5 may be on a dedicated channel (dch.h: DCH_DOWN) */
#endif
enum { UMTS_SRB_PDUS = 16, UMTS_SDU = 16 * ((UMTS_PDUS < 128 ? UMTS_PDUS : 128) - UMTS_SRB_PDUS) };	/* blocks that packets leave to the signalling; the longest message */

/* TS 33.102's f9 (UIA1), 32 bits: over bits of msg. down: the DIRECTION bit. */
typedef uint32_t (*umts_uia)(const uint8_t ik[16], uint32_t count, uint32_t fresh, bool down, const uint8_t *msg, size_t bits);

/* f8 (UEA1): data changed in place. bearer: its number - 1. */
typedef void (*umts_uea)(const uint8_t ck[16], uint32_t count, unsigned bearer, bool down, uint8_t *data, size_t bits);

struct umts_pdu { uint16_t sn; uint8_t of /* whose: umts_link.id; 0: free */, rb, size, tries; bool again : 1, missing : 1, open : 1 /* in: deciphered */; uint8_t body[UMTS_BODY]; };
struct umts_rb {
	uint16_t built, sent, acked;	/* out: the next number to give; to send first; the lowest without an answer. Modulo 4096, UM 128 */
	uint16_t next, high, taken;	/* in: lowest missing, highest seen + 1; the first block not yet given on in full */
	uint8_t done;			/* length fields of that block already used */
	bool lost;			/* UM: wait for a message's beginning */
	bool polled, reset_ack, moved;	/* owing a status; owing the answer to a reset; to a move of the window, with this number: */
	uint8_t at;
	uint8_t reset;			/* the last reset's number + 1 */
	uint32_t poll_at, status_at;	/* when the last block, the last status went out */
};
struct umts_seal { uint32_t hfn; uint8_t sn, key, at; bool seen, turning; };	/* COUNT-I = hfn << 4 | sn; turning: the new key holds from number at on */
struct umts_integrity {
	bool on;
	uint8_t newest;			/* of the keys */
	uint32_t fresh;
	uint8_t ik[2][16];
	struct umts_seal out[UMTS_SRBS], in[UMTS_SRBS];
};
/* COUNT-C = hfn << 7 or 12 | sn, of the last block; turns: so many changes are still to come, next[] holds from number at[] on. Two, because a phone may
 * put its change some blocks ahead ("a suitable value"), and the other side's command is there before it is reached. */
struct umts_count { uint32_t hfn; uint16_t sn, at[2]; uint8_t key, next[2], turns; };
struct umts_cipher {				/* a key's number: 0 none (UEA0), 1, 2 the circuits' side's, 3, 4 the packets': an old and a new one each */
	uint8_t key[2];				/* each side's newest */
	uint8_t ck[4][16];
	struct umts_count out[UMTS_RBS], in[UMTS_RBS];
};
struct umts_link {
	bool net;			/* the cell's end */
	bool hold;			/* key change under way: nothing but bearer 2 may go out (25.331 8.1.12) */
	bool failed;			/* the other end does not answer any more */
	bool data;			/* bearer 5 is there */
	uint8_t big;			/* its blocks: umts_size() */
	bool fast;			/* it has a dedicated channel for itself, with blocks of DCH_UP and DCH_DOWN bytes (dch.h) and no MAC header: umts_link_data() */
	uint16_t crnti;
	uint32_t urnti;
	bool by_urnti;			/* cell: bearer 1 names the phone by its U-RNTI: it has no C-RNTI just now */
	umts_uia uia;
	umts_uea uea;			/* NULL: no cipher */
	struct umts_integrity seal;
	struct umts_cipher cipher;
	/* Called with every message, in order; it may change its bytes and send. */
	void (*deliver)(void *context, unsigned rb, uint8_t *sdu, size_t size);
	void *context;
	struct umts_rb rb[UMTS_RBS];
	struct umts_pdu *tx;		/* [UMTS_PDUS], the owner's; links with other ids may share it. From here on umts_link_reset() leaves all as it is, but for the blocks */
	uint8_t id;			/* the owner's: not 0 */
	struct umts_pdu *rx;		/* [UMTS_RX_PDUS], the same */
	uint8_t *work;			/* [UMTS_SDU]: a message that is put together; the owner's, shared too, free outside of umts_link_rx() */
};

/* uia, uea, deliver, context, tx and id stay, and the cell's bearer 0, one stream for all phones; all else is as new. */
void umts_link_reset(struct umts_link *l, bool net);
/* A message into the queue, sealed when protection is on (then written so: umts_rrc_write()). Bearer 0: cell only. 0, -EAGAIN (full), -EMSGSIZE. */
int umts_link_send(struct umts_link *l, unsigned rb, uint8_t *msg, size_t size);
bool umts_link_tx(struct umts_link *l, uint32_t now, uint8_t block[UMTS_BLOCK]);	/* the next block; false: nothing */
size_t umts_link_data(struct umts_link *l, uint32_t now, uint8_t pdu[UMTS_BODY]);	/* fast: the next RLC block of bearer 5; its size, 0: nothing */
bool umts_link_busy(const struct umts_link *l, unsigned rb);	/* a message is not sent, or not acknowledged */
bool umts_link_room(const struct umts_link *l, size_t size);	/* a packet of this size may come for bearer 5: the last one is nearly out */
bool umts_link_owes(const struct umts_link *l);			/* a status or a reset's answer waits */

/* A block's MAC header. rb 0: the common channel; else the bearer and the phone's name. false: none for us (broadcast), or broken. */
struct umts_mac { uint8_t rb, size; bool by_urnti; uint32_t name; uint8_t pdu[UMTS_BODY]; };
bool umts_mac_read(bool down, const uint8_t block[UMTS_BLOCK], struct umts_mac *m);
void umts_mac_common_up(const uint8_t *msg, size_t size, uint8_t block[UMTS_BLOCK]);	/* the phone's message for the common channel */
void umts_link_rx(struct umts_link *l, const struct umts_mac *m, uint32_t now);

/* Integrity (25.331 8.1.12, 8.5.10). fresh: protection starts with this key; NULL: a new key, numbers and FRESH go on. */
void umts_seal_key(struct umts_link *l, const uint8_t ik[16], const uint32_t *fresh);
void umts_seal_turn_out(struct umts_link *l, uint8_t at[UMTS_SRBS]);	/* our messages change now; at: what to tell the other end */
void umts_seal_turn_in(struct umts_link *l, const uint8_t at[UMTS_SRBS]);	/* its messages, from these numbers on; bearer 2 at once */
void umts_seal(struct umts_link *l, unsigned rb, uint8_t *msg, size_t bits);
/* 0; -ENOMSG: not protected though it must be; -EALREADY: seen before; -EACCES: a wrong MAC. The check fields of msg are changed. */
int umts_seal_check(struct umts_link *l, unsigned rb, uint8_t *msg, size_t bits);

/* The cipher (8.6.3.4, 8.1.12). Blocks are ciphered when they are built and deciphered in order, so each change falls between two messages. */
void umts_cipher_key(struct umts_link *l, unsigned domain, const uint8_t ck[16]);	/* a side's new key, just made (counts begin at 0); NULL: UEA0 */
unsigned umts_cipher_bearers(const struct umts_link *l, unsigned domain);	/* whose blocks a side's key covers: umts_rrc.bearers */
/* Our blocks change now, but for those of r, the message about it, which goes out next on bearer 2. Fills in bearers and cipher_at of r. */
void umts_cipher_turn_out(struct umts_link *l, struct umts_rrc *r);
void umts_cipher_turn_in(struct umts_link *l, unsigned domain, const struct umts_rrc *r);	/* its blocks, as r says */
void umts_cipher_data(struct umts_link *l, uint32_t start);	/* bearer 5 is new: the packets' key, counts from START on */
uint32_t umts_link_start(const struct umts_link *l);		/* 8.5.9: a START beyond all that was used */
void umts_link_forget(struct umts_link *l);			/* all keys: nothing is protected any more, and nothing may be believed */
#endif
