/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What a phone reads of a 3G cell's system information (3GPP TS 25.331 10.2.48) to sign in to it: the network (master block), its area (type 1), who may
 * use it (3), the random access channel and the channels its answers come on (5), and how often a phone may try (7). No heap. */
#ifndef UMTS_SI_H_
#define UMTS_SI_H_
#include <stdbool.h>
#include <stdint.h>
#include "dch.h"

enum { UMTS_TFS = 6, UMTS_TFCS = 32, UMTS_TRCHS = 4 };
struct umts_trch {                              /* a paging channel or a FACH */
	uint8_t frames, crc, rate, tfs;         /* interval in frames; CRC bits; code 1/rate (0: the turbo code); formats */
	uint16_t rm;                            /* rate matching attribute */
	struct { uint16_t bits; uint8_t blocks; } tf[UMTS_TFS];
};
struct umts_sccpch {                            /* a S-CCPCH (25.211 5.3.3.4) */
	uint8_t log2sf, code, offset;           /* its frames begin offset x 256 chips after the P-CCPCH's */
	uint8_t pilot, tfci;                    /* bits of a slot */
	bool flexible, pch;                     /* positions of the transport channels; the first of them is the paging channel */
	uint8_t of;                             /* so many there are to choose from */
	uint8_t trchs, tfcs;
	struct umts_trch t[UMTS_TRCHS];
	uint8_t tfc[UMTS_TFCS][UMTS_TRCHS];     /* each channel's format in the combination with this TFCI */
};
struct umts_rach {
	struct dch_cfg c;                       /* its one transport channel and its combinations, for dch_ul_code(); sf: the smallest */
	uint8_t gain[DCH_TFCS][2];              /* of the control and the data part, by combination */
	uint16_t signatures, places;            /* a bit for each signature, each sub-channel that we may use */
	uint8_t word;                           /* scrambling code: 16 x the cell's + this */
	uint8_t aich, late;                     /* the answer's code (of 256), and when it comes: 7680 + 5120 x late chips after the knock's begin */
	uint8_t tries;                          /* knocks in a row at most */
	int8_t aich_db;                         /* its power against the pilot */
};
enum { UMTS_SI_KINDS = 5, UMTS_SI_BYTES = 640 };
struct umts_si {
	uint8_t have, tag;                      /* a bit for each kind of block that is here; the master block's value tag + 1 */
	uint16_t mcc, mnc; uint8_t mnc_digits;
	uint8_t area[2], routing;               /* location area code; routing area code */
	uint8_t cycle;                          /* a phone at rest is called once in 2^cycle frames (25.304 8.3) */
	bool barred, strange;                   /* strange: type 5 names no access channel that we can use */
	uint16_t closed;                        /* access classes that may not: bit c */
	uint8_t persistence;                    /* 1: a try begins at once; N: with a chance of 2^(1 - N) */
	struct umts_rach rach;
	/* Inside: the blocks as they are put together, bit after bit. */
	uint16_t bits[UMTS_SI_KINDS]; uint8_t next[UMTS_SI_KINDS], of[UMTS_SI_KINDS];
	uint8_t store[UMTS_SI_BYTES];
};
/* A block of the BCH, a bit a byte. True: something new was read whole. All is there: umts_si_ready(). */
bool umts_si_block(struct umts_si *s, const uint8_t bits[246]);
static inline bool umts_si_ready(const struct umts_si *s) { return s->have == (1U << UMTS_SI_KINDS) - 1; }
/* The S-CCPCH to be read, of the K in type 5 that carry the paging channel (pch) or a FACH: number who mod K (25.304 8.1, 8.2; 25.331 8.5.19). 0;
 * -EBADMSG: not understood; -ENOTSUP: it is one that this phone cannot read: under spreading factor 64, or away from the code tree's first sixteenth. */
int umts_si_sccpch(const struct umts_si *s, bool pch, uint64_t who, struct umts_sccpch *out);
#endif
