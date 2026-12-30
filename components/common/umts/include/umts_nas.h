/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* What the phone's and the cell's side of 3G's NAS (TS 24.008) share. The core network has two sides, each with messages of its own for the same
 * things: circuits (MM) and packets (GMM, SM). */
#ifndef UMTS_NAS_H_
#define UMTS_NAS_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { UMTS_MM = 5, UMTS_RR = 6, UMTS_GMM = 8, UMTS_SMS = 9 /* 24.011: sms.h */, UMTS_SM = 10 };
enum { UMTS_PAGE_RESPONSE = 0x27 };	/* the one message of RR */
enum {						/* MM */
	UMTS_IMSI_DETACH = 1, UMTS_LU_ACCEPT, UMTS_LU_REJECT = 4, UMTS_LU_REQUEST = 8, UMTS_TMSI_COMPLETE = 0x1b, UMTS_CM_ACCEPT = 0x21, UMTS_CM_REJECT, UMTS_CM_REQUEST = 0x24,
};
enum {						/* GMM */
	UMTS_ATTACH_REQUEST = 1, UMTS_ATTACH_ACCEPT, UMTS_ATTACH_COMPLETE, UMTS_ATTACH_REJECT, UMTS_DETACH_REQUEST, UMTS_DETACH_ACCEPT, UMTS_AREA_REQUEST = 8, UMTS_AREA_REJECT = 11,
	UMTS_SERVICE_REQUEST, UMTS_SERVICE_REJECT = 14,
};
enum { UMTS_PDP_REQUEST = 0x41, UMTS_PDP_ACCEPT, UMTS_PDP_REJECT, UMTS_PDP_END = 0x46, UMTS_PDP_ENDED };	/* SM */
enum { UMTS_CAUSE_ILLEGAL = 3, UMTS_CAUSE_UNKNOWN = 4, UMTS_CAUSE_DETACHED = 10, UMTS_CAUSE_NOT_ALLOWED = 11, UMTS_CAUSE_MAC = 20, UMTS_CAUSE_SYNCH = 21, UMTS_CAUSE_NO_SERVICE = 32 };
enum { UMTS_RAC = 1 };				/* the routing area code, as in SIB1 */
enum { UMTS_NAS_BYTES = 256 };

/* The same steps on both sides: message numbers. */
struct umts_names { uint8_t protocol, identity_request, identity, challenge, response, reject, failure; };
extern const struct umts_names umts_names[2];

/* The element tag at p (24.007 11.2.4) and *n, or NULL. fixed: pairs of tag and size of the elements without a length octet. */
const uint8_t *umts_ie(const uint8_t *p, size_t left, uint8_t tag, const char *fixed, size_t *n);
size_t umts_mobile_imsi(const char *imsi, uint8_t *out);	/* mobile identities with their length: 9, 6 bytes */
size_t umts_mobile_tmsi(const uint8_t tmsi[4], uint8_t *out);

/* PAGING TYPE 1 for one phone, by its temporary number, as a block of the PCH; and is it for this one? */
void umts_page(unsigned side, const uint8_t tmsi[4], uint8_t block[30]);
int umts_paged(const uint8_t block[30], const uint8_t *const tmsi[2]);	/* the side that calls one of these (NULL: not signed in there), or -1 */

/* Authentication: writers return the size; readers false for a broken message. */
size_t umts_challenge(unsigned side, uint8_t ksi, const uint8_t rand[16], const uint8_t autn[16], uint8_t out[40]);
bool umts_challenge_read(unsigned side, const uint8_t *msg, size_t n, uint8_t *ksi, uint8_t *reference, const uint8_t **rand, const uint8_t **autn);
size_t umts_response(unsigned side, uint8_t reference, const uint8_t res[8], uint8_t out[16]);
bool umts_response_read(unsigned side, const uint8_t *msg, size_t n, uint8_t res[8]);
size_t umts_failure(unsigned side, uint8_t cause, const uint8_t auts[14], uint8_t out[20]);	/* auts: with cause 21 */
bool umts_failure_read(unsigned side, const uint8_t *msg, size_t n, uint8_t *cause, const uint8_t **auts);
#endif
