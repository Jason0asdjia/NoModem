/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Call control (3GPP TS 24.008 5.2 and 9.3) for one speech call, in both sides' words: the cell's (umts_core.c) and the made-up phone's (umts_ue.c).
 *   the phone calls:   CM SERVICE REQUEST (call), security, SETUP -> CALL PROCEEDING <- the speech bearers (umts_rrc.h) ALERTING <- CONNECT <- CONNECT ACK ->
 *   the phone is called: paging, PAGING RESPONSE, security, SETUP <- CALL CONFIRMED -> the speech bearers, ALERTING -> CONNECT -> CONNECT ACK <-
 *   either end hangs up: DISCONNECT, RELEASE, RELEASE COMPLETE; a refusal: RELEASE COMPLETE with its cause.
 * An emergency call is never taken: the phone must look for another network at once. */
#ifndef UMTS_CC_H_
#define UMTS_CC_H_
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "sms.h"		/* nr_bcd(), nr_digits() */
#include "umts_nas.h"

enum { UMTS_CC = 3 };		/* the protocol */
enum { UMTS_CC_ALERTING = 1, UMTS_CC_PROCEEDING, UMTS_CC_SETUP = 5, UMTS_CC_CONNECT = 7, UMTS_CC_CONFIRMED, UMTS_CC_EMERGENCY = 0x0e, UMTS_CC_CONNECT_ACK,
       UMTS_CC_DISCONNECT = 0x25, UMTS_CC_RELEASE_COMPLETE = 0x2a, UMTS_CC_RELEASE = 0x2d };
enum { UMTS_CC_NORMAL = 16, UMTS_CC_BUSY, UMTS_CC_REJECTED = 21, UMTS_CC_NO_CHANNEL = 34, UMTS_CC_NO_SUCH_CALL = 81 };	/* causes (10.5.4.11) */
/* A call, as each end sees it: none; its setup is out (the called phone: paged for it); the bearers are being set up; it rings; speech; being cleared */
enum umts_call { UMTS_CALL_NONE, UMTS_CALL_SETUP, UMTS_CALL_BEARER, UMTS_CALL_RINGING, UMTS_CALL_ACTIVE, UMTS_CALL_ENDING,
	UMTS_CALL_OVER /* the network's: its last word is on its way; the connection goes when the phone has it */ };
enum { UMTS_NUMBER = 21 };	/* a number's digits and its end */

/* head: the transaction's number, + 8 from the end that did not begin it. cause: 0 none. number: in a setup: down (from the cell): who calls, else: who is
 * called; NULL: none. Returns the size: 40 at most. */
static inline size_t umts_cc(unsigned head, unsigned type, unsigned cause, bool down, const char *number, uint8_t *out)
{
	uint8_t *at = out;
	const uint8_t why[] = {0x08, 2, (uint8_t)(down ? 0xe2 : 0xe0), (uint8_t)(0x80 | cause)};	/* GSM's; where: the network, the user */
	*at++ = (uint8_t)(head << 4 | UMTS_CC), *at++ = (uint8_t)type;
	if (type == UMTS_CC_DISCONNECT) memcpy(at, why + 1, 3), at += 3;	/* here it must be, without its tag */
	else if (cause) memcpy(at, why, 4), at += 4;
	if (type == UMTS_CC_SETUP || type == UMTS_CC_CONFIRMED) memcpy(at, (const uint8_t[]){0x04, 1, 0xa0}, 3), at += 3;	/* bearer capability: speech */
	if (type == UMTS_CC_SETUP && number && *number) {
		const size_t digits = strlen(number) > UMTS_NUMBER - 1 ? UMTS_NUMBER - 1 : strlen(number);
		*at++ = down ? 0x5c : 0x5e, *at++ = (uint8_t)((digits + 1) / 2 + (down ? 2 : 1));
		if (down) *at++ = 0x01, *at++ = 0x80;			/* a number of the telephone plan, may be shown */
		else *at++ = 0x81;
		at += nr_bcd(at, number, digits);
	}
	return (size_t)(at - out);
}

/* false: not a message of call control. number: a setup's (as above), "" none. */
static inline bool umts_cc_read(const uint8_t *p, size_t n, unsigned *head, unsigned *type, unsigned *cause, char number[UMTS_NUMBER])
{
	size_t size = 0;
	if (n < 2 || (p[0] & 15) != UMTS_CC) return false;
	*head = p[0] >> 4, *type = p[1] & 0x3f, *cause = 0, number[0] = 0;
	const uint8_t *e = *type == UMTS_CC_DISCONNECT ? (n > 3 && n >= 3U + p[2] ? (size = p[2], p + 3) : NULL) : umts_ie(p + 2, n - 2, 0x08, "\x34\x01", &size);
	if (e && size >= 2) *cause = e[e[0] & 0x80 ? 1 : size > 2 ? 2 : 1] & 0x7f;
	if (*type != UMTS_CC_SETUP) return true;
	for (int down = 0; down < 2; down++) {
		e = umts_ie(p + 2, n - 2, down ? 0x5c : 0x5e, "\x34\x01", &size);
		const size_t skip = e && size ? (e[0] & 0x80 ? 1 : 2) : 0;
		if (!e || size <= skip) continue;
		size_t digits = 2 * (size - skip);
		if (e[size - 1] >> 4 == 15) digits--;
		if (digits > UMTS_NUMBER - 1) digits = UMTS_NUMBER - 1;
		nr_digits(e + skip, digits, number), number[digits] = 0;
	}
	return true;
}
#endif
