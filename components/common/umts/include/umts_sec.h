/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* 3G's integrity protection and cipher of release 99, UIA1 and UEA1 (TS 35.201), over KASUMI (35.202). No tables but constants, no heap, no state,
 * no log; round keys are wiped. The two functions fit umts_uia and umts_uea of umts_link.h.
 * No SNOW 3G (UEA2, UIA2): a phone needs it only if the cell orders it. The release 99 security command cannot even name it (25.331 11.2:
 * CipheringAlgorithm is uea0 or uea1, IntegrityProtectionAlgorithm is uia1), and later phones carry UIA1 as well: it is mandatory for them. */
#ifndef UMTS_SEC_H_
#define UMTS_SEC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* down: the DIRECTION bit, 1 from the cell to the phone. bits: any number, counted from the top bit of msg[0]; what follows in the last byte is ignored. */
uint32_t umts_f9(const uint8_t ik[16], uint32_t count, uint32_t fresh, bool down, const uint8_t *msg, size_t bits);
/* In place, both ways the same. bearer: its number - 1 (25.331 8.6.3.4). Bits behind the last one stay as they are. */
void umts_f8(const uint8_t ck[16], uint32_t count, unsigned bearer, bool down, uint8_t *data, size_t bits);
#endif
