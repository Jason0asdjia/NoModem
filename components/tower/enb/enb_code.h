/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Channel coding of the 4G and the NB-IoT cell's downlink (36.212 5.1), a byte a bit. */
#ifndef ENB_CODE_H_
#define ENB_CODE_H_

#include <stdint.h>

/* The CRC of n bits: ENB_CRC16, ENB_CRC24A. */
uint32_t enb_crc(const uint8_t *bits, int n, int length, uint32_t poly);
#define ENB_CRC16  16, 0x1021U
#define ENB_CRC24A 24, 0x864CFBU

/* The tail-biting convolutional code of n bits, interleaved: rate matching sends w[0 .. 3n) in this order, around and around. */
void enb_conv(const uint8_t *bits, int n, uint8_t *w);

/* The turbo code's rate de-matching (5.1.4.1; one block, no filler): E soft bits, in pairs step apart (1: one after the other), into the three
 * streams d of K + 4, repetitions summed. */
void enb_dematch(const int8_t *llr, int E, int step, unsigned rv, int8_t *d, int K);

#endif
