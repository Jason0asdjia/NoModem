/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The lines between a cell of two boards and the PC between them (scripts/lab/umts_cell.py). "*" and a sum behind the ear's:
 *   ear -> cell  r <42, 90 or 122 hex digits>   a RACH block of 168, 360 or 488 bits whose CRC was right, first bit first
 *                u <38 hex digits>         a signalling block of the dedicated channel
 *                d <120 hex digits>        a block of the packets' bearer on it
 *                v <dB>                    twice a second on it: the phone's pilot over the noise. The cell keeps it in a window by power commands
 *   cell -> ear  S, D                      a call's or the packets' bearers go out: look for the phone on its dedicated channel
 *   far end      h <hex>                   a speech frame of 20 ms, both ways (from the ear with a sum): 32 bytes speech (AMR 12.2 kbit/s: the coder library's
 *                                          first byte, then class A, B, C), 6 a silence descriptor, 1 nothing
 *                o <number> <from>, e      a call for a phone; the far end hangs up
 *                call <connection> <state: umts_cc.h> <number called>   printed at each change */
#ifndef UMTS_LINE_H_
#define UMTS_LINE_H_
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

static inline unsigned umts_line_sum(const char *s, size_t n) { unsigned x = 0x55; while (n--) x = (x << 1 | x >> 7) & 255U, x ^= (uint8_t)*s++; return x; }
static inline int umts_line_end(char *line, int n) { return n + sprintf(line + n, "*%02x\n", umts_line_sum(line, (size_t)n)); }
static inline int umts_line_hex(char *line, char kind, const uint8_t *data, unsigned size)	/* 2 size + 7 bytes; its length */
{
	int n = 2;
	line[0] = kind, line[1] = ' ';
	for (unsigned i = 0; i < 2 * size; i++) line[n++] = "0123456789abcdef"[data[i / 2] >> (i & 1 ? 0 : 4) & 15];
	return umts_line_end(line, n);
}
#endif
