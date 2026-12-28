#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""At build time: the cell's struct ear_code (ear.h) as a constant for the flash, what ear_code_init(&c, UMTS_UL_CODE) computes: 15 KB that the board
alone has no fast RAM for. 25.213 4.3.2.2, 4.3.3.2; host/code_test.c compares the two.   python3 gen_code.py OUT.c"""
import sys
CODE, CHIPS, AHEAD = 16 * 173, 4096 + 38400, 16777232           # c_long,2 is c_long,1 so many chips on


def times(a, b, low):
    """a x b modulo X^25 + low, polynomials over GF(2) as bits."""
    r = 0
    for i in range(24, -1, -1):
        r <<= 1
        if r >> 25: r ^= 1 << 25 | low
        if b >> i & 1: r ^= a
    return r


def sequence(state, low):
    """The m-sequence's chips from this state on, and those AHEAD chips later."""
    mask, x, e = 1, 2, AHEAD
    while e:
        if e & 1: mask = times(mask, x, low)
        x, e = times(x, x, low), e >> 1
    for _ in range(CHIPS):
        yield state & 1, (state & mask).bit_count() & 1
        state = state >> 1 | ((state & low).bit_count() & 1) << 24


c1, w, even = [0] * (CHIPS // 32), [0] * (CHIPS // 32), 0
for i, (x, y) in enumerate(zip(sequence(CODE | 1 << 24, 0x9), sequence((1 << 25) - 1, 0xf))):
    if not i & 1: even = x[1] ^ y[1]
    c1[i >> 5] |= (x[0] ^ y[0]) << (i & 31)
    w[i >> 5] |= (even ^ i & 1) << (i & 31)
row = lambda v: '{' + ', '.join(v) + '}'
pre = row(row('\n\t' + row(str(-(c1[(512 * g + 16 * q + m) >> 5] >> (16 * q + m & 31) & 1)) for q in range(32)) for m in range(16)) for g in range(4))
with open(sys.argv[1], 'w') as out:
    out.write('/* Made by gen_code.py. */\n#include "ear.h"\nextern const struct ear_code umts_cell_code;\nconst struct ear_code umts_cell_code = {{\n%s,\n%s}, %s};\n'
              % (row(map(hex, c1)), row(map(hex, w)), pre))
