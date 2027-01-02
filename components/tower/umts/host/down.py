#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""down.py <words' file> < what down.c printed: reads the packets' dedicated channel out of the DAC words as a phone must, written
from the text of 3GPP TS 25.211 to 25.213 alone, no code or table of the cell: receive filter, scrambling and channel code, slots, pilots, TFCI, second and
first interleaver, rate matching, CRC. The turbo code is judged by coding what was read again: every parity bit must be there."""
import array, math, sys

ONE = sys.argv[2:] == ['1']                                                  # a cell on one board: 8 blocks of 480 bits, else 9 of 672 (with their CRC)
PSC, SF, FIRST, DATA, BLOCKS, BITS = 173, 8, 120, 608, 8 if ONE else 9, 480 if ONE else 672
SLOT = 5120 // SF                                                           # bits, of them behind the data: 8 power command, 8 TFCI, 16 pilot
COL30 = [0, 20, 10, 5, 15, 25, 3, 13, 23, 8, 18, 28, 1, 11, 21, 6, 16, 26, 4, 14, 24, 19, 9, 29, 12, 2, 7, 22, 27, 17]
PILOT = ('11 00 01 00 10 11 11 10 01 11 01 10 10 00 00', '10 10 01 00 01 10 00 00 10 11 01 11 00 11 11',
         '11 11 10 01 11 01 10 10 00 00 11 00 01 00 10', '10 00 00 10 11 01 11 00 11 11 10 10 01 00 01')     # symbols 1, 3, 5, 7; the others 11


def scrambling(n):
    """25.213 5.2.2: a frame, chips as +-1 +-j."""
    x, y = [1] + [0] * 17, [1] * 18
    for i in range(38400 + 131072 + n): x.append(x[i + 7] ^ x[i])
    for i in range(38400 + 131072): y.append(y[i + 10] ^ y[i + 7] ^ y[i + 5] ^ y[i])
    z = [x[i + n] ^ y[i] for i in range(38400 + 131072)]
    return [complex(1 - 2 * z[i], 1 - 2 * z[i + 131072]) for i in range(38400)]


def crc(bits):
    r = 0
    for b in bits: r = (r << 1 ^ (0x1021 if (r >> 15 ^ b) & 1 else 0)) & 0xffff
    return [r >> k & 1 for k in range(16)]                                  # the last one first


def interleaver(K):
    """25.212 4.2.3.2.3, with lists as the text has them. K over 530."""
    R = 20
    p = next(p for p in range(7, 258) if all(p % d for d in range(2, p)) and K <= R * (p + 1))
    C = p - 1 if K <= R * (p - 1) else p if K <= R * p else p + 1
    v = next(v for v in range(2, p) if len({pow(v, e, p) for e in range(p - 1)}) == p - 1)      # the least primitive root, as Table 2 has it
    s = [pow(v, j, p) for j in range(p - 1)]
    q = [1]
    for n in range(7, 1000):
        if len(q) < R and all(n % d for d in range(2, n)) and math.gcd(n, p - 1) == 1: q.append(n)
    T = [19, 9, 14, 4, 0, 2, 5, 7, 12, 18] + ([16, 13, 17, 15, 3, 1, 6, 11, 8, 10] if 2281 <= K <= 2480 or 3161 <= K <= 3210 else [10, 8, 13, 17, 3, 1, 16, 6, 15, 11])
    r = [0] * R
    for i in range(R): r[T[i]] = q[i]
    U = []
    for i in range(R):
        u = [s[j * r[i] % (p - 1)] for j in range(p - 1)]
        U.append([a - 1 for a in u] if C == p - 1 else u + [0] if C == p else u + [0, p])
    if C == p + 1 and K == R * C: U[R - 1][p], U[R - 1][0] = U[R - 1][0], U[R - 1][p]
    return [at for j in range(C) for i in range(R) if (at := T[i] * C + U[T[i]][j]) < K]


def constituent(bits):
    """g0 = 1 + D2 + D3, g1 = 1 + D + D3; and its three tail bits."""
    d1 = d2 = d3 = 0
    out, tail = [], []
    for b in bits:
        a = b ^ d2 ^ d3
        out.append(a ^ d1 ^ d3)
        d1, d2, d3 = a, d1, d2
    for _ in range(3):
        tail += [d2 ^ d3, d1 ^ d3]
        d1, d2, d3 = 0, d1, d2
    return out, tail


def turbo(bits):
    if len(bits) > 5114: return turbo(bits[:len(bits) // 2]) + turbo(bits[len(bits) // 2:])        # 4.2.2.2: two code blocks (their number of bits is even)
    (z1, t1), (z2, t2) = constituent(bits), constituent([bits[k] for k in interleaver(len(bits))])
    return [b for three in zip(bits, z1, z2) for b in three] + t1 + t2


def conv3(bits):
    reg, out = 0, []
    for b in bits + [0] * 8:
        reg = (reg << 1 | b) & 511
        out += [bin(reg & g).count('1') & 1 for g in (int(f'{o:09b}'[::-1], 2) for o in (0o557, 0o663, 0o711))]
    return out


def punctured(x, most, less, e=1, a=2):
    """4.2.7.5: x without the bits that are left out; with 4.2.7.2.1.3's parameters, or others."""
    out = []
    if less < 0:                                                            # the other way: some bits twice, or more
        for v in x:
            out, e = [*out, v], e + a * less
            while e <= 0: out, e = [*out, v], e + a * most
        return out
    for b in x:
        e -= a * less
        out.append(None if e <= 0 else b)
        if e <= 0: e += a * most
    return out


def turbo_punctured(x, most, less):
    """4.2.7.4 and 4.2.7.2.1.4: three sequences, the first is whole."""
    y = x[::3], punctured(x[1::3], most // 3, (less + 1) // 2, most // 3, 2), punctured(x[2::3], most // 3, less // 2, most // 3, 1)
    return [b for three in zip(*y) for b in three if b is not None]


def bits_of(text, n=None): return [int(c) for c in ''.join(f'{b:08b}' for b in bytes.fromhex(text))][:n]


words = array.array('I', open(sys.argv[1], 'rb').read())
sent = [line.split() for line in sys.stdin]
code = scrambling(16 * PSC)
taps = {}


def rrc(t):
    a = 0.22
    if abs(t) < 1e-9: return 1 - a + 4 * a / math.pi
    if abs(abs(4 * a * t) - 1) < 1e-9: return 0
    return (math.sin(math.pi * t * (1 - a)) + 4 * a * t * math.cos(math.pi * t * (1 + a))) / (math.pi * t * (1 - (4 * a * t) ** 2))


def chip(n):
    """Chip n of the words' time (their first is chip 384 of frame 0), through the receive filter: content of 20 MS/s, each value twice."""
    at = (n - 384) * 125 / 24 - 0.25                                         # in values
    first, frac = math.floor(at) - 25, round(at % 1 * 96)
    if frac not in taps: taps[frac] = [rrc((k - 25 - at % 1) * 24 / 125) for k in range(52)]
    i = q = 0
    for k, h in enumerate(taps[frac]):
        w = words[2 * (first + k)]
        i += h * ((w & 1023) - (w & 512) * 2)
        q += h * ((w >> 10 & 1023) - (w >> 10 & 512) * 2)
    return complex(i, q) * complex(1, 1)                                    # the cell turns all by -45 degrees


most = 3 * BLOCKS * BITS + (24 if BLOCKS * BITS > 5114 else 12)
EACH = 1 if ONE else 4                                                       # frames of the signalling's interval
total = most + 516 // EACH * 2                                                 # the signalling's rate matching attribute is twice the packets'
share = most * 15 * DATA // total
least, first_half = 9.0, []
for f in range(1, len(sent) - 2):
    got = []
    for s in range(38400 // SF):
        z = 0
        if SF * s % 2560 < 256:                                             # under the synchronisation channel, which no code keeps apart: not judged
            got += [None, None]
            continue
        for k in range(SF): z += chip(38400 * f + SF * s + k) * code[SF * s + k].conjugate() * (1 if k < SF // 2 else -1)       # code 1 of SF
        got += [z.real, z.imag]
    level = sum(abs(a) for a in got if a is not None) / len(got)
    tfci, tpc = int(sent[f][1]), int(sent[f][2], 16)
    n, signals, held = tfci % (BLOCKS + 1), tfci // (BLOCKS + 1), sent[f][3]
    data, word, on = [], [], []
    for sl in range(15):
        slot = got[SLOT * sl:SLOT * (sl + 1)]
        want = [tpc >> sl & 1] * 8, [int(b) for sy in range(8) for b in ('11' if sy % 2 == 0 else PILOT[sy // 2].split()[sl])]
        for a, b in zip(slot[FIRST:FIRST + 8] + slot[-16:], want[0] + want[1]): on.append(a * (1 - 2 * b) / level)
        word += slot[FIRST + 8:FIRST + 16]
        data += slot[:FIRST] + slot[FIRST + 16:-16]
    # the TFCI's word: 25.212 Table 8's first five columns, M0 to M4: what matters here is under 20
    rows = [[n >> m & 1 for m in range(5)] for n in [*range(1, 16), *range(17, 32), 0, 16]]     # its rows count up in binary
    for k, a in enumerate(word): on.append(a * (1 - 2 * (sum(m * (tfci >> i & 1) for i, m in enumerate(rows[k % 32])) & 1)) / level)
    high = DATA // 2                                                        # the second interleaver: 30 columns, sent one after the other
    frame = [0] * (30 * high)
    for k, a in enumerate(data): frame[30 * (k % high) + COL30[k // high]] = a
    if n:
        blocks = [bits_of(b) for b in sent[f][4:4 + n]]
        coded = turbo([b for block in blocks for b in block + crc(block)])
        coded = turbo_punctured(coded, most, most - share) if most > share else punctured(coded, most, most - share)
        on += [a * (1 - 2 * b) / level for a, b in zip(frame, coded) if a is not None]
    if f % EACH == 0: interval = []
    if f >= 4: interval.append(frame[share:])
    if f % EACH == EACH - 1 and f > 4 and signals:
        block, each = bits_of(held, 148), len(interval[0])
        coded = [b for b in punctured(conv3(block + crc(block)), 516, 516 - EACH * each) if b is not None]
        on += [a * (1 - 2 * b) / level for k, b in enumerate(coded) if (a := interval[(0, 2, 1, 3)[k % EACH]][k // EACH]) is not None]
    least = min([least] + on)
    if min(on) < 0.4: sys.exit(f'frame {f}, format {tfci}: {sum(a < 0.4 for a in on)} of {len(on)} bits are not as the standard has them')
print(f'  spreading factor {SF}: {len(sent) - 3} frames, up to {BLOCKS} blocks and signalling: every bit outside of the synchronisation channel as the standard has it (the weakest at {least:.2f} of the mean)')
