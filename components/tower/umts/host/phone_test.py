#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""phone_test.py: a cell that is not like ours, for phone_test.c. Its type 5 block (two access channels, four S-CCPCHs), written here field by field from
25.331 clause 11 and read by tshark, if there is one, as an outside judge; then frames of two of its S-CCPCHs, coded from the text of 25.212 4.2 with
fractions, not from our C code. Output: "sib5 <bits> <hex>", then for each frame "frame <its S-CCPCH: number mod K> <frame> <TFCI> <bits, a letter each>", and "<channel> <hex>" for each block that is whole with it."""
import random, shutil, struct, subprocess, sys
from fractions import Fraction as F
from math import ceil, floor, gcd
bits = ''
def p(v, n):
    global bits
    assert 0 <= v < 1 << n
    bits += format(v, '0%db' % n) if n else ''
def tfs(tti, sizes, rate, rm, crc, some=0):
    p(1, 1), p(tti, 3), p(len(sizes) - 1, 5)
    for size, counts in sizes:
        p(0, 1)
        (p(0, 2), p((size - 48) // 8, 5)) if size <= 296 else (p(1, 2), p((size - 312) // 16, 6))
        p(len(counts) - 1, 5)
        for n in counts: p(n, 2) if n < 2 else (p(2, 2), p(n - 2, 4))
        if some: p(2, 2), p(0, 4), p(1, 1), p(3, 5), p(0, 1)          # an explicit list of logical channels
        else: p(0, 2)
    p(2, 2) if rate == 0 else (p(1, 2), p(rate - 2, 1))             # 0: turbo
    p(rm - 1, 8), p({0: 0, 8: 1, 12: 2, 16: 3, 24: 4}[crc], 3)
def tfcs(width, numbers, gains=None):
    p(0, 3), p({2: 0, 4: 1, 6: 2}[width], 3), p(len(numbers) - 1, 10)
    for i, c in enumerate(numbers):
        p(gains is not None, 1), p(c, width)
        if gains is None: continue
        p(1, 1)
        if gains[i]: p(0, 1), p(1, 1), p(0, 1), p(gains[i][0], 4), p(gains[i][1], 4), p(0, 2)
        else: p(1, 1), p(0, 2)                                  # to be worked out
        p(3, 4)
def access(have, signatures, sf, word, places): p(have, 5), p(0, 1), p(signatures, 16), p(sf, 2), p(word, 4), p(15, 4), p(places, 12), p(14, 5)

p(0b110, 3), p(0, 1), p(5, 4), p(0, 1), p(-7 + 22, 5), p(0, 2), p(1, 4)
access(0x1f, 0x00ff, 1, 2, 0xfff)                                       # the first: its answers are on a code that our phone cannot read
tfs(1, [(168, [1]), (360, [1])], 2, 150, 16, 1), tfcs(2, [0, 1], [(10, 15), None])
p(0, 1), p(2, 3), p(1, 1), p(0, 4), p(1, 4), p(15, 4), p(1, 1), p(2, 4), p(5, 4), p(5, 4), p(0, 1), p(0, 3), p(2, 3)
for x in (1, 1, 1, 1, 0, 0, 0): p(x, 3)
p(0, 1), p(0x1f, 5), p(43, 6), p(8, 5), p(1, 3), p(19, 6), p(7, 5), p(0, 6), p(10, 6), p(40, 8), p(0, 1), p(1, 1)
access(0x04, 0xf0f0, 2, 3, 0xaaa)                                       # the second: all else as in the first
p(0, 1), p(0, 3), p(1, 1), p(4, 4), p(6, 4), p(2, 4), p(0, 1), p(1, 5), p(6, 8), p(0, 1), p(0, 1)
p(3, 4)
p(7, 3), p(0, 1), p(1, 3), p(0, 2), p(5, 3), p(5, 7), p(0, 1), p(1, 1), p(1, 1), p(30, 8)      # paging alone: 128, code 5
tfcs(2, [0, 1]), p(0, 3), tfs(0, [(240, [0, 1])], 2, 230, 16), p(3, 5), p(0, 1), p(0, 1), p(12, 8), p(1, 2), p(0, 1)
p(6, 3), p(0, 1), p(1, 3), p(0, 2), p(4, 3), p(1, 6), p(0, 1), p(1, 1), p(1, 1), p(75, 8)      # three FACHs: 64, code 1
tfcs(4, [0, 1, 2, 3, 4, 6, 7]), p(2, 3)
tfs(0, [(168, [0, 1, 2])], 2, 220, 16), p(4, 5), p(0, 1), tfs(0, [(360, [0, 1])], 0, 130, 16), p(5, 5), p(0, 1), tfs(1, [(168, [0, 1])], 3, 200, 12), p(6, 5), p(1, 1)
p(7, 3), p(0, 1), p(0, 3), p(1, 1), p(0, 1), p(6, 3), p(9, 8), p(1, 1), p(1, 1), p(0, 1)       # paging and a FACH: 256, code 9, pilots, fixed positions
tfcs(2, [0, 1, 2, 3]), p(1, 3), tfs(1, [(80, [0, 1])], 2, 230, 16), p(7, 5), p(0, 1), tfs(1, [(48, [0, 1])], 2, 200, 16), p(8, 5), p(0, 1), p(0, 1), p(13, 8), p(0, 3)
p(6, 3), p(0, 1), p(0, 3), p(0, 2), p(3, 3), p(3, 5), p(0, 1), p(1, 1), p(1, 1), tfcs(2, [0, 1]), p(0, 3), tfs(0, [(168, [0, 1])], 2, 220, 16), p(9, 5), p(0, 1)       # 32
p(15, 8), p(0, 8)
raw = int(bits.ljust(-len(bits) % 8 + len(bits), '0'), 2).to_bytes((len(bits) + 7) // 8, 'big')
if shutil.which('tshark'):
    open('other.pcap', 'wb').write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 147) + struct.pack('<IIII', 0, 0, len(raw), len(raw)) + raw)
    text = subprocess.run(['tshark', '-r', 'other.pcap', '-V', '-o', 'uat:user_dlts:"User 0 (DLT=147)","rrc.si.sib5","0","","0",""'], capture_output=True, text=True).stdout
    for want in 'prach-SystemInformationList: 2 items', 'sCCPCH-SystemInformationList: 4 items', 'ctfc4Bit: 7 items', 'timingOffset: 75', 'sf256: 9', 'cbs-DRX-Level1Information': assert want in text, want
    assert not [w for w in ('alformed', 'xception', 'extraneous', 'not decoded', 'out of range') if w in text]
print('sib5', len(bits), raw.hex())

random.seed(3)
COL = [0, 20, 10, 5, 15, 25, 3, 13, 23, 8, 18, 28, 1, 11, 21, 6, 16, 26, 4, 14, 24, 19, 9, 29, 12, 2, 7, 22, 27, 17]
def crc(b, n):
    r, poly = 0, {16: 0x1021, 12: 0x80f}[n]
    for x in b: r = (r << 1 ^ (poly if (r >> n - 1 ^ x) & 1 else 0)) & (1 << n) - 1
    return [r >> k & 1 for k in range(n)]
GENERATORS = {2: (0o561, 0o753), 3: (0o557, 0o663, 0o711)}              # the first bit: the newest one
def conv(b, rate):
    now, out = [0] * 9, []
    for x in b + [0] * 8:
        now = [x] + now[:8]
        out += [sum(a for k, a in enumerate(now) if g >> 8 - k & 1) & 1 for g in GENERATORS[rate]]
    return out
PRIMES = {7: 3, 11: 2, 13: 2, 17: 3, 19: 2, 23: 5, 29: 2, 31: 3, 37: 2, 41: 6, 43: 3, 47: 5, 53: 2}          # 4.2.3.2.3 Table 2: with their primitive roots
def turbo(b):                                                           # 4.2.3.2, for 201 to 480 and 531 to 1060 bits: 20 rows
    K, R, T = len(b), 20, [19, 9, 14, 4, 0, 2, 5, 7, 12, 18, 10, 8, 13, 17, 3, 1, 16, 6, 15, 11]
    p = min(x for x in PRIMES if K <= R * (x + 1)); C = p - 1 if K <= R * (p - 1) else p if K <= R * p else p + 1
    s, q = [1], [1]
    while len(s) < p - 1: s.append(PRIMES[p] * s[-1] % p)
    while len(q) < R: q.append(next(x for x in range(max(q[-1], 6) + 1, 999) if all(x % d for d in range(2, x)) and gcd(x, p - 1) == 1))
    r = {T[i]: q[i] for i in range(R)}
    U = [[s[j * r[i] % (p - 1)] - (C == p - 1) for j in range(p - 1)] + [0, p][:C - p + 1] for i in range(R)]
    if K == R * C and C == p + 1: U[R - 1][0], U[R - 1][p] = U[R - 1][p], U[R - 1][0]
    order = [T[i] * C + U[T[i]][j] for j in range(C) for i in range(R) if T[i] * C + U[T[i]][j] < K]
    assert sorted(order) == list(range(K))
    def coder(b):
        d, z, tail = [0, 0, 0], [], []
        for n in range(len(b) + 3):
            x = b[n] if n < len(b) else d[1] ^ d[2]                     # the tail: what brings a 0 into the register
            a = x ^ d[1] ^ d[2]; y = a ^ d[0] ^ d[2]; d = [a] + d[:2]
            z.append(y) if n < len(b) else tail.extend([x, y])
        return z, tail
    (z, t), (z2, t2) = coder(b), coder([b[k] for k in order])
    return [v for k in range(K) for v in (b[k], z[k], z2[k])] + t + t2
def thin(x, less, most):                                                # 4.2.7.2.1.4: the turbo code punctured: the parity streams alone
    N, out = most // 3, []
    e, minus, plus = [N] * 3, [0, 2 * ceil(less / 2), less // 2], [1, 2 * N, N]
    for k, b in enumerate(x):
        e[k % 3] -= minus[k % 3]
        if k % 3 and e[k % 3] <= 0: e[k % 3] += plus[k % 3]
        else: out.append(b)
    return out
def match(x, more, most):                                               # 4.2.7.5: more bits twice, or -more left out, of `most`
    e, out = 1, []
    for b in x:
        e -= 2 * abs(more)
        if more < 0:
            if e <= 0: e += 2 * most
            else: out.append(b)
        else:
            out.append(b)
            while e <= 0: out.append(b); e += 2 * most
    return out
def shares(rm, n, data): z = [floor(sum(a * b for a, b in zip(rm[:i], n)) * data / sum(a * b for a, b in zip(rm, n))) for i in range(len(rm) + 1)]; return [b - a for a, b in zip(z, z[1:])]
def channel(number, slot, tfci, pilot, fixed, trchs, combos, frames):
    """trchs: (frames, crc, rate (0: turbo), rm, [(bits, blocks)])"""
    data = 15 * (slot - tfci - pilot)
    size = [[(0 if not n else 3 * n * (b + c) + 12 if not r else r * (n * (b + c) + 8)) for b, n in f] for _, c, r, _, f in trchs]
    rm, tti = [t[3] for t in trchs], [t[0] for t in trchs]
    if fixed: more = [[tti[i] * s - max(size[i])] * len(size[i]) for i, s in enumerate(shares(rm, [F(max(x), t) for x, t in zip(size, tti)], data))]
    else:
        top = max(sum(rm[i] * F(size[i][j[i]], tti[i]) for i in range(len(rm))) for j in combos)
        more = [[tti[i] * ceil(F(data * rm[i] * x, tti[i]) / top) - x for x in size[i]] for i in range(len(rm))]
        for j in combos:
            if sum(F(size[i][j[i]] + more[i][j[i]], tti[i]) for i in range(len(rm))) > data:
                for i, s in enumerate(shares(rm, [F(size[i][j[i]], tti[i]) for i in range(len(rm))], data)): more[i][j[i]] = min(more[i][j[i]], tti[i] * s - size[i][j[i]])
    now, sent, coded = [None] * len(trchs), [None] * len(trchs), {}
    for frame in range(frames):
        while True:                                                     # a combination that keeps the formats of the intervals under way
            j = random.randrange(len(combos))
            if all(frame % tti[i] == 0 or combos[j][i] == now[i] for i in range(len(trchs))): break
        out, told = [], []
        for i, (t, c, r, _, f) in enumerate(trchs):
            l = combos[j][i]
            if frame % t == 0:
                now[i], sent[i], x = l, [], []
                for _ in range(f[l][1]): sent[i].append([random.getrandbits(1) for _ in range(f[l][0])]); x += sent[i][-1] + crc(sent[i][-1], c)
                most = max(size[i]) if fixed else size[i][l]
                y = [] if not x else thin(turbo(x), -more[i][l], most) if not r and more[i][l] < 0 else match(conv(x, r) if r else turbo(x), more[i][l], most)
                if fixed: y += [2] * (max(size[i]) + more[i][l] - len(y))
                assert len(y) % t == 0
                coded[i] = y
            out += coded[i][frame % t::t]
            if frame % t == t - 1: told += ['%d %s' % (i, int(''.join(map(str, b)), 2).to_bytes(len(b) // 8, 'big').hex()) for b in sent[i]]
        assert len(out) <= data
        out += [2] * (data - len(out)); rows = data // 30
        out = [out[30 * (k % rows) + COL[k // rows]] for k in range(data)]
        per = slot - tfci - pilot
        text = ''.join('T' * tfci + ''.join('01.'[b] for b in out[s * per:(s + 1) * per]) + 'P' * pilot for s in range(15))
        print('frame', number, frame, j, text, *told)
one, two = (168, 1), (168, 2)
channel(1, 80, 8, 0, False, [(1, 16, 2, 220, [(168, 0), one, two]), (1, 16, 0, 130, [(360, 0), (360, 1)]), (2, 12, 3, 200, [(168, 0), one])], [(0, 0, 0), (1, 0, 0), (2, 0, 0), (0, 1, 0), (1, 1, 0), (0, 0, 1), (1, 0, 1)], 60)
channel(2, 20, 2, 8, True, [(2, 16, 2, 230, [(80, 0), (80, 1)]), (2, 16, 2, 200, [(48, 0), (48, 1)])], [(0, 0), (1, 0), (0, 1), (1, 1)], 60)
channel(3, 80, 8, 0, False, [(1, 16, 0, 130, [(360, 0), (360, 1)]), (1, 16, 0, 200, [(168, 0), two])], [(0, 0), (1, 0), (0, 1), (1, 1)], 40)  # (repeated and punctured; not of a cell above)
