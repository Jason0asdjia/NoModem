# SPDX-License-Identifier: AGPL-3.0-or-later
# An NB-IoT device's uplink, written from TS 36.211 10.1 and 36.212 6.3 alone (numpy, continuous time): the test signal for nb_ul.c.
import functools
import numpy as np
pool, still = [], {}

@functools.lru_cache(4096)
def gold(init, n):
    x1, x2 = [1] + [0] * 30, [init >> i & 1 for i in range(31)]
    for i in range(1600 + n):
        x1.append(x1[i + 3] ^ x1[i]), x2.append(x2[i + 3] ^ x2[i + 2] ^ x2[i + 1] ^ x2[i])
    return np.array([x1[i + 1600] ^ x2[i + 1600] for i in range(n)])

def crc24a(b):
    r = list(b) + [0] * 24
    for i in range(len(b)):
        if r[i]:
            for k in (24, 23, 18, 17, 14, 11, 10, 7, 6, 5, 4, 3, 1, 0): r[i + 24 - k] ^= 1
    return r[-24:]

def rsc(b):
    s, z, x = [0, 0, 0], [], []
    for i in range(len(b) + 3):
        fb = s[1] ^ s[2]
        u = b[i] if i < len(b) else fb
        a = u ^ fb
        z.append(a ^ s[0] ^ s[2]), x.append(u), s.insert(0, a), s.pop()
    return x, z

QPP = {112: (41, 84), 496: (157, 62), 416: (25, 52), 1024: (31, 64)}        # 36.212 table 5.1.3-3
P = [int('{:05b}'.format(i)[::-1], 2) for i in range(32)]
def turbo(msg, E):
    c = list(msg) + crc24a(msg); K = len(c); f1, f2 = QPP[K]
    x, z = rsc(c); x2, z2 = rsc([c[(f1 * i + f2 * i * i) % K] for i in range(K)])
    d = [x[:K] + [x[K], z[K + 1], x2[K], z2[K + 1]], z[:K] + [z[K], x[K + 2], z2[K], x2[K + 2]], z2[:K] + [x[K + 1], z[K + 2], x2[K + 1], z2[K + 2]]]
    D = K + 4; R = -(-D // 32); N = 32 * R; y = [[None] * (N - D) + s for s in d]
    v = [[y[i][P[k // R] + 32 * (k % R)] for k in range(N)] for i in (0, 1)] + [[y[2][(P[k // R] + 32 * (k % R) + 1) % N] for k in range(N)]]
    w = v[0] + [b for p in zip(v[1], v[2]) for b in p]
    k, e = 2 * R, []                # redundancy version 0
    while len(e) < E:
        if w[k % (3 * N)] is not None: e.append(w[k % (3 * N)])
        k += 1
    return e

Ts = 1 / 30.72e6
def npusch(pci, rnti, sfn, sf, tone, order, units, msg=None, ack=None):
    """Symbols (time of their start, length of the prefix, value, frequency): a tone each."""
    slots = 4 if msg is None else 16 * units
    pilots = (2, 3, 4) if msg is None else (3,)
    n = slots * (7 - len(pilots)) * order
    bits = np.array([ack] * 16 if msg is None else turbo(msg, n)) ^ gold(rnti * 2**14 + sfn % 2 * 2**13 + sf * 2**9 + pci, n)
    q = (1 + 1j) / 2**.5
    data = list(q * (1 - 2 * bits)) if order == 1 else list(((1 - 2 * bits[::2]) + 1j * (1 - 2 * bits[1::2])) / 2**.5)
    c = gold(35, slots); w = [(-1) ** bin(i & pci % 16).count('1') for i in range(16)]
    g = gold(pci, 8 * 20); f = (tone - 6 + .5) * 15e3
    t, phi, out = 0., 0., []
    for l in range(7 * slots):
        ns, m = l // 7, l % 7
        cp = 160 if m == 0 else 144
        if l: phi += 2 * np.pi * f * (2048 + cp) * Ts
        if m in pilots:
            a = q * (1 - 2 * c[ns]) * w[ns % 16]
            if msg is None: a *= np.exp(2j * np.pi / 3 * (sum(int(g[8 * ((2 * sf + ns) % 20) + i]) << i for i in range(8)) % 3) * (m - 2))
        else: a = data.pop(0)
        out.append((t, cp * Ts, a * np.exp(1j * ((np.pi / 2 if order == 1 else np.pi / 4) * (l % 2) + phi)), f, (2048 + cp) * Ts)); t += (2048 + cp) * Ts
    return out

def nprach(tone):
    k = [tone]
    for i in (1, 2, 3): k.append(k[-1] + ((1 if k[-1] % 2 == 0 else -1) if i != 2 else (6 if k[-1] < 6 else -6)))
    return [(i * (2048 + 5 * 8192) * Ts, 2048 * Ts, 1., (n - 24 + .5) * 3750, (2048 + 5 * 8192) * Ts) for i, n in enumerate(k)]

def air(symbols, length, at, late, hz, db, noise, rng, rate=16e6, dc=3 + 2j, others=()):
    """Radio words: the symbols from `at` us on, `late` us later, hz off; size and noise (a tone's, in 15 kHz) in LSB. others: (symbols, late, hz) of more devices."""
    n = int(length * rate); r = lambda v: np.clip(np.round(v), -512, 511).astype(int) & 0x3ff
    if not len(pool): pool.append(rng.standard_normal(1 << 23, np.float32).view(np.complex64))
    if not symbols and not others:      # nobody: a piece of noise made once
        if noise not in still: x = dc + noise * (rate / 15e3) ** .5 / 2**.5 * pool[0]; still[noise] = (r(x.real) << 10 | r(x.imag)).astype(np.uint32)
        k = int(rng.integers(len(pool[0]) - n)); return still[noise][k:k + n]
    x = np.zeros(n, complex); t = np.arange(n) / rate
    for symbols, late, hz in ((symbols, late, hz), *others):
        for s, cp, a, f, long in symbols:
            t0 = (at + late) * 1e-6 + s; i = slice(max(0, int(np.ceil(t0 * rate))), max(0, int(np.ceil((t0 + long) * rate))))
            x[i] += db * a * np.exp(2j * np.pi * (f * (t[i] - t0 - cp) + hz * t[i]))
    k = int(rng.integers(len(pool[0]) - n)); x += dc + noise * (rate / 15e3) ** .5 / 2**.5 * pool[0][k:k + n]     # noise: a piece of a long one
    return (r(x.real) << 10 | r(x.imag)).astype(np.uint32)
