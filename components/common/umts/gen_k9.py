#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""At build time: writes k9_pie.S (the add-compare-select of the 256-state WCDMA code, rates 1/2 and 1/3, for the ESP32-S3's
vector unit) and k9_tab.h (its two constant tables), for wcdma.c wcdma_viterbi(). Usage: gen_k9.py <folder>.

Why it needs no table look-up per state: the coder's output for state p = 8 g + l is out[l] ^ out[8 g] (parity is
linear), so the eight branch metrics of group g are those of group 0 with the signs of some soft values turned:
one of 2^rate vectors, half of them the others' negatives. A step makes those 2 (rate 1/2) or 4 (rate 1/3) vectors
once; each group is then fixed code with one of them. The 256 decisions go into the reference's own 32 bytes a
step: the eight "b > a" lanes times -(4^k), the "e > c" lanes doubled, summed by the 40-bit accumulator.
"""
import sys

GEN = {2: (0x11d, 0x1af), 3: (0x1ed, 0x19b, 0x127)}     # 25.212 4.2.3.1, bit i = the bit i steps old (as wcdma.c)
WORK = ('q0', 'q1', 'q2', 'q3', 'q4')                    # working registers; q5, q6: branch metrics; q7: weights


def par(x):
    return bin(x).count('1') & 1


def classes(rate):
    out = [sum(par(2 * p & g) << j for j, g in enumerate(GEN[rate])) for p in range(128)]
    for g in range(16):
        assert all(out[8 * g + l] == out[l] ^ out[8 * g] for l in range(8))
    top, full = 1 << (rate - 1), (1 << rate) - 1
    # class c of a group -> (vector index, sign): the index has the top soft value positive
    return out[:8], [(c, 1) if c < top else (full - c, -1) for c in (out[8 * g] for g in range(16))]


def emit(rate, o):
    base, cls = classes(rate)
    nmv = 1 << (rate - 1)
    f = f'k9_acs{rate}_pie'
    L = f'.Lk9{rate}_'

    # which vector sits in q5/q6 for each group (the one needed latest goes out), and the reloads
    regs, loads, where = {}, [], []
    for g, (idx, _) in enumerate(cls):
        if idx not in regs.values():
            if len(regs) < 2:
                regs[('q5', 'q6')[len(regs)]] = idx
            else:
                nxt = {r: next((h for h in range(g, 16) if cls[h][0] == i), 99) for r, i in regs.items()}
                r = max(nxt, key=nxt.get)
                regs[r] = idx
                loads.append((g, r, idx))
        where.append(next(r for r, i in regs.items() if i == idx))
    first = {}
    for g, r in enumerate(where):
        if cls[g][0] not in first.values() and r not in first:
            first[r] = cls[g][0]
    stored = sorted({i for _, _, i in loads})
    slot = {i: k for k, i in enumerate(stored)}             # slot k at a14 + 16 + 16 k

    o(f'/* void {f}(struct k9_job *): see wcdma.c. Made by gen_k9.py. */')
    o(f'\t.section .text.{f}, "ax"')
    o('\t.align 4')
    o(f'\t.global {f}')
    o(f'\t.type {f}, @function')
    o(f'{f}:')
    for s in ('entry a1, 32', 'l32i a3, a2, 0', 'l32i a4, a2, 4', 'l32i a5, a2, 8', 'l32i a6, a2, 12',
              'l32i a13, a2, 16', 'l32i a2, a2, 20', f'beqz a4, {L}ret', 'addmi a7, a6, 512',
              'addmi a14, a6, 1024', 'addi a14, a14, 16', 's32i a2, a14, 8', 'movi a9, 0', 'ssai 0',
              'ee.zero.accx', 'ee.vld.128.ip q7, a13, 16'):
        o('\t' + s)
    o(f'{L}step:')
    # the soft values of the step, each in all lanes, times the signs of group 0
    if rate == 2:
        seq = ['l8ui a8, a3, 0', 'l8ui a15, a3, 1', 'addi a3, a3, 2', 'sext a8, a8, 7', 's16i a8, a14, 0',
               'ee.vldbc.16 q0, a14', 'sext a15, a15, 7', 's16i a15, a14, 0', 'ee.vldbc.16 q1, a14',
               'ee.vld.128.ip q2, a13, 16', 'ee.vld.128.ip q3, a13, -16', 'mov a10, a6', 'ee.vmul.s16 q0, q0, q2',
               'ee.vmul.s16 q1, q1, q3', 'addmi a11, a6, 256', 'mov a12, a7']
        mv = {0: 'ee.vadds.s16 {d}, q1, q0', 1: 'ee.vsubs.s16 {d}, q1, q0'}
        tmp = []
    else:
        seq = ['l8ui a8, a3, 0', 'l8ui a15, a3, 1', 'ee.vld.128.ip q3, a13, 16', 'sext a8, a8, 7', 's16i a8, a14, 0',
               'ee.vldbc.16 q0, a14', 'l8ui a8, a3, 2', 'sext a15, a15, 7', 's16i a15, a14, 0', 'ee.vldbc.16 q1, a14',
               'sext a8, a8, 7', 's16i a8, a14, 0', 'ee.vldbc.16 q2, a14', 'ee.vld.128.ip q4, a13, 16',
               'ee.vmul.s16 q0, q0, q3', 'ee.vld.128.ip q3, a13, -32', 'ee.vmul.s16 q1, q1, q4', 'addi a3, a3, 3',
               'ee.vmul.s16 q2, q2, q3', 'mov a10, a6', 'ee.vadds.s16 q3, q0, q1', 'ee.vsubs.s16 q4, q0, q1']
        mv = {0: 'ee.vadds.s16 {d}, q2, q3', 1: 'ee.vsubs.s16 {d}, q2, q4', 2: 'ee.vadds.s16 {d}, q2, q4',
              3: 'ee.vsubs.s16 {d}, q2, q3'}
        tmp = ['addmi a11, a6, 256', 'mov a12, a7']
    for s in seq:
        o('\t' + s)
    for r, i in first.items():
        o('\t' + mv[i].format(d=r))
    inreg = {i: r for r, i in first.items()}
    if stored:                                              # the vectors that come back later, to their slots
        o('\taddi a14, a14, 16')
        hops = [slot[i] for _, _, i in loads]               # the slots in the order they are read again
        for k, i in enumerate(stored):
            src = inreg.get(i)
            if src is None:
                src = ('q0', 'q1')[k % 2]
                o('\t' + mv[i].format(d=src))
            o(f'\tee.vst.128.ip {src}, a14, {16 * (hops[0] - k) if k == len(stored) - 1 else 16}')
    for s in tmp:
        o('\t' + s)
    o('\tee.vld.128.ip q0, a10, 16')
    o('\tee.vld.128.ip q1, a11, 16')
    lo, hi, a, b, c = WORK
    pend, nload = None, 0
    for g, (idx, sign) in enumerate(cls):
        m = where[g]
        add, sub = ('ee.vadds.s16', 'ee.vsubs.s16') if sign > 0 else ('ee.vsubs.s16', 'ee.vadds.s16')
        last = g == 15
        st = (lambda k: f'.st.incp {pend[k]}, a12,') if pend else (lambda k: '')
        o(f'\t/* old states {8 * g}.. and {8 * g + 128}.., class {"+-"[sign < 0]}{idx} */')
        o(f'\t{add}{st(0)} {a}, {lo}, {m}')
        o(f'\t{sub}{st(1)} {b}, {hi}, {m}')
        o(f'\tee.vmax.s16 {b}, {a}, {b}')
        o(f'\tee.vcmp.gt.s16 {a}, {b}, {a}')
        o(f'\tee.vmulas.s16.accx {a}, q7' if last else f'\tee.vmulas.s16.accx.ld.ip {c}, a10, 16, {a}, q7')
        o(f'\t{sub} {a}, {lo}, {m}')
        o(f'\t{add} {hi}, {hi}, {m}')
        for h, r, i in loads:                               # the next group's vector, if it has to come back
            if h == g + 1:
                nload += 1
                nxt = slot[loads[nload][2]] if nload < len(loads) else -1   # after the last: back to the step's scratch
                o(f'\tee.vld.128.ip {r}, a14, {16 * (nxt - slot[i])}')
        o(f'\tee.vmax.s16 {lo}, {a}, {hi}')
        o(f'\tee.vcmp.gt.s16 {a}, {lo}, {a}')
        o(f'\tee.vadds.s16 {a}, {a}, {a}')
        o(f'\tee.vmulas.s16.accx {a}, q7' if last else f'\tee.vmulas.s16.accx.ld.ip {hi}, a11, 16, {a}, q7')
        o(f'\tee.vzip.16 {b}, {lo}')
        o('\tee.srs.accx a8, a9, 0')
        o('\tee.zero.accx')
        o(f'\ts16i a8, a5, {2 * g}')
        pend = (b, lo)
        lo, c = c, lo
    o(f'\tee.vst.128.ip {pend[0]}, a12, 16')
    o(f'\tee.vst.128.ip {pend[1]}, a12, 16')
    for s in ('mov a8, a6', 'mov a6, a7', 'mov a7, a8', 'addi a5, a5, 32', 'addi a2, a2, -1', f'beqz a2, {L}norm'):
        o('\t' + s)
    o(f'{L}next:')
    o('\taddi a4, a4, -1')
    o(f'\tbnez a4, {L}step')
    o(f'{L}ret:')
    o('\tretw.n')
    # every `period` steps: all 256 sums less the first (the last load reads 16 bytes past the 512)
    o(f'{L}norm:')
    for s in ('l32i a2, a14, 8', 'ee.vldbc.16 q4, a6', 'mov a10, a6', 'mov a12, a6', 'movi a8, 16',
              'ee.vld.128.ip q0, a10, 16', f'loopnez a8, {L}normend', 'ee.vsubs.s16.ld.incp q1, a10, q2, q0, q4',
              'ee.vst.128.ip q2, a12, 16', 'ee.vsubs.s16.ld.incp q0, a10, q3, q1, q4', 'ee.vst.128.ip q3, a12, 16'):
        o('\t' + s)
    o(f'{L}normend:')
    o(f'\tj {L}next')
    o(f'\t.size {f}, . - {f}')
    o('')
    return base


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else '.'
    lines = ['/* SPDX-License-Identifier: AGPL-3.0-or-later */']
    tabs = {r: emit(r, lines.append) for r in (2, 3)}
    open(f'{folder}/k9_pie.S', 'w').write('\n'.join(lines))
    h = ['/* Made by gen_k9.py: the decision weights -(4^k), then group 0\'s sign of each soft value. */']
    for r, base in tabs.items():
        rows = [[-(4 ** k) for k in range(8)]] + [[-1 if b >> j & 1 else 1 for b in base] for j in range(r)]
        h.append(f'static const int16_t k9_tab{r}[{8 * len(rows)}] __attribute__((aligned(16))) = {{')
        h += ['\t' + ', '.join(str(v) for v in row) + ',' for row in rows]
        h.append('};')
    open(f'{folder}/k9_tab.h', 'w').write('\n'.join(h) + '\n')


main()
