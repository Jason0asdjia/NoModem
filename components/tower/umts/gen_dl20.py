#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
# The cell's two vector functions (wcdma_dl.h), written at build time: 20 MS/s of content, every value written to the DAC bank twice. A block is 24 chips =
# 125 values = 250 DAC words, built as 8 vectors of 16 values: each the sum of 12 table entries, chosen by 6 chips
# of each of the three streams (weight 4, 2, 1) on each axis, in two windows.   python3 gen_dl20.py OUT.S
import sys
out = []
def e(s): out.append("\t" + s.replace(" ", "\t", 1))
def lab(s): out.append(s + ":")

WORDS = ("a4", "a5", "a6", "a7", "a0", "a11")       # the streams' next 32 chips: weight 4 I, Q; 2 I, Q; 1 I, Q
ROW = 200                                           # bytes from one stream to the next: wcdma_dl.y

def stream_words():
    """The six streams' 32 chips from the bit position, which moves on by 12; a8, a9 are used."""
    for s in ("l32i a8, a2, 12", "l32i a9, a2, 16", "srli a4, a8, 5", "ssr a8", "addi a8, a8, 12", "slli a4, a4, 2", "s32i a8, a2, 12", "add a9, a9, a4",
              "l32i a4, a9, 0", "l32i a8, a9, 4"): e(s)
    for i in range(1, 6):
        e(f"l32i {WORDS[i]}, a9, {ROW * i}"); e(f"src {WORDS[i - 1]}, a8, {WORDS[i - 1]}"); e(f"l32i a8, a9, {ROW * i + 4}")
    e(f"src {WORDS[5]}, a8, {WORDS[5]}"); e("ssai 6")

# A table of one vector and window: 64 entries of 16 bytes. The word holds 4 older chips below the pattern: they land
# in the address's low 4 bits, which a 128-bit load ignores. A sum waits one instruction for its load: `late`.
def look(q, t, word, shift, base0, base1, more, late):
    """Both windows of one stream into q and t; returns their sum, to be done later."""
    e(f"extui a8, {word}, {shift}, 10")
    if late: e(late.pop(0))
    e(f"extui a9, {word}, {shift + 6}, 10")
    if late: e(late.pop(0))
    e(f"add a8, a8, {base0}"); e(f"add a9, a9, {base1}")
    if more: e(f"addmi a9, a9, {more}")
    e(f"ee.vld.128.ip {q}, a8, 0"); e(f"ee.vld.128.ip {t}, a9, 0")
    return [f"ee.vadds.s8 {q}, {q}, {t}"]

def axis(sh, w4, w2, w1, q, t, late):
    late = look(q, t, w4, sh, "a12", "a13", 0, late)
    late = look("q2", "q3", w2, sh, "a14", "a15", 0, late) + [f"ee.vadds.s8 {q}, {q}, q2"]
    return look("q2", "q3", w1, sh, "a10", "a10", 1024, late) + [f"ee.vadds.s8 {q}, {q}, q2"]

def pack(qi, qq, f1, f2, t):
    """16 values of I and Q (8 bits) -> 32 DAC words, each value twice."""
    e(f"ee.vzip.8 {qi}, {qq}"); e(f"ee.zero.q {f1}"); e(f"ee.zero.q {f2}")
    e(f"ee.vzip.8 {qi}, {f1}"); e(f"ee.vzip.8 {qq}, {f2}")
    regs = (qi, f1, qq, f2)                                          # 4 values each, as I and Q in 16-bit lanes
    for r in regs: e(f"ee.vmul.u16 {r}, {r}, q7")
    for r in regs:
        e(f"ee.vsr.32 {t}, {r}"); e(f"ee.vsr.32 {r}, {r}"); e(f"ee.vzip.32 {r}, {t}")
        e(f"ee.vst.128.ip {r}, a3, 16"); e(f"ee.vst.128.ip {t}, a3, 16")

def vector(vv, funnel, sch, more, last):
    late = axis(3 * vv, "a4", "a6", "a0", "q0", "q1", [])
    late = axis(3 * vv, "a5", "a7", "a11", "q1", "q4", late)
    for r in ("a12", "a13", "a14", "a15", "a10") if more else ():
        e(f"addmi {r}, {r}, 2048")
        if late and r != "a12": e(late.pop(0))
    for s in late: e(s)
    if sch:                                                          # the stored piece: P-SCH on I; on Q minus what the SCH's +1 chips made
        for s in ("l32i a8, a2, 32", "ee.vld.128.ip q2, a8, 16", "ee.vld.128.ip q4, a8, 16", "s32i a8, a2, 32",
                  "ee.vadds.s8 q0, q0, q2", "ee.vadds.s8 q1, q1, q4"): e(s)
    if funnel:                                                       # one value later: to the word boundary
        e("ee.src.q.qup q2, q6, q0"); e("ee.src.q.qup q3, q5, q1")
        pack("q2", "q3", "q0", "q1", "q4")
    else:
        if last: e("ee.src.q q6, q0, q0"); e("ee.src.q q5, q1, q1")  # the block's last value to the end, for the next block
        pack("q0", "q1", "q2", "q3", "q4")

def body(funnel, sch):
    for v in range(8):
        if v == 4: stream_words()
        vector(v % 4, funnel, sch, v < 7, v == 7)

def run(name, sch):
    out.append("\t.align\t4"); out.append(f"\t.global\t{name}"); out.append(f"\t.type\t{name}, @function")
    lab(name)
    for s in ("entry a1, 32", "s32i a0, a2, 40", "l32i a3, a2, 0", "l32i a8, a2, 36", "ee.vld.128.ip q7, a8, 0",
              "addi a8, a2, 48", "ee.vld.128.ip q6, a8, 16", "ee.vld.128.ip q5, a8, 0"): e(s)
    lab(f".L{name}_block")
    stream_words()
    for s in ("l32i a12, a2, 20", "l32i a14, a2, 24", "l32i a10, a2, 28", "l32i a8, a2, 8", "addmi a13, a12, 1024", "addmi a15, a14, 1024",
              f"beqz a8, .L{name}_aligned", "movi a9, 15", "wur.sar_byte a9"): e(s)
    body(True, sch)
    e("addi a3, a3, 16")                                             # after an odd block: 4 words back in all
    e(f"j .L{name}_tail")
    lab(f".L{name}_aligned")
    e("movi a9, 13"); e("wur.sar_byte a9")
    body(False, sch)
    lab(f".L{name}_tail")                                            # after an even block: 8 words back
    for s in ("l32i a8, a2, 8", "movi a9, 1", "sub a8, a9, a8", "s32i a8, a2, 8", "l32i a8, a2, 4", "addi a3, a3, -32", "addi a8, a8, -1",
              "s32i a8, a2, 4", f"beqz a8, .L{name}_done", f"j .L{name}_block"): e(s)
    lab(f".L{name}_done")
    for s in ("addi a8, a2, 48", "ee.vst.128.ip q6, a8, 16", "ee.vst.128.ip q5, a8, 0", "s32i a3, a2, 0", "l32i a0, a2, 40", "retw.n"): e(s)
    out.append(f"\t.size\t{name}, . - {name}")

out.append("/* Made by gen_dl20.py. WCDMA downlink, 20 MS/s of content written twice, for the ESP32-S3's vector unit. */")
out.append("/* job (a2): +0 dst (16-byte aligned), +4 blocks, +8 block index mod 2, +12 bit position, +16 the six streams,")
out.append(" * +20..+28 the tables of weight 4, 2, 1, +32 stored SCH piece, +36 pack multipliers, +40 a0, +48 and +64: the last 16 values of I and Q. */")
out.append('\t.section\t.iram1.wcdma, "ax"')
run("wcdma20_run_plain", False)
run("wcdma20_run_sch", True)
open(sys.argv[1], "w").write("\n".join(out) + "\n")
