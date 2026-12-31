# SPDX-License-Identifier: AGPL-3.0-or-later
# nb_ul.c hears phone.py: preambles, blocks and acknowledgements, late, off frequency, by a wrong crystal and in noise. ul_test.py <library> [rounds]
import ctypes as C, os, sys
import numpy as np
import phone
from ul_test_types import Air, Ear, Knock, Result, Up
lib = C.CDLL(sys.argv[1], os.RTLD_LAZY); rounds = int(sys.argv[2]) if len(sys.argv) > 2 else 20
lib.nb_knock.restype = lib.nb_up.restype = C.c_bool
rng = np.random.default_rng(5)
store = (C.c_int16 * (2 * 20000))()
work = np.zeros(12000, np.uint8); work = work[-work.ctypes.data % 16:]

def air(*a):          # as a receiver takes it whose crystal is wrong by up to 30 ppm: hear() is told
    global ppm
    ppm = rng.choice((-30, -21.5, 30, rng.uniform(-30, 30))); return phone.air(*a, rate=16e6 * (1 + ppm * 1e-6))
def hear(words, begin, hz=0., late=0.):      # begin: us from the capture's start to the subframe's
    e = Ear(C.cast(store, C.POINTER(C.c_int16)), 0, 20000, 0, 0, 0, 0)
    for i in range(0, len(words), 8192):
        w = np.ascontiguousarray(words[i:i + 8192]); lib.nb_ear_put(C.byref(e), w.ctypes.data_as(C.c_void_p), len(w))
    lib.nb_ear_level(C.byref(e))
    tune = 1 / (1 + ppm * 1e-6); return Air(e.iq, e.n, 31.5 / 16 * tune - begin, 4. * tune, hz, late)

bad = 0
def report(name, good, of, extra='', least=None):
    global bad
    ok = good >= (of if least is None else least); bad += not ok; print('%s %s: %d of %d%s' % ('PASS' if ok else 'FAIL', name, good, of, extra))

for snr in (30, 6, 3):                        # of a tone of 15 kHz with the preamble's power
    good, err, off = 0, [], []
    for r in range(rounds):
        tone, late, hz = int(rng.integers(12)), rng.uniform(5, 35), rng.uniform(-1200, 1200)
        a = hear(air(phone.nprach(tone), 6.2e-3, -300, late, hz, 20, 20 * 10 ** (-snr / 20), rng), -300)      # the first 0.3 ms are not heard
        k = Knock()
        if lib.nb_knock(C.byref(a), 2, C.c_double(0), C.byref(k)) and k.tone == tone and abs(k.late - late) < 6: good += 1; err.append(k.late - late); off.append(k.hz - hz)
    report('preamble, %d dB' % snr, good, rounds, ', late to %.1f us, offset to %.0f Hz' % (np.std(err), np.std(off)) if err else '', rounds * 9 // 10 if snr == 3 else None)      # at 3 dB one in 40 is missed (18 of 800; 23 of 800 with the wrong crystals): the device knocks again
false = 0
for r in range(5 * rounds):
    a = hear(air([], 6.2e-3, 0, 0, 0, 0, 3, rng), 0); k = Knock(); false += lib.nb_knock(C.byref(a), 2, C.c_double(0), C.byref(k))
report('no preamble in noise', 5 * rounds - false, 5 * rounds)

for bits, units, order, tone, snr in ((88, 1, 2, 8, 30), (88, 1, 2, 8, 7), (88, 4, 1, 8, 2), (472, 4, 2, 8, 30), (472, 4, 2, 0, 8), (1000, 8, 2, 11, 9)):
    good, off = 0, []
    for r in range(rounds):
        msg = [int(b) for b in rng.integers(0, 2, bits)]; sf, sfn = int(rng.integers(10)), int(rng.integers(1024)); rnti = int(rng.integers(1, 0xfff0)); pci = int(rng.integers(252)) * 2
        late, hz = rng.uniform(5, 30), rng.uniform(-1200, 1200)
        w = air(phone.npusch(pci, rnti, sfn, sf, tone, order, units, msg), (8 * units + 1.2) * 1e-3, 700, late, hz + rng.uniform(-150, 150), 20, 20 * 10 ** (-snr / 20), rng)
        a = hear(w, 700, hz, late + rng.uniform(-1, 1)); u = Up(pci, rnti, 10 * sfn + sf, tone, bits, units, order); x = Result(); pdu = (C.c_uint8 * 200)()
        ok = lib.nb_up(C.byref(a), C.byref(u), work.ctypes.data_as(C.c_void_p), pdu, C.byref(x))
        good += ok and bytes(pdu[:bits // 8]) == np.packbits(msg).tobytes()
    report('%d bits in %d ms, order %d, tone %d, %d dB' % (bits, 8 * units, order, tone, snr), good, rounds, ', read as %.1f dB' % x.snr)

for snr in (30, 6):
    good = 0
    for r in range(rounds):
        ack, sf, sfn, rnti, pci, tone = int(rng.integers(2)), int(rng.integers(10)), int(rng.integers(1024)), int(rng.integers(1, 0xfff0)), int(rng.integers(252)) * 2, int(rng.integers(4))
        late, hz = rng.uniform(5, 30), rng.uniform(-1200, 1200)
        w = air(phone.npusch(pci, rnti, sfn, sf, tone, 1, 1, ack=ack), 3.2e-3, 700, late, hz + rng.uniform(-150, 150), 20, 20 * 10 ** (-snr / 20), rng)
        a = hear(w, 700, hz, late); u = Up(pci, rnti, 10 * sfn + sf, tone, 0, 1, 1); x = Result()
        good += lib.nb_ack(C.byref(a), C.byref(u), C.byref(x)) == ack
    report('acknowledgement, %d dB' % snr, good, rounds, ', read as %.1f dB' % x.snr)
none = 0
for r in range(5 * rounds):
    a = hear(air([], 3.2e-3, 0, 0, 0, 0, 3, rng), 700); u = Up(2, 257, 5, 3, 0, 1, 1); x = Result(); none += lib.nb_ack(C.byref(a), C.byref(u), C.byref(x)) < 0
report('no acknowledgement in noise', none, 5 * rounds)
sys.exit(bad > 0)
