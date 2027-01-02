# SPDX-License-Identifier: AGPL-3.0-or-later
# Several devices (device.py) at one cell. many_test.py <library> <devices> [share of blocks lost, each way] [start]. A start: two devices knock in the same moment, with the
# same tone (even starts) or with two (odd ones), the others within 3 s. Then, each with a time limit: all are signed in and connected; each has its own pings back; a text to each,
# one from each; one device vanishes, the others go on, and its place is free again; two strangers with a connected device's number but without its keys do not throw it out; one
# that never says why it came loses its place; one that rests is called while the others are connected.
import ctypes as C, os, struct, sys, types
import numpy as np
import device, phone
from device import Phone, esm, ping, udp
from ul_test_types import Ear, Air, Tone
lib = C.CDLL(sys.argv[1], os.RTLD_LAZY); N = int(sys.argv[2]); LOSS = float(sys.argv[3]) if len(sys.argv) > 3 else 0; START = int(sys.argv[4]) if len(sys.argv) > 4 else 0; AHEAD = 12
device.LOSS = LOSS; device.many = True; device.talk = 'TALK' in os.environ; device.rng = rng = np.random.default_rng(1000 + START)
heard = []
pc, asked, crowd = [], 0, -99999       # the PC: packets for the devices; when the cell asked for one; when it was full
def hears(t):
    global asked, crowd
    if b'full' in t: crowd = air
    if t[:3] == b'ip?': asked = air + 1; return
    if t[:2] == b'ip': return
    heard.append(t.decode().rstrip()); print('             cell:', heard[-1]) if device.talk else None
said = C.CFUNCTYPE(None, C.c_char_p)(hears); lib.test_say(said); lib.test_begin(1, max(N, 1))
P = [Phone(i, rng.uniform(8, 26), rng.uniform(-400, 400)) for i in range(N)]; wake = [1000, 1000] + [int(rng.integers(1000, 4000)) for _ in range(N - 2)]
for p, w in zip(P, wake): p.wake = w
tone = int(rng.integers(12)); first = {0: tone, 1: tone if START % 2 == 0 else (tone + 5) % 12}
made, silences, tones, store, air = 0, {}, {}, (C.c_int16 * 20000)(), 0
gone, strangers = set(), []        # devices that have vanished; those with a copied number and without its keys
def step():
    global made, air
    global asked
    C.c_int64.in_dll(lib, 'test_ms').value = air + 1
    if asked and (pc or air > asked + 300): q = pc.pop(0) if pc else b''; b = struct.pack('>H', len(q)) + q; lib.test_port(b, len(b)); asked = 0
    while made <= air + AHEAD:
        s = ((Tone * 12) * 14)(); q = lib.nb_site_subframe(made, s); tones[made] = np.frombuffer(s, np.complex64).reshape(14, 12).copy()
        if q: assert not any(a < made + q and made < a + b for a, b in silences.items()), 'two silences'; silences[made] = q
        made += 1
    quiet = any(a <= air < a + b for a, b in silences.items()); s = tones.pop(air)
    for p in P + strangers:
        if p in P and p.card in gone: p.sends = []; continue
        had = p.ra; p.hear(air, s, quiet)
        if had is None and p.ra and p.card in first and not p.log:      # the first knock of the first two
            p.ra['tone'] = first.pop(p.card); p.sends[-1] = (p.sends[-1][0], phone.nprach(p.ra['tone']))
        if p.rnti: p.want = (p.state == 'attached' or air > p.grant + 2000) and (bool(p.tx) or bool(p.unacked) and air > p.polled + device.POLL)
    for a, b in list(silences.items()):
        if air != a + b - 1: continue
        parts = [([(x[0] + (at - a) * 1e-3, *x[1:]) for at, sy in p.sends for x in sy if a - 1 < at < a + b], p.late, p.off) for p in P + strangers]
        parts = [x for x in parts if x[0] and rng.random() >= LOSS] or [([], 0, 0)]
        w = np.ascontiguousarray(phone.air(parts[0][0], (b - 1.2) * 1e-3, -300, parts[0][1], parts[0][2], 20, 20 * 10 ** (device.NOISE / 20), rng, others=parts[1:]))
        e = Ear(C.cast(store, C.POINTER(C.c_int16)), 0, 10000, 0, 0, 0, 0); lib.nb_ear_put(C.byref(e), w.ctypes.data_as(C.c_void_p), len(w)); lib.nb_ear_level(C.byref(e))
        x = Air(e.iq, e.n, 31.5 / 16 + 300, 4., 0., 0.); lib.test_heard(a, C.byref(x)); del silences[a]
        for p in P + strangers: p.sends = [t for t in p.sends if t[0] >= a + b]
    air += 1
story = []; mark = 0
def until(what, done, limit):       # seconds; a lossy link gets more
    began = air; limit *= 1000 * (1 + 10 * LOSS)
    while not done():
        if air > began + limit:
            print('FAIL %s: not in %.0f s (%d devices, loss %g, start %d); %s' % (what, limit / 1000, N, LOSS, START, ', '.join('%d %s%s' % (p.card, p.state, ' connected' if p.rnti else '') for p in P))); sys.exit(1)
        step()
    story.append((what, (air - began) / 1000))
sends = {}
def say(p, seq, size):      # a ping, on the connection or out of a rest; again after 6 s, as an app would
    m = ping(p, seq, size); sends[p.card] = [seq, size, m, air, len(p.replies)]; p.send(p.nas(esm(m))) if p.rnti and not p.over else p.back(esm(m))
def answered(p):
    seq, size, m, at, k = sends[p.card]
    for r in p.replies[k:]: assert r[12:20] == bytes([10, 45, 0, 1]) + p.ip, 'a packet for another one'
    if any(r[28:] == m[28:] and r[20:21] == b'\0' for r in p.replies[k:]): return True
    if air > at + 6000 and p.state == 'attached' and not p.over and not p.call and (not p.rnti or not p.tx): say(p, seq, size)
    return False
others = lambda: [p for p in P if p.card not in gone]
until('all signed in', lambda: all(p.state == 'attached' for p in P), 10 + 3 * N if N < 5 else 15 + 10 * N)
until('all have sent all', lambda: all(not p.tx and not p.unacked for p in P if p.rnti), 10)
for k in range(3):
    for p in P: say(p, 10 * k + p.card, 20 + 6 * p.card + 30 * k)
    until('a ping each', lambda: all([answered(p) for p in P]), 5 + 2 * N if N < 5 else 15 + 8 * N)
for p in P: assert lib.nb_site_text(b'9991000%d' % (p.card + 1), b'For device %d' % p.card) == 0
until('a text to each', lambda: all(p.text for p in P), 15 + 3 * N if N < 5 else 15 + 10 * N); assert all(p.text == 'For device %d' % p.card for p in P), 'a text for another one'
for p in P:
    number, letters = b'\x08\x81\x51\x55\x10\x00', 'From %d' % p.card; v = sum(ord(c) << 7 * i for i, c in enumerate(letters)).to_bytes((7 * len(letters) + 7) // 8, 'little')
    tp = b'\x01\x05' + number + b'\x00\x00' + bytes([len(letters)]) + v; rp = b'\x00\x07\x00\x05\x91\x51\x55\x00\x01' + bytes([len(tp)]) + tp; cp = b'\x09\x01' + bytes([len(rp)]) + rp
    p.cp = cp; p.send(p.nas(b'\x07\x63' + bytes([len(cp)]) + cp)) if p.rnti else p.back(cp); p.cp_at = air
def all_told():
    for p in P:
        if not p.taken and air > p.cp_at + 8000 and not p.rnti and not p.over and not p.call: p.back(p.cp); p.cp_at = air
    return all(any('from card %d to 15550100: From %d' % (p.card, p.card) in h for h in heard) for p in P)
until('a text from each', all_told, 10 + 3 * N if N < 5 else 15 + 10 * N)
if N > 1:
    for p in P: say(p, 50 + p.card, 40)
    until('a ping each again', lambda: all([answered(p) for p in P]), 5 + 2 * N if N < 5 else 15 + 8 * N)
    lost = next(p for p in P if p.rnti); gone.add(lost.card); mark = len(heard)         # in the middle of its connection
    for k in range(4):
        for p in others(): say(p, 60 + 10 * k + p.card, 40)
        until('the others go on', lambda: all([answered(p) for p in others()]), 5 + 2 * N if N < 5 else 15 + 8 * N)
    until('its place is free', lambda: any('device %d: the connection is over' % lost.card in h for h in heard[mark:]), 25)
    r = next(p for p in P if p is not lost)
    say(r, 90, 40); until('a ping', lambda: answered(r), 15 if N < 5 else 45)
    for kind in 'a return', 'a sign-in':        # by a stranger with the number of a device that is connected: it does not lose its place
        z = Phone(r.card, 20., 100.); z.false = True; z.kasme, z.kenc, z.kint, z.ksi, z.ip = bytes(32), bytes(16), bytes(16), r.ksi, r.ip; strangers[:] = [z]; assert r.rnti; was = r.rnti; mark = len(heard); stays = lambda: r.rnti == was and not r.over or air < crowd + 20000     # (with a full table a turn ends after 10 s)
        if kind == 'a return': z.state = 'attached'; z.want = False; z.back()
        until('a stranger: ' + kind, lambda: z.over or z.refused, 12); step(); strangers.clear(); assert stays(), 'thrown out by a stranger'
        say(r, 91, 40); until('a ping', lambda: answered(r), 15 if N < 5 else 45); assert stays(), 'thrown out by a stranger'
    z = Phone(r.card, 20., 100.); z.send = lambda *a: None; z.state, z.call, z.want = 'attached', b'-', True; strangers[:] = [z]; mark = len(heard)      # it gets a place and does not say why
    def unused():
        if z.rnti and air > z.grant + 7000: z.rnti, z.want = 0, True       # the cell let it go before
        return any('did not begin' in h for h in heard[mark:])
    until('a place without use is free', unused, 20 if N < 5 else 45); strangers.clear()
    nobody = types.SimpleNamespace(ip=r.ip[:3] + b'\x63'); m = [udp(q, 7, 5000, b'nobody', src=(192, 0, 2, 1)) for q in (nobody, r)]; k = len(r.replies); pc.extend(m)
    until('a packet behind one for nobody', lambda: any(x[28:] == m[1][28:] for x in r.replies[k:]), 4)
    for limit in 14, 4, 4:      # a server's packet for the one that is gone, then one for another: it does not wait long, and after the first time not at all
        m = [udp(q, 7, 5000, bytes([limit]) * 40, src=(192, 0, 2, 1)) for q in (lost, r)]; k = len(r.replies); pc.extend(m)
        until('a packet behind one for the lost one', lambda: any(x[28:] == m[1][28:] for x in r.replies[k:]), limit)
    if N > 2:       # it rests, the others go on; then it is called
        def busy():
            for p in others():
                if p is not r and answered(p) and air > sends[p.card][3] + 1500: say(p, 100 + (air >> 4) % 1000, 40)
            return True
        for p in others(): r is p or say(p, 100, 40)
        until('one rests, the others go on', lambda: busy() and r.rnti == 0 and not r.over and any(p.rnti for p in others() if p is not r), 30 if N < 5 else 60); r.text = None
        assert lib.nb_site_text(b'9991000%d' % (r.card + 1), b'Wake up') == 0
        until('it is called meanwhile', lambda: busy() and r.text == 'Wake up', 15 if N < 5 else 150)     # (eight that all want something on four places: it is refused several times)
print('PASS %d devices, loss %g, start %d: %s' % (N, LOSS, START, ', '.join('%s %.1f s' % x for x in story)))
