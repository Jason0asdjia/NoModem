# SPDX-License-Identifier: AGPL-3.0-or-later
# A device in Python (device.py) against the whole cell (nb_site.c, nb_dl.c, nb_ul.c and the shared core), over the air's timetable.
# site_test.py <library> [noise under a tone, dB] [share of its blocks and of the cell's that are lost]
import collections, ctypes as C, os, queue, socket, struct, sys, time, types
import numpy as np
import device, phone
from device import Phone, eia2, esm, ping, udp, packet
from ul_test_types import Ear, Air, Tone
lib = C.CDLL(sys.argv[1], os.RTLD_LAZY); AHEAD = 12
device.NOISE = float(sys.argv[2]) if len(sys.argv) > 2 else -30; device.LOSS = float(sys.argv[3]) if len(sys.argv) > 3 else 0

lib.test_begin(1, 1); p = Phone(); made, silences, tones = 0, {}, {}; store = (C.c_int16 * 20000)(); pings, end = 0, None
def steps():        # what happens after the sign-in and five pings, each from a rest
    yield 'five pings', lambda: True
    yield 'the cell lets go', lambda: p.rnti == 0 and not p.over
    m = ping(p, 9, 100); p.back(b'\x52\x00\xeb' + struct.pack('>H', len(m)) + m); k = len(p.replies)
    yield 'back with a ping', lambda: len(p.replies) > k and p.replies[-1][28:] == m[28:]
    lib.nb_site_ping(2)
    yield 'the cell pings the device', lambda: count(8) >= 5
    lib.nb_site_ping(0)
    yield 'it rests', lambda: p.rnti == 0 and not p.over
    assert lib.nb_site_text(b'99910001', b'Hello, device') == 0
    yield 'a text by paging', lambda: p.text == 'Hello, device'
    yield 'it rests again', lambda: p.rnti == 0 and not p.over
    number, letters = b'\x08\x81\x51\x55\x10\x00', 'Hi cell'; v = sum(ord(c) << 7 * i for i, c in enumerate(letters)).to_bytes(7, 'little')
    tp = b'\x01\x05' + number + b'\x00\x00' + bytes([len(letters)]) + v; rp = b'\x00\x07\x00\x05\x91\x51\x55\x00\x01' + bytes([len(tp)]) + tp; p.back(b'\x09\x01' + bytes([len(rp)]) + rp)
    yield 'its own text, from a rest', lambda: p.taken and 'Hi cell' in ''.join(heard)
    yield 'it rests', lambda: p.rnti == 0 and not p.over
    p.old = p.kasme, p.kenc, p.kint, p.up, p.down, p.ksi; p.state = 'off'; p.want = True
    yield 'a new sign-in breaks off', lambda: p.old is None and p.rnti == 0
    m = ping(p, 10, 40); p.back(b'\x52\x00\xeb' + struct.pack('>H', len(m)) + m); k = len(p.replies)
    yield 'back with the old keys', lambda: len(p.replies) > k and p.replies[-1][28:] == m[28:]
    back = lambda m: p.replies and p.replies[-1][20:22] == m[22:24] and p.replies[-1][28:] == m[28:]
    p.send(p.nas(esm(udp(p, 5000, 53, b'\x12\x34\1\0\0\1\0\0\0\0\0\0\7example\3com\0\0\1\0\1', (10, 45, 0, 1)))))
    yield 'a name', lambda: p.replies[-1][28:32] == b'\x12\x34\x81\x80' and p.replies[-1][-4:] == bytes([192, 0, 2, 1])
    a = udp(p, 5000, 7, bytes(i & 255 for i in range(548))); p.send(p.nas(esm(a)))
    yield '576 bytes to the internet and back', lambda: back(a)
    p.tcp = Page(p)
    yield 'a page of 3000 bytes', lambda: p.tcp.end and p.tcp.got == PAGE
    yield 'it rests', lambda: p.rnti == 0 and not p.over
    b = udp(p, 5000, 7, bytes(i & 255 for i in range(500))); p.back(esm(b))
    yield '528 bytes from a rest and back', lambda: back(b)
    yield 'it rests', lambda: p.rnti == 0 and not p.over and air % 10240 == 0
    device.PCI = 3; lib.test_begin(2, 1)       # the cell was off, and all is forgotten; an odd number has other free subframes; its new area makes the device report (24.301 5.5.3.2.2)
    b = bytes([p.up & 255]) + b'\x07\x48' + bytes([p.ksi << 4]) + b'\x0b\xf6\x00\xf1\x10\x80\x01\x01\xc0\0\0\1' + b'\x5c\x12\x34'; p.up += 1; p.call = b'\x17' + eia2(p.kint, p.up - 1, 0, b) + b; p.want = True
    yield 'the cell starts again, a new area: signed in anew', lambda: any('Attach Accept' in w and t > air - 3000 for t, w in p.log) and p.state == 'attached'
    m = ping(p, 11, 40); p.send(p.nas(esm(m))); k = len(p.replies)
    yield 'a ping', lambda: len(p.replies) > k and p.replies[-1][28:] == m[28:]
count = lambda i: (C.c_uint32 * 11).in_dll(lib, 'nb_site_count')[i]
# The PC: scripts/lab/internet.py itself behind the console's lines, only that all it reaches is a UDP echo and a web page in this process
class Board:
    def __init__(b): b.lines, b.out, b.in_waiting = queue.Queue(), collections.deque(), 0
    def read(b, n): return b.lines.get()
    def write(b, x): b.out.append(x)
class Echo(socket.socket):
    def connect(s, to): super().connect(echo.getsockname())
def echoes():
    while True: x, a = echo.recvfrom(2000); echo.sendto(x, a)
def pages():
    while True:
        c, _ = web.accept(); assert c.recv(999) == b'GET /'; c.sendall(PAGE); c.close()
PAGE = bytes(i * i & 255 for i in range(3000)); echo = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); echo.bind(('127.0.0.1', 0)); web = socket.create_server(('127.0.0.1', 0))
sys.modules['serial'] = sys.modules['serial.tools'] = sys.modules['serial.tools.list_ports'] = types.ModuleType('serial'); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)) + '/../../../../scripts/lab')
import internet
internet.socket = types.SimpleNamespace(**vars(socket)); internet.socket.socket = Echo; internet.socket.getaddrinfo = lambda name, *_: [(0, 0, 0, '', ('192.0.2.1', 0))]
internet.socket.create_connection = lambda to, wait: socket.create_connection(web.getsockname(), wait)
heard, board = [], Board(); internet.board = board
for f in echoes, pages, internet.clock, internet.write, internet.listen: internet.thread(f)
def hears(t):
    if t[:2] == b'ip': board.lines.put(t.rstrip() + b'\n')
    else: heard.append(t.decode()); print('             cell:', heard[-1].rstrip())
def answers():
    if air % 10 == 0: lib.tower_host_down(b'\0\0\0\0', None, 0)    # as the app reads the port
    while board.out: x = board.out.popleft(); lib.test_port(x, len(x))
class Page:     # the device's TCP, as simple as can be
    def __init__(t, p): t.p, t.seq, t.ack, t.got, t.end = p, 1000, 0, b'', False; t.say(2)
    def say(t, flags, data=b''): t.p.send(t.p.nas(esm(packet(t.p, 6, (192, 0, 2, 1), struct.pack('>HHIIBBHHH', 6000, 80, t.seq, t.ack, 80, flags, 1072, 0, 0) + data, 16)))); t.seq += len(data) + bool(flags & 3)
    def hear(t, b):
        seq, ack, off, flags = struct.unpack('>IIBB', b[4:14]); data = b[off >> 2 & 60:]
        if flags & 2: t.ack = seq + 1; t.say(0x18, b'GET /'); return
        if seq == t.ack: t.got += data; t.ack += len(data) + (flags & 1); t.end |= flags & 1 > 0
        if data or flags & 1: t.say(0x11 if t.end else 0x10)
said = C.CFUNCTYPE(None, C.c_char_p)(hears); lib.test_say(said)
todo, story, pc_time = None, [], 0
for air in range(int(os.environ.get('MS', 120000))):
    C.c_int64.in_dll(lib, 'test_ms').value = air + 1; answers()
    if pc_time and air % 10 == 0: time.sleep(max(0, pc_time + air / 1e3 - time.monotonic()))
    if len(story) >= 8 and not pc_time: pc_time = time.monotonic() - air / 1e3      # from here on not faster than the PC's own clock
    while made <= air + AHEAD:
        s = ((Tone * 12) * 14)(); q = lib.nb_site_subframe(made, s); tones[made] = np.frombuffer(s, np.complex64).reshape(14, 12).copy()
        if q: assert not any(a < made + q and made < a + b for a, b in silences.items()), 'two silences'; silences[made] = q
        made += 1
    quiet = any(a <= air < a + b for a, b in silences.items())
    p.hear(air, tones.pop(air), quiet)
    for a, b in list(silences.items()):
        if air != a + b - 1: continue
        syms = [(at - a, x) for at, sy in p.sends for x in sy if a - 1 < at < a + b]; every = [((x[0] + d * 1e-3), *x[1:]) for d, x in syms]
        w = phone.air(every if device.rng.random() >= device.LOSS else [], (b - 1.2) * 1e-3, -300, p.late, p.off, 20, 20 * 10 ** (device.NOISE / 20), device.rng)       # deaf for the first 0.3 ms
        e = Ear(C.cast(store, C.POINTER(C.c_int16)), 0, 10000, 0, 0, 0, 0); w = np.ascontiguousarray(w); lib.nb_ear_put(C.byref(e), w.ctypes.data_as(C.c_void_p), len(w)); lib.nb_ear_level(C.byref(e))
        x = Air(e.iq, e.n, 31.5 / 16 + 300, 4., 0., 0.); lib.test_heard(a, C.byref(x)); del silences[a]; p.sends = [t for t in p.sends if t[0] >= a + b]
    if pings == 5 and len(p.replies) >= 5:
        if todo is None: todo = steps(); step = next(todo); began = air
        if step[1]():
            story.append('%s %.1f s' % (step[0], (air - began) / 1e3)); began = air; step = next(todo, None)
            if step is None: print('PASS signed in after %.2f s; %s' % (next(t for t, w in p.log if 'Accept' in w) / 1e3, ', '.join(story))); break
    elif p.state == 'attached' and not p.tx and not p.unacked and len(p.replies) == pings and air >= p.busy:
        if end is None: end = air + 300
        if air < end: continue
        if pings:
            sent = ping(p, pings, 8 * pings * pings); got = p.replies[-1]; assert got[20:21] == b'\0' and got[28:] == sent[28:] and got[12:16] == bytes([10, 45, 0, 1]), 'the answer to a ping'
        pings += 1; p.send(p.nas(b'\x52\x00\xeb' + struct.pack('>H', len(ping(p, pings, 8 * pings * pings))) + ping(p, pings, 8 * pings * pings))); p.want = True; end = air + 200
    if p.state == 'attached' and p.rnti: p.want = bool(p.tx) or (bool(p.unacked) and air > p.polled + device.POLL)
else: print('FAIL after', p.log[-1:], story); sys.exit(1)
