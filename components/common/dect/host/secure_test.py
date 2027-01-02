#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""DECT NR+ security (TS 103 636-4, 5.9.1, mode 1) against a second writing of the standard here, with OpenSSL's AES: secure_test.py <libwire.so>"""
import ctypes, os, sys
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from cryptography.hazmat.primitives.cmac import CMAC

lib = ctypes.CDLL(sys.argv[1])
lib.wire_side.restype, lib.wire_side_kept.restype = ctypes.c_void_p, ctypes.c_uint32
BEACON, REQUEST, RESPONSE, REFUSED, DATA, RELEASE = range(1, 7)
NAMES = 'nothing beacon request response refusal data release'.split()
FT, PT, ALL = 0x11223344, 0x55667788, 0xffffffff
keys, start = bytes(range(32)), 0x01234567
seen = {}       # counter block -> ciphered packet: none comes twice with something else


def crypt(key, sender, receiver, hpc, number, data):
    block = b''.join(v.to_bytes(4, 'big') for v in (sender, receiver, hpc, number << 20))
    return block, Cipher(algorithms.AES(key[16:]), modes.CTR(block)).encryptor().update(data)


def code(key, data):
    c = CMAC(algorithms.AES(key[:16])); c.update(data)
    return c.finalize()[:5]


def seal(plain, sender, receiver, number, hpc, told=None, key=keys):
    """plain: a packet without security: its header, then its messages. told: the type in a Security Info IE."""
    head = {0: 3, 1: 8, 2: 11}[plain[0]]
    ie = b'' if told is None else bytes([16, told]) + hpc.to_bytes(4, 'big')
    top = bytes([plain[0] | (0x10 if told is None else 0x20)]) + plain[1:head] + ie
    return top + crypt(key, sender, receiver, hpc, number, plain[head:] + code(key, top + plain[head:]))[1]


def unseal(packet, sender, receiver, hpc):
    head = {0: 3, 1: 8, 2: 11}[packet[0] & 15]
    number = 0 if head == 8 else (packet[1] & 15) << 8 | packet[2]
    if packet[0] >> 4 == 2:
        assert packet[head] == 16 and packet[head + 1] >> 4 == 0
        hpc, body = int.from_bytes(packet[head + 2:head + 6], 'big'), head + 6
    else: body = head
    block, text = crypt(keys, sender, receiver, hpc, number, packet[body:])
    assert seen.setdefault(block, packet) == packet, 'a counter came twice'
    plain = packet[:body] + text
    assert plain[-5:] == code(keys, plain[:-5]), 'check code'
    return hpc, number, plain[head + 1] if body > head else None, plain[body:-5]


class Side:
    def __init__(self, fixed, key=keys, kept=start): self.me, self.fixed = ctypes.c_void_p(lib.wire_side(fixed, key, ctypes.c_uint32(kept))), fixed
    def make(self, what, again=False):
        self.control, block = ctypes.create_string_buffer(10), ctypes.create_string_buffer(407)
        kind = lib.wire_side_make(self.me, what, again, self.control, block)
        return kind, self.control.raw, block.raw[:lib.wire_bytes((self.control.raw[0] & 15) + 1, self.control.raw[4] & 15)]
    def hear(self, packet):
        kind, control, block = packet
        said = ctypes.create_string_buffer(128)
        return NAMES[lib.wire_side_hear(self.me, kind, control, ctypes.create_string_buffer(block, 407), len(block), said)], said.value
    def kept(self): return lib.wire_side_kept(self.me)


# Ours, read here: the same messages as without security (the capability says that there is one), behind the right counter block.
ft, pt, plain_ft, plain_pt = Side(True), Side(False), Side(True, None), Side(False, None)
beacon = ft.make(BEACON)
hpc, _, told, body = unseal(beacon[2], FT, ALL, None)
assert (hpc, told) == (start + 1, 0) and ft.kept() >= hpc and body[:21] == plain_ft.make(BEACON)[2][8:29]
assert pt.hear(beacon)[0] == 'beacon'
request = pt.make(REQUEST)
hpc, number, told, body = unseal(request[2], PT, FT, None)
assert pt.kept() >= hpc and (hpc, number, told, request[2][1]) == (start + 2, 1, 1, 1 << 4) and body[:9] == bytes([10, 4, 0, 0x3e, 0x3e, 3, 20, 1, 1]) and body[9] == 1 << 5 | 4 << 2
assert ft.hear(request)[0] == 'request'
response = ft.make(RESPONSE)
assert unseal(response[2], FT, PT, hpc)[:2] == (hpc, 1) and pt.hear(response)[0] == 'response'
data = pt.make(DATA)
assert data[2][0] == 0x10 and b'hello there' in unseal(data[2], PT, FT, hpc)[3] and b'hello' not in data[2]

# Changed in any place, or made with another key: not heard. Then the true one, once.
for i in range(len(data[2])):
    assert ft.hear((*data[:2], data[2][:i] + bytes([data[2][i] ^ 1 << i % 8]) + data[2][i + 1:]))[0] == 'nothing', i
for bad in Side(True, keys[:16] + bytes(16)), Side(True, bytes(16) + keys[16:]), Side(True, None): assert bad.hear(data) == bad.hear(request) == ('nothing', b'')
assert Side(False, None).hear(beacon)[0] == Side(False, bytes(32)).hear(beacon)[0] == 'nothing'
for what in BEACON, REQUEST, RESPONSE, DATA:      # a side with keys and one without
    assert (pt if what in (BEACON, RESPONSE) else ft).hear((plain_ft if what in (BEACON, RESPONSE) else plain_pt).make(what))[0] == 'nothing', what
assert ft.hear(data) == ('data', b'hello there') and ft.hear(data) == ft.hear(request) == ('nothing', b'')

# 20,000 packets, now and then many lost: the numbers go round, both sides count on, a repeated one keeps its counter, and an old one is refused.
old = []
for i in range(20000):
    packet = pt.make(DATA)
    unseal(packet[2], PT, FT, start + 2 + (i + 3 >> 12))
    if i % 700 < 600: assert ft.hear(packet) == ('data', b'hello there'), i
    if i % 700 == 661: assert pt.make(DATA, True) == packet and ft.hear(packet)[0] == 'data'
    if i % 1000 == 0: old.append(packet)
assert all(ft.hear(p)[0] == 'nothing' for p in old)

# After a restart (the kept value alone is left) all that was heard before is refused, and no counter comes again; a new request is heard.
again, back = Side(True, kept=ft.kept()), Side(False, kept=pt.kept())
assert all(again.hear(p)[0] == 'nothing' for p in (request, data, *old))
beacon = again.make(BEACON)
assert unseal(beacon[2], FT, ALL, None)[0] > ft.kept() and back.hear(beacon)[0] == 'beacon'
request = back.make(REQUEST)
hpc = unseal(request[2], PT, FT, None)[0]
assert hpc > max(ft.kept(), pt.kept()) and again.hear(request)[0] == 'request' and back.hear(again.make(RESPONSE))[0] == 'response'
unseal(again.make(DATA)[2], FT, PT, hpc), unseal(back.make(DATA)[2], PT, FT, hpc)

# Others with the same keys: a second portable side asks while the first is linked, a second fixed one sends all it has: the link goes on, both ways.
def other(kind, sender, receiver, hpc):
    """A packet of theirs: ours without security, with their numbers, then sealed."""
    control, plain = (lambda p: (bytearray(p[1]), p[2]))((plain_ft if kind in (BEACON, RESPONSE) else plain_pt).make(kind))
    control[2:4] = b'\x77\x77'
    top = b'\x01' + plain[1:4] + sender.to_bytes(4, 'big') if kind == BEACON else b'\x02\x10\x01' + receiver.to_bytes(4, 'big') + sender.to_bytes(4, 'big')
    return 1 if kind == BEACON else 2, bytes(control), seal(top + plain[len(top):-11], sender, receiver, 0 if kind == BEACON else 1, hpc, 1)
def talk(a, b, text):
    for one, two in (a, b), (b, a): assert two.hear(one.make(DATA)) == ('data', b'hello there'), text
ft, pt = Side(True), Side(False)
pt.hear(ft.make(BEACON)), ft.hear(pt.make(REQUEST)), pt.hear(ft.make(RESPONSE))
talk(ft, pt, 'the link')
for high in 40, 1 << 20:
    for kind, sender, receiver, hears in (REQUEST, 0x0a0b0c0d, FT, ft), (RELEASE, 0x0a0b0c0d, FT, ft), (BEACON, 0x0a0b0c0d, ALL, pt), (RESPONSE, 0x0a0b0c0d, PT, pt):
        assert hears.hear(other(kind, sender, receiver, start + high))[0] == 'nothing'
        talk(ft, pt, f'after {NAMES[kind]} of another')
# A beacon that was heard once is not heard again, also while the board searches; another fixed side's is, with a lower counter.
old, new = ft.make(BEACON), ft.make(BEACON)
assert pt.hear(new)[0] == 'beacon'
lib.wire_side_search(pt.me)
assert pt.hear(old)[0] == pt.hear(new)[0] == 'nothing' and pt.hear(ft.make(BEACON))[0] == 'beacon'
lib.wire_side_search(pt.me)
assert pt.hear(other(BEACON, 0x0a0b0c0d, ALL, 7))[0] == 'beacon'

# The portable side starts 50 times: the fixed one has no time to store anything before it answers.
kept = again.kept()
for i in range(50):
    back = Side(False, kept=back.kept())
    assert back.hear(again.make(BEACON))[0] == 'beacon' and again.hear(back.make(REQUEST))[0] == 'request' and back.hear(again.make(RESPONSE))[0] == 'response'
    assert again.kept() == kept, f'start {i}: stored before the answer'

# Made here, read by ours: a request and data as another maker may send them, HPC with every packet or never, over the numbers' end.
for told in (None, 0):
    ft, hpc = Side(True), start + 1000
    top = lambda kind, number, more=b'': bytes([kind, (kind == 2) << 4 | number >> 8, number & 255]) + more
    ask, tell = plain_pt.make(REQUEST), plain_pt.make(DATA)
    whole = seal(top(2, 1, ask[2][3:11]) + ask[2][11:-11], PT, FT, 1, hpc, 1)
    assert ft.hear((2, ask[1], whole))[0] == 'request'
    assert unseal(ft.make(RESPONSE)[2], FT, PT, hpc)[1] == 1
    for count in range(2, 9000, 7):
        whole = seal(top(0, count & 0xfff) + tell[2][3:-5 if told is None else -11], PT, FT, count & 0xfff, hpc + (count >> 12), told)
        assert ft.hear((2, tell[1], whole))[0] == 'data', count
print(f'security: {len(seen)} packets of ours read by the second writing and theirs by ours; changed, repeated, foreign and open ones refused')
