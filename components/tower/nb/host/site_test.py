# SPDX-License-Identifier: AGPL-3.0-or-later
# A device in Python against the whole cell (nb_site.c, nb_dl.c, nb_ul.c and the shared core), over the air's timetable: it takes the cell's tones, keeps
# the standard's times by its own reckoning (TS 36.213 16.3 to 16.6), sends phone.py's waveforms, reads RRC with pycrate, and has its own card, NAS
# security and RLC. site_test.py <library> [noise under a tone, dB] [share of its blocks and of the cell's that are lost]
import collections, ctypes as C, hashlib, hmac, os, queue, socket, struct, sys, time, types
import numpy as np
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from cryptography.hazmat.primitives.cmac import CMAC
from pycrate_asn1dir.RRCLTE import NBIOT_RRC_Definitions as rrc
import phone
from ul_test_types import Ear, Air
lib = C.CDLL(sys.argv[1], os.RTLD_LAZY); NOISE = float(sys.argv[2]) if len(sys.argv) > 2 else -30; LOSS = float(sys.argv[3]) if len(sys.argv) > 3 else 0
rng = np.random.default_rng(7); AHEAD = 12; PCI = 2; LATE, OFF = 17., 180.; POLL = 25000      # t-PollRetransmit's default in NB-IoT, ms

# The card and NAS security (TS 35.206, 33.401), by OpenSSL
K, OPC = bytes.fromhex('465b5ce8b199b49faa5f0a2ee238a6bc'), bytes.fromhex('cd63cb71954a9f4e48a5994e37a02baf')
xor = lambda a, b: bytes(x ^ y for x, y in zip(a, b))
aes = lambda k, x: Cipher(algorithms.AES(k), modes.ECB()).encryptor().update(x)
def f2345(rand, r, c): t = xor(aes(K, xor(rand, OPC)), OPC); return xor(aes(K, xor(t[r:] + t[:r], bytes(15) + bytes([c]))), OPC)
def f1(rand, sqn, amf): i = xor(sqn + amf + sqn + amf, OPC); return xor(aes(K, xor(aes(K, xor(rand, OPC)), i[8:] + i[:8])), OPC)
kdf = lambda key, fc, *p: hmac.new(key, bytes([fc]) + b''.join(x + struct.pack('>H', len(x)) for x in p), hashlib.sha256).digest()
def eia2(k, count, down, m): c = CMAC(algorithms.AES(k)); c.update(struct.pack('>IB3x', count, down << 2) + m); return c.finalize()[:4]
def eea2(k, count, down, m): return Cipher(algorithms.AES(k), modes.CTR(struct.pack('>IB11x', count, down << 2))).encryptor().update(m)

# The downlink: tones to bits
def crc(b, poly, n):
    r = 0
    for x in b: r = (r << 1) ^ (poly if (r >> (n - 1) ^ int(x)) & 1 else 0); r &= (1 << n) - 1
    return r
PERM = [1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31, 0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30]
STATE = np.arange(64); FROM = np.stack([STATE << 1 & 63, STATE << 1 & 63 | 1])     # the newest bit is the state's top one
OUT = np.array([[[1 - 2 * (bin(((t >> 5) << 6 | f) & g).count('1') & 1) for g in (0o133, 0o171, 0o165)] for t, f in enumerate(row)] for row in FROM])
def decode(e, n):       # e: soft bits (+: 0) from w[0] on, around and around; n information bits: Viterbi, twice around the tail-biting trellis
    w = np.zeros(3 * n); np.add.at(w, np.arange(len(e)) % (3 * n), e); d = np.zeros((3, n)); rows = (n + 31) // 32; i = 0
    for j in range(3):
        for c in PERM:
            for r in range(rows):
                k = r * 32 + c - (32 * rows - n)
                if k >= 0: d[j][k] = w[i]; i += 1
    m, back = np.zeros(64), []
    for k in range(3 * n):
        t = m[FROM] + OUT @ d[:, k % n]; back.append(t.argmax(0)); m = t.max(0)
    st, x = int(m.argmax()), np.zeros(3 * n, int)
    for k in range(3 * n - 1, -1, -1): x[k] = st >> 5; st = int(FROM[back[k][st]][st])
    return x[n:2 * n]
def qpsk(s, init, skip):
    v = [s[l][k] for l in range(14) for k in range(12) if not (l % 7 >= 5 and (k - PCI) % 6 == (3 if l % 7 == 6 else 0))]
    b = np.array([p for z in v for p in (z.real, z.imag)]) * 2**.5 + 10 ** (NOISE / 20) * rng.standard_normal(320)
    return b * (1 - 2 * phone.gold(init, skip + 320)[skip:])
TBS = [[int(x) for x in r.split()] for r in '''16 32 56 88 120 152 208 256|24 56 88 144 176 208 256 344|32 72 144 176 208 256 328 424|40 104 176 208 256 328 440 568|56 120 208 256 328 408 552 680
72 144 224 328 424 504 680 872|88 176 256 392 504 600 808 1032|104 224 328 472 584 680 968 1224|120 256 392 536 680 808 1096 1352|136 296 456 616 776 936 1256 1544|144 328 504 680 872 1032 1384 1736
176 376 584 776 1000 1192 1608 2024|208 440 680 904 1128 1352 1800 2280'''.replace('\n', '|').split('|')]
NSF, NRU = [1, 2, 3, 4, 5, 6, 8, 10], [1, 2, 3, 4, 5, 6, 8, 10]
def valid(n):           # an NB-IoT downlink subframe that carries no system information, from what SIB1 says
    f, s = divmod(n, 10)
    if s in (0, 5) or s == 4 and f % 2 == PCI % 2 or s == 9 and f % 2 == 0: return False
    for start in (f - f % 64, f - f % 64 + 8):
        left, m = 8, start * 10
        while left:
            if not (m % 10 in (0, 5) or m % 10 == 4 and m // 10 % 2 == PCI % 2 or m % 10 == 9 and m // 10 % 2 == 0):
                if m == n: return False
                left -= 1
            m += 1
    return True
def first(n):
    while not valid(n): n += 1
    return n
field = lambda b, *w: [int(''.join(map(str, b[sum(w[:i]):sum(w[:i + 1])])), 2) for i in range(len(w))]

class Phone:
    def __init__(p):
        p.busy, p.sends, p.rnti, p.ra, p.tc, p.want, p.plan, p.log = 0, [], 0, None, 0, True, {}, []
        p.tx, p.tx_sn, p.rx_sn, p.part, p.status, p.sdu = [], 0, 0, b'', False, None; p.early = {}
        p.sqn = 1 << 20; p.old = None; p.anew = False; p.over, p.call, p.text, p.taken, p.ksi = 0, None, None, False, 7; p.polled = 0; p.kasme = p.new = None; p.up = p.down = 0; p.state, p.replies, p.ndi, p.unacked = 'off', [], None, []
    def say(p, n, what): p.log.append((n, what)); print('%7.3f s  %s' % (n / 1000, what))

    def data(p, m):
        q = bytearray(m)
        if m[9] == 6: p.tcp.hear(m[20:]); return
        if q[9] == 17 or q[20] != 8: p.replies.append(m); return
        q[12:16], q[16:20], q[20] = q[16:20], q[12:16], 0; c = struct.unpack('>H', q[22:24])[0] + 0x800; q[22:24] = struct.pack('>H', (c & 0xffff) + (c >> 16)); p.send(p.nas(b'\x52\x00\xeb' + struct.pack('>H', len(q)) + bytes(q)))       # the cell's ping: answered
    # NAS
    def nas(p, m, header=2):
        if p.kasme is None or p.state == 'auth': return m
        c = eea2(p.kenc, p.up, 0, m); b = bytes([p.up & 255]) + c; p.up += 1
        return bytes([header << 4 | 7]) + eia2(p.kint, p.up - 1, 0, b) + b
    def nas_in(p, n, m):
        if m[0] >> 4:
            if m[0] >> 4 in (3,):
                alg = m[6 + 2]; p.kenc, p.kint = kdf(p.new, 0x15, b'\x01', bytes([alg >> 4]))[16:], kdf(p.new, 0x15, b'\x02', bytes([alg & 7]))[16:]; p.kasme, p.up, p.down = p.new, 0, 0
            assert eia2(p.kint, p.down, 1, m[5:]) == m[1:5] and m[5] == p.down & 255, 'NAS MAC'
            if p.old: p.kasme, p.kenc, p.kint, p.up, p.down, p.ksi = p.old; p.old = None; p.state = 'attached'; p.over = n + 1; return      # gone after the Command
            plain = m[6:] if m[0] >> 4 in (1, 3) else eea2(p.kenc, p.down, 1, m[6:]); p.down += 1; m = plain
        if m[:2] == b'\x07\x52':
            rand, autn = m[3:19], m[20:36]; o = f2345(rand, 0, 1); sqn = xor(autn, o[:6]); assert f1(rand, sqn, autn[6:8])[:8] == autn[8:], 'AUTN'
            if int.from_bytes(sqn, 'big') <= p.sqn: p.say(n, 'authentication: a newer number, please'); q = p.sqn.to_bytes(6, 'big'); p.send(b'\x07\x5c\x15\x30\x0e' + xor(q, f2345(rand, 12, 8)) + f1(rand, q, bytes(2))[8:]); return
            p.new = kdf(f2345(rand, 4, 2) + f2345(rand, 8, 4), 0x10, b'\x00\xf1\x10', autn[:6]); p.say(n, 'authentication: answered')
            p.send(b'\x07\x53\x08' + o[8:])
        elif m[:2] == b'\x07\x5d': p.ksi = m[3] & 7; assert m[2] == 0x22; p.state = 'secure'; p.say(n, 'NAS security mode: EEA2, EIA2'); p.send(p.nas(b'\x07\x5e', 4))
        elif m[1:3] == b'\x01\xd9' and m[0] == 2: p.say(n, 'ESM information asked for'); p.send(p.nas(b'\x02\x01\xda\x28\x04\x03iot'))
        elif m[:2] == b'\x07\x42':
            import warnings; warnings.simplefilter('ignore')
            from pycrate_mobile.TS24301_EMM import EMMAttachAccept
            a = EMMAttachAccept(); a.from_bytes(m); assert a.to_bytes() == m; esm = m[13:13 + struct.unpack('>H', m[11:13])[0]]
            i = esm.index(b'\x05\x01', 6); p.ip = esm[i + 2:i + 6]; assert m[2] == 1 and b'\x64\x01\x80' in m and m[-1] == 0xf2
            p.say(n, 'Attach Accept (%d bytes): address %d.x.%d.%d, texts, control plane' % (len(m), p.ip[0], *p.ip[2:])); p.state = 'attached'
            p.send(p.nas(b'\x07\x43\x00\x03\x52\x00\xc2'))
        elif m[:2] == b'\x07\x4b': assert m[2] == 9; p.say(n, 'the area update is refused: not known here'); p.state = 'off'; p.anew = True
        elif m[:2] == b'\x07\x4f': assert m[2:] == b'\x57\x02\x20\x00'; p.say(n, 'Service Accept')
        elif m[:2] == b'\x07\x62':
            cp = m[3:3 + m[2]]
            if cp[1] == 1 and cp[3] == 1:       # RP-DATA: a text (7 bit letters, no header); CP-ACK and RP-ACK
                o = 5 + 1 + cp[5]; o += 1 + cp[o]; t = cp[o + 1:]; assert len(t) == cp[o] and t[0] & 3 == 0; t = t[3 + (t[1] + 1) // 2 + 2 + 7:]; v = int.from_bytes(t[1:], 'little'); p.text = ''.join(chr(v >> 7 * i & 127) for i in range(t[0])); p.say(n, 'a text: ' + p.text)
                ti = (cp[0] ^ 0x80) & 0xf0 | 9; p.send(p.nas(b'\x07\x63\x02' + bytes([ti, 4]))); p.send(p.nas(b'\x07\x63\x05' + bytes([ti, 1, 2, 2, cp[4]])))
            elif cp[1] == 1: assert cp[3] == 3; p.say(n, 'our text was taken'); p.taken = True; p.send(p.nas(b'\x07\x63\x02' + bytes([(cp[0] ^ 0x80) & 0xf0 | 9, 4])))
        elif m[0] == 0x52 and m[2] == 0xeb: size = struct.unpack('>H', m[3:5])[0]; assert size == len(m) - 5; p.say(n, 'data: %d bytes' % size); p.data(m[5:])
        else: p.say(n, 'NAS message ' + m.hex())
    # RRC, RLC
    # what a resting device has to say goes with its return: a Control Plane Service Request, only the container's value ciphered
    def back(p, container=b'', kind=0):
        body = b'\x07\x4d' + bytes([(p.ksi << 4) | kind])
        if container: k = b'\x78' + struct.pack('>H', len(container)) if container[0] == 0x52 else b'\x67' + bytes([len(container)]); body += k + eea2(p.kenc, p.up, 0, container)
        b = bytes([p.up & 255]) + body; p.up += 1; p.call = bytes([0x57 if container else 0x17]) + eia2(p.kint, p.up - 1, 0, b) + b; p.want = True
    def send(p, nas, setup=False):
        if setup: v = ('c1', ('rrcConnectionSetupComplete-r13', {'rrc-TransactionIdentifier': 0, 'criticalExtensions': ('rrcConnectionSetupComplete-r13', {'selectedPLMN-Identity-r13': 1, 'dedicatedInfoNAS-r13': nas})}))
        else: v = ('c1', ('ulInformationTransfer-r13', {'criticalExtensions': ('ulInformationTransfer-r13', {'dedicatedInfoNAS-r13': nas})}))
        rrc.UL_DCCH_Message_NB.set_val({'message': v}); p.tx.append(rrc.UL_DCCH_Message_NB.to_uper())
    def rlc_in(p, n, b):
        if not b[0] & 0x80:
            v = ''.join(format(x, '08b') for x in b); ack, nack, at = int(v[4:14], 2), [], 14
            while v[at] == '1': nack.append(int(v[at + 1:at + 11], 2)); at += 11; assert v[at + 1] == '0'; v = v[:at + 1] + v[at + 2:]
            p.unacked = [(s, x) for s, x in p.unacked if (s - ack) % 1024 < 512 or s in nack]; p.polled -= POLL * bool(nack); return
        sn = (b[0] & 3) << 8 | b[1]
        if b[0] & 0x20: p.status = True
        if (sn - p.rx_sn) % 1024 < 512: p.early[sn] = b
        while p.rx_sn in p.early: b = p.early.pop(p.rx_sn); p.rx_sn = (p.rx_sn + 1) % 1024; p.rlc_sdu(n, b)
    def rlc_status(p):      # (36.322 6.2.1.6) up to the last one that came, and which are missing below it
        end = max(((s - p.rx_sn) % 1024 for s in p.early), default=-1) + 1; miss = [(p.rx_sn + i) % 1024 for i in range(end) if (p.rx_sn + i) % 1024 not in p.early]
        v = format((p.rx_sn + end) % 1024, '014b') + '01'[bool(miss)] + ''.join(format(s, '010b') + '01'[i + 1 < len(miss)] + '0' for i, s in enumerate(miss)); v += '0' * (-len(v) % 8)
        return bytes(int(v[i:i + 8], 2) for i in range(0, len(v), 8))
    def rlc_sdu(p, n, b):
        p.part = (b'' if not b[0] & 0x10 else p.part) + b[2:]
        if b[0] & 8: return
        rrc.DL_DCCH_Message_NB.from_uper(p.part); kind, v = rrc.DL_DCCH_Message_NB.get_val()['message'][1]
        if kind == 'dlInformationTransfer-r13': p.nas_in(n, v['criticalExtensions'][1][1]['dedicatedInfoNAS-r13'])
        else:
            p.say(n, kind); assert kind == 'rrcConnectionRelease-r13' and v['criticalExtensions'][1][1]['releaseCause-r13'] == 'other'; p.over = n + 60; p.call = None
    def block(p, size, crnti=None):         # a MAC PDU for a grant
        heads, bodies = [], []
        if crnti: heads.append(b'\x3b'), bodies.append(struct.pack('>H', crnti))
        room = size - sum(map(len, heads + bodies)) - 6
        pdus = []
        def new():
            whole = p.tx[0]; off = p.sdu or 0; take = whole[off:off + room - 2]; last = off + len(take) == len(whole)
            pdu = bytes([0x80 | 0x20 * last | 0x10 * (off > 0) | 8 * (not last) | p.tx_sn >> 8, p.tx_sn & 255]) + take; p.unacked.append((p.tx_sn, pdu)); p.tx_sn += 1
            if last: p.tx.pop(0); p.sdu = None
            else: p.sdu = off + len(take)
            if last: p.polled = p.now
            return pdu
        if p.status: pdus.append(p.rlc_status()[:room]); p.status = False; room -= len(pdus[0]) + 2      # a status and data share a block
        if p.unacked and p.now > p.polled + POLL and len(p.unacked[0][1]) <= room: pdu = p.unacked[0][1]; pdus.append(bytes([pdu[0] | 0x20]) + pdu[1:]); p.polled = p.now
        elif p.tx and room > 6: pdus.append(new())
        left = sum(map(len, p.tx)) + (len(p.unacked[0][1]) if p.unacked and p.now > p.polled + POLL else 0) - (p.sdu or 0)
        heads.append(b'\x3d'), bodies.append(bytes([min(63, (left > 0) * 20)]))
        for pdu in pdus: heads.append(bytes([0x23, len(pdu)])), bodies.append(pdu)
        b = b''.join(heads) + b'\x1f' + b''.join(bodies); return b + bytes(size - len(b))
    # MAC and the physical layer
    def transmit(p, at, symbols, long, what): p.sends.append((at, symbols)); p.busy = at + long
    def hear(p, n, s, quiet):
        p.now = n
        if p.over and n >= p.over: p.over = 0; p.rnti = 0; p.ra = None; p.early = {}; p.want = p.call is not None or p.anew; p.anew = False; p.tx, p.unacked, p.tx_sn, p.rx_sn, p.sdu, p.status = [], [], 0, 0, None, False
        if p.rnti == 0 and p.state == 'attached' and p.call is None and not p.plan and not quiet and n >= p.busy:        # it rests: its paging occasion (TS 36.304 7: subframe 9, or the next free one)
            f = n // 10 if n % 10 == 9 else n // 10 - 1
            if f % 128 == 2 * (1010000000001 % 4096 % 64) and first(10 * f + 9) == n:
                b = decode(qpsk(s, (n % 10 << 9) + PCI, 0), 31)
                if crc(b[:15], 0x1021, 16) ^ int(''.join(map(str, b[15:])), 2) == 0xfffe:
                    page, isf, mcs, rep, _ = field(b, 1, 3, 4, 4, 3); assert page and not rep; data = [first(n + 5)]
                    while len(data) < NSF[isf]: data.append(first(data[-1] + 1))
                    p.plan = dict(rnti=0xfffe, data=data, tbs=TBS[mcs][isf], soft=[]); return
        if p.want and p.ra is None and n % 320 == 16 and n >= p.busy and p.busy >= 0:
            p.ra = dict(tone=int(rng.integers(12)), rnti=1 + n // 10 % 1024 // 4, since=n + 9, until=n + 9 + 160); p.transmit(n, phone.nprach(p.ra['tone']), 6, 'preamble')
        if p.ra and 'until' in p.ra and n >= p.ra['until'] and not p.plan: p.ra = None
        if p.ra and p.ra.get('msg3', 1 << 40) + 1024 < n and not p.plan: p.say(n, 'contention resolution: nobody'); p.ra = None
        if n in p.plan.get('data', ()):
            assert not quiet, 'the cell is silent in a subframe of a block'
            d = p.plan; i = d['data'].index(n); f = d['data'][0]
            d['soft'].append(qpsk(s, (d['rnti'] << 14) + (f // 10 % 2 << 13) + (f % 10 << 9) + PCI, 320 * i))
            if i + 1 == len(d['data']):
                p.plan = {}; b = decode(np.concatenate(d['soft']), d['tbs'] + 24)
                good = crc(b[:-24], 0x864cfb, 24) == int(''.join(map(str, b[-24:])), 2) and rng.random() >= LOSS
                if good: p.got(n, d, np.packbits(b[:-24]).tobytes())
                if d['rnti'] > 256 and d['rnti'] != 0xfffe: at = n + [13, 15, 17, 18][d['harq'] // 4]; p.transmit(at, phone.npusch(PCI, d['rnti'], at // 10 % 1024, at % 10, d['harq'] % 4, 1, 1, ack=int(good)), 2 + 3, 'ack')
            return
        if p.plan or n < p.busy or first(n - n % 16) != n: return
        ids = ([p.ra['rnti']] if p.ra and 'until' in p.ra and p.ra['since'] <= n < p.ra['until'] else []) + ([p.ra['tc']] if p.ra and 'tc' in p.ra else []) + ([p.rnti] if p.rnti and not (p.ra and 'until' in p.ra) else [])
        if not ids or quiet: return
        b = decode(qpsk(s, (n % 10 << 9) + PCI, 0), 39)
        got = crc(b[:23], 0x1021, 16) ^ int(''.join(map(str, b[23:])), 2)
        if got not in ids: return
        if b[0]:
            _, order, delay, isf, mcs, rep, ndi, harq, _ = field(b, 1, 1, 3, 3, 4, 4, 1, 4, 2); assert not (order or delay or rep); data = [first(n + 5)]
            while len(data) < NSF[isf]: data.append(first(data[-1] + 1))
            p.plan = dict(rnti=got, data=data, tbs=TBS[mcs][isf], ndi=ndi, harq=harq, soft=[])
        else:
            _, tone, iru, delay, mcs, rv, rep, ndi, _ = field(b, 1, 6, 3, 2, 4, 1, 3, 1, 2); assert not (rv or rep) and mcs >= 3
            at = n + [8, 16, 32, 64][delay] + 1; bits = TBS[mcs][iru]
            if p.ra and got == p.ra.get('tc'): msg = p.ra['pdu']
            else:
                if p.ra: p.ra = None; p.ndi = None; p.say(n, 'the knock is answered: a grant')
                if ndi != p.ndi: p.last = p.block(bits // 8)
                p.ndi = ndi; msg = p.last
            p.uplink(at, got, tone, NRU[iru], msg)
    def uplink(p, at, rnti, tone, units, msg):
        p.transmit(at, phone.npusch(PCI, rnti, at // 10 % 1024, at % 10, tone, 2, units, np.unpackbits(np.frombuffer(msg, np.uint8)).tolist()), 8 * units + 3, 'block')
    def got(p, n, d, b):
        if d['rnti'] == 0xfffe:
            rrc.PCCH_Message_NB.from_uper(b); v = rrc.PCCH_Message_NB.get_val()['message'][1][1]['pagingRecordList-r13']; i = v[0]['ue-Identity-r13']
            assert len(v) == 1 and i == ('s-TMSI', {'mmec': (1, 8), 'm-TMSI': (0xc0000001, 32)}); p.say(n, 'paged'); p.back(kind=1); return
        if p.ra and d['rnti'] == p.ra.get('rnti'):
            assert b[0] >> 6 == 1
            if b[0] & 63 != p.ra['tone']: return
            g = np.unpackbits(np.frombuffer(b[1:7], np.uint8)); _, ta, spacing, tone, delay, rep, mcs, _, tc = field(g, 1, 11, 1, 6, 2, 3, 3, 5, 16); assert spacing == 1 and rep == 0 and mcs == 2 and ta == 0
            if p.rnti: p.ra = dict(tc=tc, msg3=n + 13, pdu=p.block(11, p.rnti)); p.uplink(n + 13, tc, tone, 1, p.ra['pdu']); return      # connected: its C-RNTI in Msg3
            rrc.UL_CCCH_Message_NB.set_val({'message': ('c1', ('rrcConnectionRequest-r13', {'criticalExtensions': ('rrcConnectionRequest-r13', {'ue-Identity-r13': ('randomValue', (0x123456789a, 40)) if p.state == 'off' else ('s-TMSI', {'mmec': (1, 8), 'm-TMSI': (0xc0000001, 32)}), 'establishmentCause-r13': 'mo-Signalling',
                'earlyContentionResolution-r14': False, 'cqi-NPDCCH-r14': 'noMeasurements', 'spare': (0, 17)})}))})
            c = rrc.UL_CCCH_Message_NB.to_uper(); assert len(c) == 9
            p.ra = dict(tc=tc, msg3=n + 13, ccch=c, pdu=b'\x00\x09' + c); p.uplink(n + 13, tc, tone, 1, p.ra['pdu'])
        elif p.ra and d['rnti'] == p.ra.get('tc'):
            assert b[:2] == b'\x3c\x20' and b[3] == 0x1f and b[4:10] == p.ra['ccch'][:6]; m = b[10:10 + b[2]]; rrc.DL_CCCH_Message_NB.from_uper(m); kind, v = rrc.DL_CCCH_Message_NB.get_val()['message'][1]; assert rrc.DL_CCCH_Message_NB.to_uper() == m
            c = v['criticalExtensions'][1][1]['radioResourceConfigDedicated-r13']; global POLL; r = c['srb-ToAddModList-r13'][0]['rlc-Config-r13']; assert r[1][1]['ul-AM-RLC-r13']['t-PollRetransmit-r13'] == 'ms2000'; POLL = 2000
            p.say(n, '%s %s %s' % (kind, c['physicalConfigDedicated-r13'], r)); p.rnti, p.ra, p.want, p.dl_ndi, p.ndi = p.ra['tc'], None, False, d['ndi'], None
            if p.state == 'off': p.state = 'auth'; p.send(ATTACH, True)
            else: p.send(p.call, True)
        elif d['rnti'] == p.rnti:
            if d['ndi'] == p.dl_ndi: return
            p.dl_ndi = d['ndi']; assert b[0] == 0x23; at, size = (3, b[1]) if b[1] < 128 else (4, (b[1] & 127) << 8 | b[2]); p.rlc_in(n, b[at:at + size])

ATTACH = bytes.fromhex('0741' + '71' + '080910100000000010' + '07e0e0000000c100' + '0005' + '0201d011d1' + 'f5')
csum = lambda b: ~(lambda v: (v & 0xffff) + (v >> 16))(sum(struct.unpack('>%dH' % (len(b) // 2), b))) & 0xffff
def ping(p, seq, size):
    body = struct.pack('>BBHHH', 8, 0, 0, 77, seq) + bytes(range(size))
    body = body[:2] + struct.pack('>H', csum(body)) + body[4:]; h = struct.pack('>BBHHHBBH', 0x45, 0, 20 + len(body), 1, 0, TTL, 1, 0) + p.ip + bytes([10, 45, 0, 1]); h = h[:10] + struct.pack('>H', csum(h)) + h[12:]
    return h + body

class Tone(C.Structure): _fields_ = [('re', C.c_float), ('im', C.c_float)]
lib.test_begin(1); p = Phone(); made, silences, tones = 0, {}, {}; store = (C.c_int16 * 20000)(); pings, end = 0, None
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
    global PCI; PCI = 3; lib.test_begin(2)       # the cell was off, and all is forgotten; an odd number has other free subframes; its new area makes the device report (24.301 5.5.3.2.2)
    b = bytes([p.up & 255]) + b'\x07\x48' + bytes([p.ksi << 4]) + b'\x0b\xf6\x00\xf1\x10\x80\x01\x01\xc0\0\0\1' + b'\x5c\x12\x34'; p.up += 1; p.call = b'\x17' + eia2(p.kint, p.up - 1, 0, b) + b; p.want = True
    yield 'the cell starts again, a new area: signed in anew', lambda: any('Attach Accept' in w and t > air - 3000 for t, w in p.log) and p.state == 'attached'
    m = ping(p, 11, 40); p.send(p.nas(esm(m))); k = len(p.replies)
    yield 'a ping', lambda: len(p.replies) > k and p.replies[-1][28:] == m[28:]
esm = lambda m: b'\x52\x00\xeb' + struct.pack('>H', len(m)) + m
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
TTL = 255       # as some modems have it; Linux: 64
def packet(p, kind, host, body, at): s = struct.pack('>HH', kind, len(body)); src, dst = p.ip, bytes(host); body = body[:at] + struct.pack('>H', csum(src + dst + s + body + b'\0' * (len(body) % 2)) or 0xffff) + body[at + 2:]; h = struct.pack('>BBHIBBH4s4s', 0x45, 0, 20 + len(body), 0x4000, TTL, kind, 0, src, dst); return h[:10] + struct.pack('>H', csum(h)) + h[12:] + body
def udp(p, port, to, data, host=(192, 0, 2, 1)): return packet(p, 17, host, struct.pack('>HHHH', port, to, 8 + len(data), 0) + data, 6)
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
        w = phone.air(every if rng.random() >= LOSS else [], (b - 1.2) * 1e-3, -300, LATE, OFF, 20, 20 * 10 ** (NOISE / 20), rng)       # deaf for the first 0.3 ms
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
    if p.state == 'attached' and p.rnti: p.want = bool(p.tx) or (bool(p.unacked) and air > p.polled + POLL)
else: print('FAIL after', p.log[-1:], story); sys.exit(1)
