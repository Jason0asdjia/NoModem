#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""internet.py: internet for the phones on the S3 cell, through this computer.        python internet.py [port]

    phone <-radio-> S3 cell <-USB-> this script <-normal sockets-> internet, local network

The cell (a lab build) hands every IPv4 packet of a phone that is not for the cell itself to this script. A TCP
connection ends here (class Tcp) and its bytes go on through a normal socket; so do UDP packets. DNS questions are
answered by this computer's own resolver, pings by its own `ping`. So a phone reaches what this computer reaches, and
nobody reaches the phone. No administrator rights, no network settings. Ctrl+C ends it; half a minute later the cell
is as it was. Needs Python 3.8 and pyserial. Tested on Linux only, meant for macOS and Windows too.

On the USB port (components/tower/core/tower_host.h) a phone's packet is hex in console lines, "ip+..." and "ip-...".
"ip? 1020 4000": the radio can take a packet for a phone, of at most 1020 bytes, and a phone can send 4000 bytes a
second (0: not known). The answer is a packet, or after 0.3 s none.
Packets are only made when the radio asks, so nothing queues up here: a slow radio slows the sockets down, and they the
servers. Radio and USB repeat by themselves what is lost, so a very simple TCP is enough: what is not the next byte is
dropped, and what is not acknowledged within 3 s is all sent again.

What a phone sends waits in the phone, first come, first served: a ping, a click and a download's acknowledgements behind an app's upload. Where the
way up is slow (uplink) all connections' windows together are therefore a second of it at most, or two packets: share().

DECT NR+ (apps/dect) has IPv6 packets; all of the above is the same for them. A name that has no IPv6 address, or none that this computer could
use, gets one made from its IPv4 address (64:ff9b::/96, RFC 6052), and what goes there leaves this computer by IPv4.

Threads: one reads the port and handles the phones' packets, one writes to it, one per connection reads its socket,
one keeps the time. They share everything under one lock."""
import functools, itertools, os, queue, select, signal, socket, struct, subprocess, sys, threading, time
import serial, serial.tools.list_ports

CELL = bytes([10, 45, 0, 1])            # the cell's own address, which is the phones' DNS server
ICMP, TCP, UDP, ICMP6 = 1, 6, 17, 58
MADE = bytes([0, 0x64, 0xff, 0x9b]) + bytes(8)  # an IPv6 address that has an IPv4 address at its end
FIN, SYN, RST, PSH, ACK, M = 1, 2, 4, 8, 16, 0xffffffff
lock = threading.RLock()
tcps, udps = {}, {}                     # (protocol, phone, phone port, host, host port) -> Tcp; -> socket
answers = []                            # packets for the phones outside of TCP connections
out = queue.SimpleQueue()               # what the board gets next
uplink = 0                              # bytes a second from a phone, if the cell says so: then its connections share it; 0: no limit
evenly = itertools.cycle((0, 1))
heard, refused = 0, {}                   # packets from the phones; those that go nowhere, by reason
lag, turns = 0.0, 0                     # how long the last answer to new room took; how often there was some
asked, mtu = None, 0                    # when the board asked for a packet, None: it has its answer; the largest one


def thread(function, *arguments): threading.Thread(target=function, args=arguments, daemon=True).start()


def checksum(data):
    total = sum(struct.unpack(f'!{(len(data) + 1) // 2}H', data + b'\0' * (len(data) % 2)))
    total = (total & 0xffff) + (total >> 16)
    return ~(total + (total >> 16)) & 0xffff


def ip(proto, src, dst, body):
    """The IPv4 packet with this body, its checksums filled in."""
    at = {ICMP: 2, ICMP6: 2, TCP: 16, UDP: 6}[proto]                         # where the body has its checksum
    if len(src) == 16:
        body = body[:at] + struct.pack('!H', checksum(src + dst + struct.pack('!II', len(body), proto) + body) or 0xffff) + body[at + 2:]
        return struct.pack('!IHBB', 6 << 28, len(body), proto, 64) + src + dst + body
    pseudo = b'' if proto == ICMP else src + dst + struct.pack('!HH', proto, len(body))
    body = body[:at] + struct.pack('!H', checksum(pseudo + body) or 0xffff) + body[at + 2:]
    head = struct.pack('!BBHIBBH4s4s', 0x45, 0, 20 + len(body), 0x4000, 64, proto, 0, src, dst)
    return head[:10] + struct.pack('!H', checksum(head)) + head[12:] + body


def most(phone): return mtu - (40 if len(phone) == 4 else 60)                # bytes of TCP in a packet


def reach(host):
    """The address, for this computer's sockets and its ping."""
    host = host[12:] if host[:12] == MADE else host
    return socket.inet_ntop(socket.AF_INET if len(host) == 4 else socket.AF_INET6, host)


def cell(phone): return CELL if len(phone) == 4 else phone[:12] + phone[8:12]    # DECT NR+: both halves of its end are the fixed side's number


def share():
    """Under the lock: who may send now. First the connections with little to say, the newest before the others (somebody waits for it), but each fourth
    turn is for the one that waits longest; then the long uploads, segment by segment, on a slow cell in half of the room. A new connection has no answer before its
    turn. Few with little to say use all of their room: while the phone's queue is short there is twice as much for them."""
    global turns
    now, size = time.monotonic(), mtu - 40
    pipe = max(min(uplink, 4 * size), uplink * 2 // 5, 2 * size)             # 0.4 s if that is enough for two uploads: more only waits in the phone
    room = pipe - sum(flow.edge - flow.ack & M for flow in tcps.values() if flow.busy and now - flow.moved < 10)
    flows = sorted((flow for flow in tcps.values() if flow.sock and flow.edge - flow.ack & M < (size if flow.burst > 8192 else 1)), key=lambda flow: (flow.burst > 8192, -flow.began))
    if flows and turns % 4 == 0: flows.insert(0, min(flows, key=lambda flow: (flow.burst > 8192, flow.moved)))
    for flow in dict.fromkeys(flows):
        long = flow.burst > 8192
        more = size if long else 2 * size
        if room < more + (pipe // 2 * (pipe == 2 * size) if long else -pipe * (lag < 0.6)): return
        turns, room = turns + 1, room - more
        if flow.edge == flow.ack: flow.given = now
        flow.edge, flow.busy, flow.moved, flow.ack_due = flow.edge + more & M, True, now, True


def send(*packets):
    """Under the lock: these answers wait for the board (a longer one than mtu is dropped). If it has asked, it
    gets a packet now: an answer, or a connection's, those with little to send first; after 0.3 s: none."""
    global asked
    answers.extend(p for p in packets if len(p) <= mtu)
    if uplink: share()
    if asked is None: return
    packet = answers.pop(0) if answers else b''
    largest = max(tcps.values(), key=lambda flow: flow.got, default=None) if next(evenly) else None      # each other packet is for the largest download
    for flow in sorted(tcps.values(), key=lambda flow: (flow is not largest, len(flow.out) > mtu - 40)):
        if packet: break
        packet = flow.packet()
        if packet:
            flow.got += len(packet)
            tcps[flow.key] = tcps.pop(flow.key)                              # the others' turn next
    if packet or time.monotonic() - asked > 0.3:
        asked = None
        out.put(struct.pack('!H', len(packet)) + packet)


def segment(key, seq, ack, flags, data=b'', options=b'', window=65535):
    _, phone, port, host, to = key
    head = struct.pack('!HHIIBBHHH', to, port, seq & M, ack & M, 80 + 4 * len(options), flags, window, 0, 0)
    return ip(TCP, host, phone, head + options + data)


class Tcp:
    """A phone's connection; it begins with the phone's SYN. To the phone go our SYN, the bytes of self.out and, when
    the host has ended (self.eof), our FIN. self.una is the sequence number of the first of these that the phone has
    not acknowledged; self.sent of them are under way. self.ack is the next one that we want from the phone.
    With an uplink: it may send up to self.edge; burst: bytes since its last pause; busy: it is thought to have more to send; moved: when it sent or got room;
    given: when it got the room that it uses now, 0: some of it has come."""

    def __init__(self, key, seq):
        self.key, self.ack, self.una, self.sent, self.window, self.out = key, seq + 1 & M, 0, 0, 0, bytearray()
        self.syn, self.eof, self.done, self.fin, self.ack_due = True, False, False, False, False
        self.got = 0                                                         # bytes sent to the phone
        self.edge, self.burst, self.busy, self.began, self.moved, self.given = self.ack, 0, False, time.monotonic(), time.monotonic(), 0
        self.sock, self.sent_at, self.tries = None, 0.0, 0                   # syn: ours is not acknowledged yet
        thread(self.run)                                                     # done: our FIN is; fin: the phone's came

    def run(self):
        """Thread: connects, then reads the socket, never far ahead of the phone."""
        try:
            sock = socket.create_connection((reach(self.key[3]), self.key[4]), 20)
            sock.setblocking(False)                                          # nothing waits while it holds the lock
            with lock:
                if tcps.get(self.key) is not self: return                    # the phone has given up
                self.sock = sock
                send()
            while not self.eof:
                select.select([sock], [], [])
                with lock:
                    data = sock.recv(4096)
                    self.out += data
                    self.eof = not data
                    send()
                while len(self.out) > (65536 if uplink else 8192): time.sleep(0.05)
        except OSError:                                                      # refused, no way there, broken
            with lock: self.close(RST | ACK)

    def packet(self):
        """The next packet for the phone; empty: there is nothing to send."""
        if not self.sock or self.syn and (self.sent or uplink and self.edge == self.ack): return b''
        at, options = self.sent, struct.pack('!BBH', 2, 4, most(self.key[1])) if self.syn else b''   # our largest segment
        data = bytes(self.out[at:min(at + most(self.key[1]), self.window)])           # (nothing yet with our SYN: window 0)
        fin = self.eof and not self.syn and not self.done and at + len(data) == len(self.out)
        if not (self.syn or data or fin or self.ack_due): return b''
        if not at: self.sent_at = time.monotonic()
        self.sent, self.ack_due = at + self.syn + len(data) + fin, False
        return segment(self.key, self.una + at, self.ack, ACK | SYN * self.syn | FIN * fin | PSH * bool(data), data, options, self.edge - self.ack & M if uplink else 65535)

    def heard(self, seq, ack, flags, window, data):
        """A segment from the phone."""
        if flags & RST: return self.close()
        if flags & SYN or not self.sock: return                              # again: our answer is on its way
        new = ack - self.una & M                                             # so much is acknowledged
        if 0 < new <= self.syn + len(self.out) + (self.eof and not self.done):
            self.una, self.sent, new, self.syn = ack, max(self.sent - new, 0), new - self.syn, False
            self.done = self.done or new > len(self.out)
            del self.out[:new]
            self.sent_at, self.tries = time.monotonic(), 0
        self.window = window
        self.ack_due |= bool(data or flags & FIN or seq != self.ack)
        if seq == self.ack:
            try:
                taken = self.sock.send(data) if data else 0
                self.ack = self.ack + taken & M
                if data and uplink: self.took(taken)
                if flags & FIN and taken == len(data):
                    self.ack, self.fin = self.ack + 1 & M, True
                    self.sock.shutdown(socket.SHUT_WR)
            except BlockingIOError: pass                                     # a full socket: the phone sends it again
            except OSError: return self.close(RST | ACK)
        if self.fin and self.done: self.close(ACK)

    def took(self, size):
        """So many bytes have come. After less than a whole segment it has said what it had to say, unless it is a long upload: it may begin again at any
        time, and that room is not counted."""
        global lag
        now, whole = time.monotonic(), mtu - 40
        if self.given:                                                       # first come, first served: who had room before this one has nothing to send
            for flow in tcps.values(): flow.busy &= flow.moved > self.given - 0.3
            lag, self.given = now - self.given, 0
        self.burst = size + (self.burst if now - self.moved < 2 else 0)
        self.moved, self.busy = now, size >= whole or self.burst > 8192
        if not self.busy: self.edge = self.ack + 2 * whole & M
        elif self.edge - self.ack & 1 << 31: self.edge = self.ack            # (it has sent more than it might)

    def close(self, flags=0):
        """The end; with flags: and a last segment for the phone."""
        if tcps.pop(self.key, None) is None: return
        self.out.clear()
        try: self.sock.shutdown(socket.SHUT_RDWR)                            # wakes its thread, which was the last user
        except (AttributeError, OSError): pass
        if flags: send(segment(self.key, self.una + self.sent, self.ack, flags))


def udp(key, sock):
    """Thread: what the host answers, until it has been silent for a minute."""
    _, phone, port, host, to = key
    try:
        while True:
            data = sock.recv(65535)
            with lock: send(ip(UDP, host, phone, struct.pack('!HHHH', to, port, 8 + len(data), 0) + data))
    except OSError:
        with lock: udps.pop(key).close()


@functools.lru_cache(1000)
def lookup(name, minute):
    """The IPv4 addresses and the answer code of a name, by this computer's resolver, once a minute: with USB tethering on it
    asks the phone, too, and the phone asks us; answered at once, that ends."""
    try: return sorted({a[4][0] for a in socket.getaddrinfo(name, 0, socket.AF_INET)})[:8], 0
    except (OSError, UnicodeError): return [], 3                             # no such name


def lookup6(name, minute):
    """The same for IPv6: those of a computer that has it, else made from the IPv4 ones."""
    try: found = sorted({a[4][0] for a in socket.getaddrinfo(name, 0, socket.AF_INET6, flags=socket.AI_ADDRCONFIG)})[:4]
    except (OSError, UnicodeError): found = []
    if found: return [socket.inet_pton(socket.AF_INET6, a) for a in found], 0
    addresses, code = lookup(name, minute)
    return [MADE + socket.inet_aton(a) for a in addresses], code


def dns(phone, port, question):
    """Thread: a question for this computer's resolver. Addresses for type A, and for AAAA if the phone has IPv6; no answer for the other types."""
    end, name, addresses, code = 12, [], [], 0
    while question[end]:
        name.append(question[end + 1:end + 1 + question[end]].decode('latin1'))
        end += 1 + question[end]
    if question[end + 1:end + 5] == b'\0\1\0\1':                             # type A, class IN
        addresses, code = lookup('.'.join(name), time.time() // 60)
        addresses = [socket.inet_aton(a) for a in addresses]
    elif question[end + 1:end + 5] == b'\0\x1c\0\1' and len(phone) == 16:
        addresses, code = lookup6('.'.join(name), time.time() // 60)
    reply = question[:2] + struct.pack('!HHHHH', 0x8180 | code, 1, len(addresses), 0, 0) + question[12:end + 5]
    reply += b''.join(struct.pack('!HHHIH', 0xc00c, 1 if len(a) == 4 else 28, 1, 60, len(a)) + a for a in addresses)
    with lock: send(ip(UDP, cell(phone), phone, struct.pack('!HHHH', 53, port, 8 + len(reply), 0) + reply))


def ping(phone, host, echo):
    """Thread: answers a phone's ping when this computer's own ping has an answer."""
    command = ['ping6' if sys.platform == 'darwin' and ':' in reach(host) else 'ping', '-n' if os.name == 'nt' else '-c', '1', reach(host)]
    if host == cell(phone) or subprocess.run(command, stdout=subprocess.DEVNULL).returncode == 0:
        with lock: send(ip(ICMP, host, phone, b'\0\0\0\0' + echo[4:]) if len(host) == 4 else ip(ICMP6, host, phone, b'\x81\0\0\0' + echo[4:]))


def from_phone(packet):
    """Under the lock: one packet. (The cell has checked that the source address is the phone's own.)"""
    six = packet[0] >> 4 == 6
    proto, hops, phone, host, body = (packet[6], packet[7], packet[8:24], packet[24:40], packet[40:]) if six else (packet[9], packet[8], packet[12:16], packet[16:20], packet[20:])
    end = host[12:] if host[:12] == MADE else host                           # where it goes in the end
    # Not the phone's own but forwarded by it is what has lost a hop (of 64, 128 or 255, as systems send it): with USB tethering on, this
    # computer's own traffic, which would come back here in a circle.
    why = 'options' if (proto not in (TCP, UDP, ICMP6) if six else packet[0] != 0x45) else 'fragment' if not six and (packet[6] & 0x3f or packet[7]) else 'address' if end[0] in ((0, 127) if len(end) == 4 else (0,)) or end[0] >= (224 if len(end) == 4 else 0xfe) else f'{hops} hops left' if hops in (63, 127, 254) else ''
    if why:
        refused[why] = refused.get(why, 0) + 1
        return
    port, to = struct.unpack('!HH', body[:4])
    key = proto, phone, port, host, to
    if (proto, body[0]) in ((ICMP, 8), (ICMP6, 128)): thread(ping, phone, host, body)
    elif proto == UDP and (host, to) == (cell(phone), 53): thread(dns, phone, port, body[8:])
    elif proto == UDP:
        if key not in udps:
            udps[key] = socket.socket(socket.AF_INET if len(end) == 4 else socket.AF_INET6, socket.SOCK_DGRAM)
            udps[key].settimeout(60)
            udps[key].connect((reach(host), to))                  # connected: only this host is heard
            thread(udp, key, udps[key])
        udps[key].send(body[8:])
    elif proto == TCP:
        seq, ack, offset, flags, window = struct.unpack('!IIBBH', body[4:16])
        data = body[offset >> 4 << 2:]
        if key in tcps: tcps[key].heard(seq, ack, flags, window, data)
        elif flags & SYN: tcps[key] = Tcp(key, seq)
        elif not flags & RST: send(segment(key, ack, seq + len(data) + (flags & FIN), RST | ACK))   # an old connection


def clock():
    """Thread: what goes by the time."""
    for n in itertools.count():
        time.sleep(0.1)
        with lock:
            send()
            for flow in list(tcps.values()):
                if flow.sent and time.monotonic() - flow.sent_at > 3:        # not acknowledged: all of it again,
                    flow.sent, flow.tries = 0, flow.tries + 1                # 20 times, then the phone is gone
                    if flow.tries > 20: flow.close(RST | ACK)
        if n % 50 == 0: print(f'internet: {len(tcps)} TCP connections, {len(udps)} UDP, {heard} packets' + ''.join(f', {n} refused: {why}' for why, n in refused.items()), flush=True)


def typed():
    """Thread: what is typed here goes to the board as it is: "t <number> <text>", a text message from the cell."""
    for line in sys.stdin: out.put(b'\n' + line.encode())      # first the end of an answer that no phone waited for


def write():
    """Thread: a write ends when the board has read it all. With a phone in trouble that takes seconds: no lock here."""
    while True: board.write(out.get())


def listen():
    """Reads the port for ever. The console's other lines are printed."""
    global asked, mtu, heard, uplink
    text = packet = b''
    while True:
        *lines, text = (text + board.read(max(board.in_waiting, 1))).split(b'\n')
        for line in lines:
            kind = line[:3]
            if kind == b'ip?':
                asked, (mtu, uplink) = time.monotonic(), (*map(int, line[3:].split()), 0, 0)[:2]
                with lock: send()
            elif kind in (b'ip+', b'ip-'):
                try:
                    packet = (packet if kind == b'ip-' else b'') + bytes.fromhex(line[3:].decode())
                    with lock:
                        if len(packet) == (40 + (packet[4] << 8 | packet[5]) if packet[0] >> 4 == 6 else packet[2] << 8 | packet[3]):
                            heard += 1
                            from_phone(packet)
                except (OSError, ValueError, IndexError, struct.error) as why:   # no packet we understand, or no way there
                    refused[type(why).__name__] = refused.get(type(why).__name__, 0) + 1
            else: print(line.decode('ascii', 'replace').strip(), flush=True)


def main(names):
    """names: the port of the cell, or none: then the only board there is."""
    global board
    names = names or [p.device for p in serial.tools.list_ports.comports() if (p.vid, p.pid) == (0x303a, 0x1001)]
    if len(names) != 1: sys.exit(f'{len(names)} boards {names}: give the port of the cell: internet.py PORT')
    # The port's DTR and RTS lines are the chip's reset and boot lines, and "RTS without DTR" resets it. The system raises
    # both together when the port opens, which is harmless; pyserial would then set them one after the other. It must
    # not, and closing the port must leave them alone too (hupcl).
    serial.Serial._update_dtr_state = serial.Serial._update_rts_state = lambda self: None
    board = serial.Serial(names[0], timeout=1, exclusive=True)
    if os.name != 'nt': os.system(f'stty -hupcl < {names[0]}')
    signal.signal(signal.SIGINT, signal.default_int_handler)                 # a shell's background job ignores Ctrl+C
    thread(clock)
    thread(write)
    thread(typed)
    try: listen()
    except (OSError, KeyboardInterrupt) as reason: print('internet off', reason)


if __name__ == '__main__': main(sys.argv[1:])
