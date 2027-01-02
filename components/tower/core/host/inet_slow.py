#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""inet_slow.py [LOSS [SEED]]: scripts/lab/internet.py behind a slow cell, with a phone whose own apps are busy, as after each sign-in. Two and a half
minutes, all cases side by side, no rights needed. LOSS percent of the packets are lost each way. Exit 0 when all are within their limits.

The phone has ONE queue up, first come, first served, and TCP as Linux has it: a SYN again after 1, 2, 4 .. s, ten segments at first, a repeat that
waits twice as long each time; it obeys the window. Each of its apps wants 1,700 bytes up (a TLS hello of today), 4,200 down, 400 up, 3,000 down, gives up
after 30 s and tries again 5 s later. From second 60 on somebody waits: 20 pings, then pages of the same size at 60, 75 and 90 s."""
import collections, heapq, os, pathlib, pty, random, select, socket, struct, subprocess, sys, threading, time, tty

HERE, PHONE, MTU, SEG, STEPS = pathlib.Path(__file__).resolve().parent, bytes([10, 45, 0, 2]), 576, 536, (1700, 4200, 400, 3000)
CASES = {       # blocks a second up and down (inet_sim.py has the fast cell), bytes in a block, the cell's word, apps; limits: the pings' median, good pages
    '3G, one board: 5 apps': (9.9, 24.5, 56, 560, 5, 5, 2),
    '3G, one board: 12 apps': (9.9, 24.5, 56, 560, 12, 8, 0),
    '4G: 8 apps': (100, 150, 40, 4000, 8, .5, 3),
    '4G: 80 apps': (100, 150, 40, 4000, 80, 2, 2)}


def checksum(data):
    total = sum(struct.unpack(f'!{(len(data) + 1) // 2}H', data + b'\0' * (len(data) % 2)))
    total = (total & 0xffff) + (total >> 16)
    return ~(total + (total >> 16)) & 0xffff


def ip(proto, host, body):
    at = {1: 2, 6: 16}[proto]
    body = body[:at] + struct.pack('!H', checksum((PHONE + host + struct.pack('!HH', proto, len(body)) if proto == 6 else b'') + body)) + body[at + 2:]
    head = struct.pack('!BBHHHBBH4s4s', 0x45, 0, 20 + len(body), 0, 0, 64, proto, 0, PHONE, host)
    return head[:10] + struct.pack('!H', checksum(head)) + head[12:] + body


class Phone:
    def __init__(self): self.start, self.queue, self.timers, self.conns, self.ports, self.order = time.monotonic(), collections.deque(), [], {}, iter(range(20000, 60000)), iter(range(1 << 30))
    def now(self): return time.monotonic() - self.start
    def later(self, wait, job): heapq.heappush(self.timers, (self.now() + wait, next(self.order), job))


class Conn:
    """One connection, sequence numbers from 1000; done(good, seconds)."""
    def __init__(self, phone, patience, done):
        self.phone, self.done, self.port, self.began = phone, done, next(phone.ports), phone.now()
        self.on, self.una, self.nxt, self.end, self.rcv, self.window, self.cwnd, self.wait, self.tries, self.step, self.got, self.timer = False, 1, 1, 1, 0, 0, 10 * SEG, 1, 0, 0, 0, 0
        phone.conns[self.port] = self
        phone.later(patience, lambda: self.over(False))
        self.syn()

    def send(self, flags, seq, data=b''):
        self.phone.queue.append(ip(6, HOST, struct.pack('!HHIIBBHHH', self.port, PORT, 1000 + seq, self.rcv, 80, flags, 65535, 0, 0) + data))

    def syn(self): self.send(2, 0), self.arm()

    def arm(self):
        self.timer += 1
        self.phone.later(self.wait, lambda mine=self.timer: self.again() if mine == self.timer and self.port in self.phone.conns else None)

    def again(self):
        if not self.on:
            self.tries, self.wait = self.tries + 1, 2 * self.wait
            return self.syn() if self.tries < 6 else None
        if self.una == self.nxt == self.end: return
        self.wait, self.cwnd = min(2 * self.wait, 60), SEG
        if self.una < self.nxt: self.send(24, self.una, b'u' * min(SEG, self.nxt - self.una))
        else: self.send(16, self.una - 1)               # is the window open again?
        self.arm()

    def go(self):
        while self.nxt < self.end:
            size = min(SEG, self.end - self.nxt)
            room = min(self.window, self.cwnd) - (self.nxt - self.una)
            if room < size and (room <= 0 or self.nxt > self.una): break
            size = min(size, room)
            self.send(24, self.nxt, b'u' * size)
            self.nxt += size
        if self.end > self.una: self.arm()

    def heard(self, seq, ack, flags, window, data):
        if flags & 4: return self.over(False)
        self.window = window
        if flags & 2:
            if not self.on: self.on, self.rcv, self.wait, self.end, self.timer = True, seq + 1 & 0xffffffff, max(1, self.phone.now() - self.began), self.end + STEPS[0], self.timer + 1
            self.send(16, self.nxt)
            return self.go()
        if self.una < ack - 1000 <= self.nxt: self.cwnd, self.una, self.wait, self.timer = self.cwnd + ack - 1000 - self.una, ack - 1000, max(1, min(self.wait, 8)), self.timer + 1
        if data and seq == self.rcv:
            self.rcv, self.got = self.rcv + len(data) & 0xffffffff, self.got + len(data)
            if self.got >= STEPS[self.step + 1]:
                self.got, self.step = 0, self.step + 2
                if self.step == len(STEPS): return self.over(True)
                self.end += STEPS[self.step]
            elif self.got // SEG % 2 == 0 or len(data) < SEG: self.send(16, self.nxt)
        elif data: self.send(16, self.nxt)
        self.go()

    def over(self, good):
        if self.phone.conns.pop(self.port, None):
            self.send(17 if good else 20, self.nxt)
            self.done(good, self.phone.now() - self.began)


def case(name, loss, up, down, block, word, apps, slowest, pages):
    """One cell and its phone; prints a line, returns whether it is within the limits."""
    port, end = pty.openpty()
    tty.setraw(end)
    relay = subprocess.Popen([sys.executable, HERE.parents[3] / 'scripts/lab/internet.py', os.ttyname(end)], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    phone, waiting, pings, done, text, asked, most, credit, last = Phone(), collections.deque(), {}, [], b'', False, 0, [0, 0], 0
    app = lambda: Conn(phone, 30, lambda good, _: good or phone.later(5, app))
    for _ in range(apps): phone.later(3 + 20 * random.random(), app)
    for k in range(20): phone.later(60 + k, lambda k=k: (pings.setdefault(k, [phone.now(), 99]), phone.queue.append(ip(1, HOST, struct.pack('!BBHHH', 8, 0, 0, 77, k) + bytes(56)))))
    for at in 60, 75, 90: phone.later(at, lambda: Conn(phone, 60, lambda good, took: done.append(took if good else None)))
    cost = lambda packet: -(-(len(packet) + 2) // block)
    while (now := phone.now()) < 152:
        while phone.timers and phone.timers[0][0] <= now: heapq.heappop(phone.timers)[2]()
        most, credit, last = max(most, sum(map(len, phone.queue))), [min(have + (now - last) * rate, cost(q[0]) + 1 if q else 1) for have, rate, q in zip(credit, (up, down), (phone.queue, waiting))], now
        while phone.queue and credit[0] >= cost(phone.queue[0]):
            packet = phone.queue.popleft()
            credit[0] -= cost(packet)
            if random.random() * 100 >= loss:
                for at in range(0, len(packet), 24): os.write(port, (b'ip-' if at else b'ip+') + packet[at:at + 24].hex().encode() + b'\r\n')
        while waiting and credit[1] >= cost(waiting[0]):
            packet = waiting.popleft()
            credit[1] -= cost(packet)
            if random.random() * 100 < loss: continue
            if packet[9] == 1: k = packet[27]; pings[k][1] = min(pings[k][1], phone.now() - pings[k][0])
            else:
                _, to, seq, ack, offset, flags, window = struct.unpack('!HHIIBBH', packet[20:36])
                if to in phone.conns: phone.conns[to].heard(seq, ack, flags, window, packet[20 + (offset >> 4 << 2):])
        if select.select([port], [], [], 0)[0]: text += os.read(port, 65536)
        while len(text) > 1 and len(text) >= 2 + (size := text[0] << 8 | text[1]):
            if size: waiting.append(text[2:2 + size])
            text, asked = text[2 + size:], False
        if not asked and now > 2 and sum(map(cost, waiting)) < 8: asked = os.write(port, b'ip? %d %d\r\n' % (MTU, word))
        time.sleep(0.004)
    relay.kill()
    came, good = sorted(took for _, took in pings.values() if took < 99), [took for took in done if took]     # (a ping goes once: one lost stays lost)
    middle = came[len(came) // 2] if len(came) >= 15 * (1 - loss / 100) ** 2 else 99
    fine = middle <= slowest * (1 + loss / 5) and len(good) >= pages * (loss < 20)
    print(f'  {name:24} pings: {len(came)} of 20, median {middle:4.1f} s; pages: {len(good)} of 3{"".join(f", {took:.0f} s" for took in good)}; the queue at most {most} bytes{"" if fine else "   FAIL"}', flush=True)
    return fine


def server():
    def one(sock):
        try:
            for n, size in enumerate(STEPS):
                if n % 2: sock.sendall(b'd' * size)
                while not n % 2 and size: size -= len(sock.recv(size)) or 1 / 0
        except (OSError, ZeroDivisionError): pass
        sock.close()
    while True: threading.Thread(target=one, args=(LISTENS.accept()[0],), daemon=True).start()


loss, seed = (*map(int, sys.argv[1:]), 0, 1)[:2] if len(sys.argv) > 1 else (0, 1)
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
    s.connect(('192.0.2.1', 9))                          # (sends nothing) this computer's address
    HOST = socket.inet_aton(s.getsockname()[0])
LISTENS = socket.create_server((socket.inet_ntoa(HOST), 0), backlog=400)
PORT = LISTENS.getsockname()[1]
children = []
for name, values in CASES.items():                       # a process each: they must keep their time
    if not (child := os.fork()):
        random.seed(seed)
        os._exit(not case(name, loss, *values))
    children.append(child)
threading.Thread(target=server, daemon=True).start()
failed = sum(os.waitpid(child, 0)[1] != 0 for child in children)
sys.exit(print(f'slow cells, {loss} % lost: {failed} failed' if failed else f'slow cells, {loss} % lost: PASS') or failed)
