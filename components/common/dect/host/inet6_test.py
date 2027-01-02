#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""scripts/lab/internet.py with IPv6 packets, as a DECT NR+ device behind the fixed side sends them: a ping to that side, names, a page over TCP, a datagram.
The board is the function board() here, the internet is this computer: no port, no other computer is asked."""
import http.server, importlib.util, pathlib, queue, socket, struct, sys, threading, time

path = pathlib.Path(__file__).resolve().parents[4] / 'scripts/lab/internet.py'
sys.modules.setdefault('serial', type(sys)('serial')), sys.modules.setdefault('serial.tools', type(sys)('tools')), sys.modules.setdefault('serial.tools.list_ports', type(sys)('ports'))
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location('internet', path)
net = importlib.util.module_from_spec(spec)
spec.loader.exec_module(net)

ends = bytes.fromhex('fd010203040500001122334455667788')
cell, page = ends[:12] + ends[8:12], bytes(range(256)) * 40
site = net.MADE + socket.inet_aton('192.0.2.1')         # an address for examples: here it is this computer
net.reach = lambda host: '127.0.0.1' if host == site else 'nowhere'
net.lookup = lambda name, minute: (['192.0.2.1'], 0) if name == 'site.test' else ([], 3)
net.socket.getaddrinfo, real = (lambda name, port, family=0, *rest, **more: (_ for _ in ()).throw(OSError()) if family == socket.AF_INET6 else real(name, port, family, *rest, **more)), socket.getaddrinfo
net.mtu = 1280
threading.Thread(target=net.clock, daemon=True).start()


def board(wait=5):
    """What the board gets: it asks until there is a packet. Its checksums are right."""
    end = time.monotonic() + wait
    while time.monotonic() < end:
        with net.lock: net.asked = net.asked or time.monotonic(); net.send()
        try: packet = net.out.get(timeout=0.05)[2:]
        except queue.Empty: continue
        if not packet: continue
        assert packet[0] == 0x60 and struct.unpack('!H', packet[4:6])[0] == len(packet) - 40 <= 1240 and packet[24:40] == ends, packet[:40].hex()
        assert net.checksum(packet[8:40] + struct.pack('!II', len(packet) - 40, packet[6]) + packet[40:]) == 0, 'checksum'
        return packet[6], packet[8:24], packet[40:]
    raise SystemExit('FAIL: no packet')


def go(proto, to, body):
    with net.lock: net.from_phone(net.ip(proto, ends, to, body))


def name(text, kind):
    go(net.UDP, cell, struct.pack('!HHHHHHHHHH', 5000, 53, 0, 0, 7, 256, 1, 0, 0, 0) + b''.join(bytes([len(p)]) + p.encode() for p in text.split('.')) + struct.pack('!BHH', 0, kind, 1))
    proto, host, body = board()
    assert (proto, host, body[:4]) == (net.UDP, cell, struct.pack('!HH', 53, 5000))
    return body[8 + 3] & 15, body[8 + 7], body[-16:]


class Web(http.server.BaseHTTPRequestHandler):
    def do_GET(self): self.send_response(200), self.end_headers(), self.wfile.write(page)
    def log_message(self, *args): pass


web, echo = http.server.HTTPServer(('127.0.0.1', 0), Web), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
echo.bind(('127.0.0.1', 0))
threading.Thread(target=web.serve_forever, daemon=True).start()
go(net.ICMP6, cell, b'\x80\0\0\0hello')
assert board() == (net.ICMP6, cell, net.ip(net.ICMP6, cell, ends, b'\x81\0\0\0hello')[40:]), 'ping'
assert name('site.test', 28) == (0, 1, site), 'name'
assert name('nobody.test', 28)[:2] == (3, 0), 'no such name'
go(net.UDP, site, struct.pack('!HHHH', 6000, echo.getsockname()[1], 13, 0) + b'hello')
data, who = echo.recvfrom(100)
echo.sendto(data * 2, who)
assert board()[2][8:] == b'hello' * 2, 'datagram'
# a page: our SYN, the request, an acknowledgement for each segment
port, seq, ack, out = web.server_address[1], 1000, 0, b''
tcp = lambda flags, data=b'': go(net.TCP, site, struct.pack('!HHIIBBHHH', 7000, port, seq, ack, 80, flags, 5000, 0, 0) + data)
tcp(net.SYN)
while True:
    proto, host, body = board()
    assert (proto, host) == (net.TCP, site)
    number, flags, data = struct.unpack('!I', body[4:8])[0], body[13], body[(body[12] >> 4) * 4:]
    if flags & net.SYN:
        assert body[20:24] == struct.pack('!BBH', 2, 4, 1220), 'largest segment'
        seq, ack = seq + 1, number + 1
        tcp(net.ACK), tcp(net.ACK | net.PSH, b'GET / HTTP/1.0\r\n\r\n')
        seq += 18
    elif number == ack:
        out, ack = out + data, ack + len(data) + (flags & net.FIN)
        tcp(net.ACK)
        if flags & net.FIN: break
assert out.endswith(page), 'page'
print('PASS: internet.py with IPv6: ping, names, a datagram, a page of', len(page), 'bytes')
