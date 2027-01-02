#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""dect_pc.py: this computer's internet through a DECT NR+ board on its USB port (apps/dect, `wire`). Linux, as root.

    sudo python3 scripts/lab/dect_pc.py PORT [--wire "0 1667"] [--netns] [--test | -- program ...]

The board joins the fixed side and says which IPv6 address it has got: this computer uses it on a TUN interface, dect0, with a default route of low
rank and the network's name server. The fixed side's end is internet.py on its computer. Ctrl+C ends it.

--wire    the numbers behind the board's command: power step, channel, gain
--netns   dect0 is in a network namespace of its own, with the program or the test: the only way if internet.py runs on this same computer, whose own
          traffic would go in a circle. Nothing outside changes, and all of it is gone with this process, however it ends: the namespaces have no name,
          and the name server's file is seen inside only
--test    a ping, a name, a page, a file of 90 kB, a line each, and PASS or FAIL
program   runs until it ends, as the user who called sudo; without it and --test: until Ctrl+C

The USB protocol is that of components/tower/core/tower_host.h, and a line "ip6 " with address and name server in hex. Packets are only taken from the
interface when the board asks, so they queue in the system, not here."""
import argparse, ctypes, fcntl, os, pathlib, select, socket, struct, subprocess, sys, threading, time, urllib.request

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.dont_write_bytecode = True
from load_sim import open_port          # it leaves the chip's reset lines alone

PAGE, FILE = 'http://example.com/', 'http://ftp.gnu.org/gnu/hello/hello-1.3.tar.gz'


def call(*command, **more): subprocess.run(command, check=True, **more)


def alone():
    """From here on this process has a network and a view of the files of its own. Before any thread."""
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.unshare(0x40000000 | 0x00020000): raise OSError(ctypes.get_errno(), 'unshare')      # CLONE_NEWNET, CLONE_NEWNS
    call('mount', '-n', '--make-rprivate', '/')
    call('ip', 'link', 'set', 'lo', 'up')


def tun():
    fd = os.open('/dev/net/tun', os.O_RDWR | os.O_NONBLOCK)
    fcntl.ioctl(fd, 0x400454ca, struct.pack('16sH22x', b'dect0', 0x1001))    # TUNSETIFF: IFF_TUN, IFF_NO_PI
    return fd


def online(address, server, own):
    """dect0 with this address; at first, and when the network has given another one."""
    call('ip', 'link', 'set', 'dect0', 'mtu', '1280', 'txqueuelen', '10', 'up')
    call('ip', '-6', 'address', 'flush', 'dev', 'dect0', 'scope', 'global')
    call('ip', '-6', 'address', 'add', address + '/128', 'dev', 'dect0', 'nodad')
    call('ip', '-6', 'route', 'replace', 'default', 'dev', 'dect0', 'metric', '5000')
    if not own:
        try: return subprocess.run(['resolvectl', 'dns', 'dect0', server], check=False)
        except FileNotFoundError: return print(f'no resolvectl here: to use names, set the name server {server} by hand', flush=True)
    call('mount', '-n', '-t', 'tmpfs', 'tmpfs', '/mnt')                            # seen here only, as all mounts from now on
    for name, text in ('resolv.conf', f'nameserver {server}\noptions timeout:10\n'), ('nsswitch.conf', 'hosts: files dns\n'):
        pathlib.Path('/mnt', name).write_text(text)
        call('mount', '-n', '--bind', '/mnt/' + name, os.path.realpath('/etc/' + name))
    call('umount', '-n', '-l', '/mnt')


class Board:
    """Packets between the board at port and the interface; up(address, server) when the board has an address."""

    def __init__(self, port, interface, up):
        self.port, self.interface, self.up, self.address, self.asked = open_port(port), interface, up, None, None
        self.count, self.why, self.lock = {'up': 0, 'down': 0, 'broken': 0}, None, threading.Lock()

    def write(self, data):
        with self.lock:                                                      # nothing gets into the middle of a packet
            while data:
                if not select.select([], [self.port], [], 5)[1]: raise OSError('the board does not read')
                data = data[os.write(self.port, data):]

    def start(self, wire):
        self.write(b'q')                                                     # ends what may run
        time.sleep(1)
        self.write(b'\x03\rwire ' + wire.encode() + b'\r')

    def line(self, line):
        kind, line = line[:4], line.strip()
        try:
            if kind[:3] == b'ip?': self.asked, self.most = time.monotonic(), int(line[3:].split()[0])  # (then a number for internet.py)
            elif kind[:3] in (b'ip+', b'ip-'):
                self.packet = (self.packet if kind[2:3] == b'-' else b'') + bytes.fromhex(line[3:].decode())
                if len(self.packet) >= 40 and self.packet[0] >> 4 == 6 and len(self.packet) == 40 + int.from_bytes(self.packet[4:6], 'big'):
                    self.count['down'] += 1
                    if self.address: os.write(self.interface, self.packet)
            elif kind == b'ip6 ':
                both = bytes.fromhex(line[4:].decode())
                address, server = both[:16], socket.inet_ntop(socket.AF_INET6, both[16:])
                if address != self.address: self.up(socket.inet_ntop(socket.AF_INET6, address), server)
                self.address = address
            else: print('board:', line.decode('ascii', 'replace'), flush=True)
        except (ValueError, IndexError, AttributeError): self.count['broken'] += 1

    def run(self):
        """Until the board is gone; then why says so."""
        text = b''
        try:
            while True:
                wait = [self.port] + [self.interface] * bool(self.asked and self.address)
                ready = select.select(wait, [], [], 0.05 if self.asked else 1)[0]
                if self.port in ready:
                    data = os.read(self.port, 4096)
                    if not data: raise OSError('the board is gone')
                    *lines, text = (text + data).split(b'\n')
                    for line in lines: self.line(line)
                if self.asked and self.interface in ready:
                    packet = os.read(self.interface, 2048)
                    # From our address and to one: the system also says hello to its neighbours, which this link does not have.
                    if packet[8:24] == self.address and packet[24] != 0xff and len(packet) <= self.most:
                        self.count['up'], self.asked = self.count['up'] + 1, None
                        self.write(struct.pack('!H', len(packet)) + packet)
                if self.asked and time.monotonic() - self.asked > 0.3: self.asked = self.write(b'\0\0')
        except (OSError, subprocess.CalledProcessError) as why: self.why = why


def test(server):
    """What an app would do."""
    def ping():
        text = subprocess.run(['ping', '-6', '-c', '20', '-i', '0.5', '-W', '5', server], stdout=subprocess.PIPE, text=True).stdout.split('statistics ---\n')[-1]
        return ' 0 received' not in text and 'received' in text, ' '.join(text.split())

    def name():
        return True, socket.getaddrinfo('example.com', 80, socket.AF_INET6, socket.SOCK_STREAM)[0][4][0]

    def load(url):
        size = len(urllib.request.urlopen(url, timeout=60).read())
        return size > 0, f'{size} bytes, {size / (time.monotonic() - began) / 1000:.1f} kB/s'

    good = True
    for what, step in ('ping', ping), ('name', name), ('page', lambda: load(PAGE)), ('file', lambda: load(FILE)):
        began = time.monotonic()
        try: well, text = step()
        except Exception as why: well, text = False, repr(why)
        print(f'{"ok  " if well else "FAIL"} {what}: {text} ({time.monotonic() - began:.1f} s)', flush=True)
        good &= well
    print('PASS' if good else 'FAIL', flush=True)
    return not good


def options(words):
    cut = words.index('--') if '--' in words else len(words)
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('port')
    parser.add_argument('--wire', default='0 1667')
    parser.add_argument('--netns', action='store_true')
    parser.add_argument('--test', action='store_true')
    args = parser.parse_args(words[:cut])
    args.program = words[cut + 1:]
    return args


def main():
    args = options(sys.argv[1:])
    if os.geteuid(): sys.exit('only root may make a network interface: sudo python3 ' + ' '.join(sys.argv))
    if args.netns: alone()
    ready, servers = threading.Event(), []
    def up(address, server):
        online(address, server, args.netns)
        print(f'online: {address}, name server {server}', flush=True)
        servers.append(server), ready.set()
    board = Board(args.port, tun(), up)
    result = 1
    try:
        board.start(args.wire)
        link = threading.Thread(target=board.run, daemon=True)
        link.start()
        for _ in range(60):
            if ready.wait(1) or not link.is_alive(): break
        if not ready.is_set(): print('FAIL: no address', board.why or 'in a minute')
        elif args.test: result = test(servers[-1])
        elif args.program:
            who = {key: int(os.environ[name]) for key, name in (('user', 'SUDO_UID'), ('group', 'SUDO_GID')) if name in os.environ}
            result = subprocess.run(args.program, extra_groups=[], **who).returncode
        else: link.join()
    except KeyboardInterrupt: pass
    finally:
        try: board.write(b'q')                                               # the board says goodbye; dect0 goes with this process
        except OSError: pass
        print('ended:', board.why or 'the board is told', board.count, flush=True)
    return result


if __name__ == '__main__': sys.exit(main())
