#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""scripts/lab/dect_pc.py without a board and without root: a pty is the USB port, with the board's own code behind it (pc_board.c), a pair of sockets is
the interface. pc_test.py <libboard.so>"""
import ctypes, importlib.util, os, pathlib, pty, select, socket, sys, threading, time, tty

path = pathlib.Path(__file__).resolve().parents[4] / 'scripts/lab/dect_pc.py'
sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location('dect_pc', path)
pc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pc)
lib = ctypes.CDLL(sys.argv[1])
lib.board_open.restype, lib.tower_host_down.restype = ctypes.c_char_p, ctypes.c_size_t
lib.board_open.argtypes, lib.tower_host_up.argtypes = [ctypes.c_int], [ctypes.c_char_p, ctypes.c_size_t]
ours, server, site = bytes.fromhex('fd010203040500001122334455667788'), bytes.fromhex('fd010203040500001122334411223344'), bytes.fromhex('20010db8' + '00' * 11 + '01')


def packet(size, sender=ours, to=site): return b'\x60\0\0\0' + (size - 40).to_bytes(2, 'big') + b'\x3b\x40' + sender + to + bytes(i * 7 & 255 for i in range(size - 40))


def port():
    """The two ends of a new USB port, and our script on it."""
    board, slave = pty.openpty()
    tty.setraw(slave), os.set_blocking(board, False)
    system, interface = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    system.settimeout(3), interface.setblocking(False)
    addresses = []
    script = pc.Board(os.ttyname(slave), os.dup(interface.fileno()), lambda *both: addresses.append(both))
    os.close(slave)
    thread = threading.Thread(target=script.run, daemon=True)
    thread.start()
    return board, system, script, addresses, thread


def ask(wait=3, most=1280):
    """The board asks until a packet comes, as its loop does."""
    to, end = ctypes.create_string_buffer(1280), time.monotonic() + wait
    while time.monotonic() < end:
        size = lib.tower_host_down(None, to, ctypes.c_size_t(most))
        if size: return to.raw[:size]
        time.sleep(0.001)


def until(what, wait=3):
    end = time.monotonic() + wait
    while not what() and time.monotonic() < end: time.sleep(0.01)
    assert what(), 'not in time'


board, system, script, addresses, thread = port()
lib.board_open(board)
system.send(packet(100))
assert ask(1) is None, 'a packet before there is an address'
os.write(board, b'dect: a line of the console\nip6 ' + (ours + server).hex().encode() + b'\n')
until(lambda: addresses)
assert addresses == [(socket.inet_ntop(socket.AF_INET6, ours), socket.inet_ntop(socket.AF_INET6, server))]
assert ask() == packet(100)
for size in 40, 41, 1279, 1280:         # both ways, the least and the most
    system.send(packet(size)), lib.tower_host_up(packet(size, site, ours), size)
    assert ask() == packet(size) and system.recv(2048) == packet(size, site, ours), size
# Not ours, to a group, too long for the board, no IPv6: only the good one behind them arrives.
for bad in packet(60, site), packet(60, ours, b'\xff\x02' + bytes(14)), packet(1281), b'\x45' + bytes(50), b'\x60', b'': system.send(bad)
system.send(packet(50))
assert ask() == packet(50)
# Nothing to send: the board hears within a second that somebody is there.
assert ask(1.5) is None and lib.tower_host_on()
# From the board: half a line, no hex, a packet with a piece missing, one begun and not ended, an address cut short; then a whole one, in two writes.
line = packet(80, site, ours).hex().encode()
for bad in b'ip+' + line[:47] + b'\n', b'ip+zz\n', b'ip+' + line[:48] + b'\nip-' + line[96:] + b'\n', b'ip+' + line[:48] + b'\n', b'ip6 ' + ours.hex().encode() + b'\n', b'ip6 x\n', b'ip?\n', b'\xff\xfe\n', b'\n', b'ip-' + line[:9] + b'\n': os.write(board, bad)
os.write(board, b'ip+' + line[:48] + b'\nip-' + line[48:96] + b'\nip-' + line[96:100])
time.sleep(0.1), os.write(board, line[100:144] + b'\nip-' + line[144:] + b'\n')
assert system.recv(2048) == packet(80, site, ours) and thread.is_alive()
assert len(addresses) == 1 and script.address == ours, 'a broken address was taken'
# 300 packets each way at once.
def flood():
    for i in range(300): system.settimeout(20), system.send(packet(60 + i * 4))
threading.Thread(target=flood, daemon=True).start()
for i in range(300):
    lib.tower_host_up(packet(60 + i * 4, site, ours), 60 + i * 4)
    assert ask() == packet(60 + i * 4) and system.recv(2048) == packet(60 + i * 4, site, ours), i
# The same address again says nothing new, another one does. Then the board goes away.
other = ours[:15] + b'\x99'
for a in ours, other: os.write(board, b'ip6 ' + (a + server).hex().encode() + b'\n')
until(lambda: len(addresses) == 2)
os.close(board)
thread.join(3)
assert not thread.is_alive() and isinstance(script.why, OSError), 'the board is gone'
# The board's loop for `net` and `wire`: a packet waits, then the link goes, or it is another device's: it is dropped, and a key ends the loop.
lib.board_serve.argtypes, lib.board_link.argtypes = [ctypes.c_bool], [ctypes.c_bool, ctypes.c_uint32]
first, second = 0x55667788, 0x55667799
for fixed in True, False:
    board, far = pty.openpty()
    tty.setraw(far), os.set_blocking(board, False)
    lib.board_open(board), lib.board_link(True, first)
    loop = threading.Thread(target=lib.board_serve, args=(fixed,), daemon=True)
    loop.start()
    one = packet(60, site, ours)                                             # for the first device
    def give(): os.write(far, len(one).to_bytes(2, 'big') + one), until(lib.board_waits)
    give()
    assert lib.board_take() == ours[15], 'the packet for the device that is linked'
    give(), lib.board_link(True, second)
    until(lambda: not lib.board_waits())
    lib.board_link(True, first), give(), lib.board_link(False, first)
    until(lambda: not lib.board_waits())
    os.write(far, b'q'), loop.join(3)
    assert not loop.is_alive(), 'no key is read'
    os.close(far), os.close(board)
# A system without resolvectl; a key while a packet is on its way, in small pieces.
def missing(*command, **more): raise FileNotFoundError(command[0][0])
call, pc.call, run, pc.subprocess.run = pc.call, lambda *command, **more: None, pc.subprocess.run, missing
pc.online('fd00::1', 'fd00::2', False)
pc.call, pc.subprocess.run = call, run
board, system, script, addresses, thread = port()
write = os.write
pc.os.write = lambda fd, data: (time.sleep(0.001), write(fd, data[:50]))[1]
sender = threading.Thread(target=script.write, args=(packet(1000),), daemon=True)
sender.start(), time.sleep(0.005), script.write(b'q'), sender.join()
pc.os.write = write
came, end = b'', time.monotonic() + 3
while len(came) < 1001 and time.monotonic() < end:
    if select.select([board], [], [], 0.1)[0]: came += os.read(board, 2000)
assert came in (packet(1000) + b'q', b'q' + packet(1000)), 'a key inside a packet'
# Its start: what runs is ended first; a board that does not read is no reason to wait for ever.
board, system, script, addresses, thread = port()
typed = b''
threading.Thread(target=script.start, args=('17 1667 60',), daemon=True).start()
end = time.monotonic() + 3
while b'60\r' not in typed and time.monotonic() < end:
    if select.select([board], [], [], 0.1)[0]: typed += os.read(board, 100)
assert typed == b'q\x03\rwire 17 1667 60\r', typed
began = time.monotonic()
try: script.write(bytes(1 << 20)), sys.exit('FAIL: a megabyte that nobody read')
except OSError: assert 4 < time.monotonic() - began < 8
args = pc.options(['/dev/x', '--wire', '17 1667 60', '--netns', '--', 'curl', '-6', '--test'])
assert args.netns and not args.test and (args.port, args.wire, args.program) == ('/dev/x', '17 1667 60', ['curl', '-6', '--test'])
print('dect_pc.py: PASS')
