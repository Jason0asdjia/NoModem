# SPDX-License-Identifier: AGPL-3.0-or-later
"""read(path, [(up, block of 21 bytes)]): tshark's text tree of each RACH or FACH block, through its own MAC, RLC, RRC and NAS readers. A block is put into a
frame of TS 25.435 for that (header and both checksums made here; tshark says "correct"). tshark puts the pieces of messages together itself."""
import re, struct, subprocess
def crc(data, skip, poly, n):
    r = 0
    for i in range(skip, 8 * len(data)):
        top = r >> n - 1 & 1; r = r << 1 & (1 << n) - 1
        if top ^ (data[i // 8] >> 7 - i % 8 & 1): r ^= poly
    return r
def frame(up, block, count):
    head = bytes([0, count & 255, 0, 0] if up else [0, count & 255, 1, 10]); head = bytes([crc(head, 7, 0x45, 7) << 1]) + head[1:]
    body = block + (b'\0' if up else b'')
    return head + body + crc(body, 0, 0x8005, 16).to_bytes(2, 'big')
def read(path, blocks, options=()):
    with open(path, 'wb') as f:
        f.write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 101))
        for i, (up, b) in enumerate(blocks):
            p = frame(up, b, i); udp = struct.pack('>HHHH', 40000 + up, 40009, 8 + len(p), 0) + p
            ip = struct.pack('>BBHHHBBH', 0x45, 0, 20 + len(udp), i & 0xffff, 0, 64, 17, 0) + (bytes([127, 0, 0, 1, 127, 0, 0, 2]) if up else bytes([127, 0, 0, 2, 127, 0, 0, 1]))
            s = sum(struct.unpack('>10H', ip)); s = (s & 0xffff) + (s >> 16); s = ~((s & 0xffff) + (s >> 16)) & 0xffff
            p = ip[:10] + s.to_bytes(2, 'big') + ip[12:] + udp
            f.write(struct.pack('<IIII', i // 100, i % 100 * 10000, len(p), len(p)) + p)
    run = subprocess.run(['tshark', '-r', path, '-V', '-2', '--enable-heuristic', 'fp_udp', *options], capture_output=True, text=True, check=True)
    trees = [t.split('User Datagram Protocol', 1)[1].split('\n') for t in re.split(r'^Frame \d+:.*$', run.stdout, flags=re.M)[1:]]
    assert len(trees) == len(blocks), (len(trees), len(blocks), run.stderr)
    for t in trees: assert any('Payload CRC Status: Good' in l or 'Payload CRC: ' in l and '[correct]' in l for l in t), '\n'.join(t)
    return trees
