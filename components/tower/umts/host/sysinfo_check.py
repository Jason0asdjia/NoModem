#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""sysinfo_check.py < the 16 BCH blocks that `chain bch` prints: puts the system information together (25.331 10.2.48) and lets tshark read each block type."""
import re, struct, subprocess, sys
WANT = {'mib': ['sibSb-ReferenceList: 5 items', 'Digit: 1'], 'sib1': ['cn-DomainSysInfoList: 2 items'], 'sib3': ['cellBarred: notBarred', 'accessClassBarredList: 16 items'],
        'sib5': ['prach-SystemInformationList: 1 item', 'channelisationCode256: 3', 'primaryCPICH-TX-Power: %d' % (int(sys.argv[1]) + (0 - 20) / 4)], 'sib7': ['expirationTimeFactor: 8'], 'sib11': ['primaryScramblingCode: 173']}
BAD = re.compile(r'malformed|dissector bug|exception|out of range|extraneous|not decoded', re.I)
got = {}
for sfn, line in enumerate(sys.stdin):
    bits, at = bin(int(line, 16))[2:].zfill(248), 0
    def get(n):
        global at
        at += n
        return int(bits[at - n:at], 2)
    assert get(11) == sfn, 'sfn-Prime'
    form = get(4)
    if form == 0: continue                                          # nothing
    if form == 7: assert get(4) == 0                                # a list of one whole block
    kind = get(5)
    if form in (1, 2, 3, 10): part = get(4)                         # segments: the first with their number, the others with theirs
    if form == 1: got[kind], segments, ahead = '', part + 1, 1
    size = get(8) + 1 if form in (3, 7) else 226 if form == 9 else 222
    if form in (2, 3, 10): assert part + 1 == ahead, 'a segment out of order'; ahead += 1
    got[kind] = (got[kind] if form in (1, 2, 3, 10) else '') + bits[at:at + size]
    if form in (3, 10): assert ahead == segments, 'segments missing'
bad = 0
assert sorted(got) == [0, 1, 3, 5, 7, 11], got.keys()
for kind, data in got.items():
    name = 'sib%d' % kind if kind else 'mib'
    p = int(data.ljust(-len(data) % 8 + len(data), '0'), 2).to_bytes((len(data) + 7) // 8, 'big')
    open(name + '.pcap', 'wb').write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 147) + struct.pack('<IIII', 0, 0, len(p), len(p)) + p)
    text = subprocess.run(['tshark', '-r', name + '.pcap', '-V', '-o', 'uat:user_dlts:"User 0 (DLT=147)","rrc.si.%s","0","","0",""' % name], capture_output=True, text=True, check=True).stdout
    lacking = [w for w in WANT[name] if w not in text]
    if kind == 3 and [i for i, v in enumerate(re.findall(r'AccessClassBarred: (\w+)', text)) if v == 'barred'] != [10]: lacking.append('class 10, emergency calls, and no other barred')
    print('  %-5s %3d bits: %s' % (name, len(data), 'FAIL %s' % (lacking or BAD.findall(text)) if lacking or BAD.search(text) else 'as expected'))
    bad |= bool(lacking or BAD.search(text))
sys.exit(bad)
