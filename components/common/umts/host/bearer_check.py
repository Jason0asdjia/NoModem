#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""bearer_check.py < what `rrc_test bearers` prints: the packets' bearer message, and how the cell codes and reads each of its channels (dch.c). Does the message tell the phone
the same? Read by tshark. (It once said "as up" for a channel down that was not: the phone could read nothing.)"""
import re, struct, subprocess, sys
lines = sys.stdin.read().split('\n')
p = bytes.fromhex(lines[0])
open('bearer.pcap', 'wb').write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 147) + struct.pack('<IIII', 0, 0, len(p), len(p)) + p)
text = subprocess.run(['tshark', '-r', 'bearer.pcap', '-V', '-o', 'uat:user_dlts:"User 0 (DLT=147)","rrc.dl.dcch","0","","0",""'], capture_output=True, text=True, check=True).stdout
told, now = {}, None
for name, value in re.findall(r'^ *([\w-]+): (.*)$', text, re.M):
    if name == 'transportChannelIdentity': now = told.setdefault(('up', int(value)), {})
    elif name == 'dl-transportChannelIdentity': now = told.setdefault(('down', int(value)), {})
    elif name.lower() == 'ul-transportchannelidentity' and now is not None: now.update(told['up', int(value)])       # the same as that one up
    elif now is not None and name == 'tti': now['frames'] = int(re.match(r'tti(\d+)', value)[1]) // 10
    elif now is not None and name == 'rateMatchingAttribute': now['weight'] = int(value)
    elif now is not None and name == 'channelCodingType': now['turbo'] = value.startswith('turbo')
bad = 0
for line in filter(None, lines[1:]):
    way, number, frames, weight, turbo = line.split()
    is_, says = {'frames': int(frames), 'weight': int(weight), 'turbo': turbo == '1'}, told.get((way, int(number)))
    bad |= says != is_
    print(f'  {way:4} channel {number}: {is_}: the phone is told ' + ('the same' if says == is_ else f'SOMETHING ELSE: {says}: FAIL'))
sys.exit(bad or len(lines) < 4)
