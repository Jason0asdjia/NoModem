#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""session_check.py <work dir>: tshark reads the recorded sign-ins block by block (MAC, RLC, its own reassembly, RRC, NAS). Prints and checks the
messages in order; tshark cannot check the MACs of the integrity protection (it has no such function for 3G), so those rest on our own test."""
import ctypes, os, re, sys
sys.dont_write_bytecode = True
from fp import read
work = sys.argv[1]
f8 = ctypes.CDLL(os.path.join(work, 'umts_sec.so')).umts_f8
WANT = {
 'good': ['LI value: 124 (The first data octet in this RLC PDU is the first octet of an RLC SDU)', 'rrcConnectionRequest', 'rrcConnectionSetup', 'rrcConnectionSetupComplete', 'initialDirectTransfer', 'Location Updating Request', 'Attach Request', 'Authentication Request',
          'Authentication and Ciphering Req', 'Authentication Response', 'Authentication and Ciphering Resp', 'securityModeCommand', 'securityModeComplete', 'Location Updating Accept',
          'TMSI Reallocation Complete', 'Attach Accept', 'Attach Complete', 'rrcConnectionRelease', 'rrcConnectionReleaseComplete', 'Service Request', 'Activate PDP Context Request',
          'radioBearerSetup', 'radioBearerSetupComplete', 'Activate PDP Context Accept', 'Detach Request'],
 'wrong_key': ['Authentication Failure', 'Authentication and Ciphering Failure', 'Identity Request', 'Identity Response', 'Authentication Reject', 'Authentication and Ciphering Rej'],
 'stranger': ['Identity Request', 'Location Updating Reject', 'Attach Reject', 'PLMN not allowed'],
 'resync': ['Synch failure', 'Attach Accept'], 'elsewhere': ['Identity Response', 'Service Reject', 'Implicitly detached'],
 'losses': ['Attach Complete', 'SUFI (List)', 'Duplicate of'],
 'texts': ['CM Service Request', 'CP-DATA', 'CP-ACK', 'Paging Response', 'pagingType2', 'signallingConnectionRelease', 'Hello cell', 'Hello phone', 'RP-ACK'],
 'call': ['CM Service Request', 'Setup', 'Call Proceeding', 'Alerting', 'Connect', 'Disconnect', 'Release Complete', 'Paging Response', 'Call Confirmed', 'No circuit/channel available', 'CM Service Reject'],
 'update': ['cellUpdate', 'cellUpdateConfirm', 'utranMobilityInformationConfirm'],
}
BAD = re.compile(r'malformed|dissector bug|extraneous|not decoded|unknown|\(error|value too|past end|unexpected', re.I)
FINE = re.compile(r'Mobile (Country|Network) Code|unknown ip|\[Severity|Operator|Type of number', re.I)
def messages(tree):
    out = []
    for l in tree:
        m = re.search(r'^\s+message: (\w+) \(', l) or re.search(r'Message Type: (.*?)(?: \(0x|$)', l)
        if m: out.append(m.group(1).strip())
    return out
def connections(rows):
    """One part a connection: tshark takes all blocks of a file for one phone's, and puts unacknowledged blocks together only from number 0 on. So in each
    part the common channel's numbers are shifted to begin at 0; nothing else is touched."""
    parts, dedicated, shift = [[]], False, None
    for d, b in rows:
        common = b[0] >> 6 == 0 if d == 'up' else b[0] == 0x40
        if d == 'up' and common and b[0] >> 3 & 3 == 1 and dedicated: parts.append([]); dedicated = False; shift = None      # rrcConnectionRequest
        dedicated |= not common
        if d == 'down' and common:
            if shift is None: shift = b[1] >> 1
            b = b[:1] + bytes([((b[1] >> 1) - shift & 127) << 1 | b[1] & 1]) + b[2:]
        parts[-1].append((d, b))
    return parts
WANT['cipher'] = WANT['good']
def decipher(part, changes, start):
    """The blocks as somebody with the keys hears them. changes: (key, side, {direction: {bearer: number}}) in order; start: bearer 5's. Written from
    25.331 and 25.322 alone, without a look at umts_link.c's way: COUNT-C = upper part, then the number of 7 or 12 bits; header of 1 or 2 bytes left out."""
    out, state = [], {}
    for d, b in part:
        out.append((d, b))
        if b[0] >> 6 != (1 if d == 'up' else 3): continue           # the common channel
        head = 3 if b[0] >> 4 & 3 == 1 else 5; rb = (b[head - 1] & 15) + 1; p = bytearray(b[head:])
        if rb > 1 and not p[0] & 0x80: continue                     # status, reset
        width, skip, sn = (12, 2, (p[0] & 127) << 5 | p[1] >> 3) if rb > 1 else (7, 1, p[0] >> 1)
        s = state.setdefault((d, rb), dict(at=-1, used=0, key=None, base=0, old={}))      # at: the last number, counted on without wrapping
        n = s['at'] + 1 + ((sn - s['at'] - 1) & (1 << width) - 1)
        if n - s['at'] > 1 << width - 1: n -= 1 << width            # a repeat
        else:
            s['at'] = n
            for k in range(s['used'], len(changes)):                # reached the next change?
                key, side, lists = changes[k]
                at = lists.get(d, {}).get(rb)
                if at is None: s['used'] += k == s['used']; continue
                if sn != at: break
                s.update(used=k + 1, key=key, base=n >> width)
            if rb == 5 and n == 0 and start is not None: s.update(key=[c for c in changes if c[1] == 1][-1][0], base=-start, used=len(changes))
            s['old'][n] = s['key'], (n >> width) - s['base']
        key, upper = s['old'][n]
        if key:
            data = (ctypes.c_uint8 * (len(p) - skip))(*p[skip:])
            f8(key, ctypes.c_uint32(upper << width | sn), rb - 1, ctypes.c_bool(d == 'down'), data, ctypes.c_size_t(8 * len(data)))
            out[-1] = d, b[:head] + bytes(p[:skip]) + bytes(data)
    return out
def listen(path, part, keys):
    """Hears as far as it can, learns the next change from tshark's reading of the security command and its answer, and hears again."""
    changes, start = [], None
    while True:
        rows = decipher(part, changes, start); trees = read(path, [(d == 'up', b) for d, b in rows], ('-o', 'rlc.ignore_rrc_cipher_indication:TRUE'))     # they are open now
        found, begin = [], None
        for (d, b), t in zip(rows, trees):
            if 'securityModeCommand' in messages(t): found.append([keys[len(found)], int(any('cn-DomainIdentity: ps-domain' in l for l in t)), {}])
            if 'securityModeCommand' in messages(t) or 'securityModeComplete' in messages(t):
                text = '\n'.join(t); found[-1][2][d] = {int(rb): int(sn) for rb, sn in re.findall(r'rb-Identity: (\d+)\n\s+rlc-SequenceNumber: (\d+)', text)}
            if 'radioBearerSetupComplete' in messages(t): begin = int(re.search(r'start-Value: .*decimal value (\d+)', '\n'.join(t)).group(1))
        if (found, begin) == (changes, start): return rows, trees, len(found)
        changes, start = found, begin
for run, want in WANT.items():
    rows = []; trees = []
    lines = [(l.split()[0], bytes.fromhex(l.split()[1])) for l in open(os.path.join(work, 'run_%s.txt' % run))]
    keys = [b for d, b in lines if d == 'key']
    for i, part in enumerate(connections([l for l in lines if l[0] != 'key'])):
        path = os.path.join(work, 'run_%s_%d.pcap' % (run, i))
        if run == 'cipher': part, more, n = listen(path, part, keys); keys = keys[n:]
        else: more = read(path, [(d == 'up', b) for d, b in part])
        trees += more; rows += [(d, b.hex()) for d, b in part]
    if run == 'cipher':                                             # the ping of 84 bytes on bearer 5: in the open for the listener, not on the way
        head = bytes.fromhex('45000054'); heard, sent = ([d for d, b in l if b[2:3] and b[2] & 15 == 4 and b[5:9] == head] for l in ([(d, bytes.fromhex(h)) for d, h in rows], lines))
        assert set(heard) == {'up', 'down'} and not sent, (heard, sent)
    assert not keys, 'keys of which no command was heard'
    text = []; bad = []
    with open(os.path.join(work, 'run_%s.tshark' % run), 'w') as f, open(os.path.join(work, 'run_%s.flow' % run), 'w') as flow:
        for (d, h), t in zip(rows, trees):
            f.write('== %s %s\n%s\n' % (d, h, '\n'.join(t))); text += t
            bad += ['%s %s: %s' % (d, h, l) for l in t if BAD.search(l) and not FINE.search(l) and not (run == 'update' and 'Did not perform reassembly' in l)]      # bearer 1 goes on from its number, for another name of the phone
            assert any(l.startswith('MAC (') for l in t) and any(l.startswith('Radio Link Control') or 'C/T: 0x04' in l for l in t), (d, h, t)      # bearer 5: a channel for circuits in tshark's fixed table
            for m in messages(t): flow.write('%-5s%s\n' % (d, m))
    whole = '\n'.join(text)
    lacking = [w for w in want if not re.search(r'\b' + re.escape(w), whole)]
    print('  %-10s %4d blocks, %3d messages: %s' % (run, len(rows), sum(len(messages(t)) for t in trees), 'as expected' if not bad and not lacking else 'FAIL'))
    for b in sorted(set(x.split(': ', 1)[1] for x in bad))[:12]: print('     complaint: ' + b.strip()[:200])
    if lacking: print('     lacking: %s' % lacking)
    globals()['rc'] = globals().get('rc', 0) or bool(bad or lacking)
sys.exit(rc)
