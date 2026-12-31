# SPDX-License-Identifier: AGPL-3.0-or-later
# The cell's messages read by pycrate's ASN.1 of TS 36.331: messages.py < what air printed. Every message must be written again to the same bits.
import sys
from pycrate_asn1dir.RRCLTE import NBIOT_RRC_Definitions as rrc

for line in sys.stdin:
    word = line.split()
    if not word or word[0] not in ('mib', 'sib1', 'sib2'):
        continue
    kind = rrc.BCCH_BCH_Message_NB if word[0] == 'mib' else rrc.BCCH_DL_SCH_Message_NB
    raw, bits = bytes.fromhex(word[2]), int(word[1])
    kind.from_uper(raw)
    again = kind.to_uper()
    whole = int.from_bytes(raw, 'big') >> (8 * len(raw) - bits)
    assert int.from_bytes(again, 'big') >> (8 * len(again) - bits) == whole and 0 <= 8 * len(again) - bits < 8, word[0] + ': other bits'
    print(kind.to_asn1())
