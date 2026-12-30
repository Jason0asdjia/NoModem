#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Text messages (sms_test.c) under ASan/UBSan; with tshark every message is read by it, too: no malformed one.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${OUT:-$here/build}
mkdir -p "$out"
${CC:-cc} -std=gnu17 -g -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=all -I"$here/../include" "$here/sms_test.c" "$here/../sms.c" -o "$out/sms_test"
"$out/sms_test" "$out/sms.txt"
command -v tshark > /dev/null || { echo "no tshark: its check left out"; exit 0; }
text2pcap -q -l 147 "$out/sms.txt" "$out/sms.pcap" 2> /dev/null
tshark -r "$out/sms.pcap" -o 'uat:user_dlts:"User 0 (DLT=147)","gsm_a_dtap","0","","0",""' -V > "$out/sms.dis" 2> /dev/null
[ "$(grep -c '^\[Malformed' "$out/sms.dis")" = 1 ]	# the one cut short on purpose
for want in "$(printf '\303\237\303\211 !"#')" 'Message parts: 3' 'Memory capacity exceeded (22)' 'RP-SMMA (MS to Network)' 'RP-ACK (MS to Network)' 'Short Message fragments (402 bytes)'; do
	grep -qF -- "$want" "$out/sms.dis" || { echo "tshark: '$want' missing"; exit 1; }
done
echo "tshark reads every message the same"
