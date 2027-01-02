#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh: the tests of 3G's layers above the radio on a PC, plain C under ASan/UBSan. Outside judge: tshark (every block of the recorded sign-ins: MAC,
# RLC, RRC, NAS; one run ciphered, opened by a listener of its own in session_check.py). Exit nonzero on any failure.
set -eu
here=$(cd "$(dirname "$0")" && pwd); umts=$here/..; repo=$(cd "$here/../../../.." && pwd); c=$repo/components
uicc=$repo/third_party/onomondo-uicc; ss=$uicc/src/softsim; out=${OUT:-$here/build}; mkdir -p "$out"; cd "$out"
export PYTHONDONTWRITEBYTECODE=1 WIRESHARK_EXTCAP_DIR=/nonexistent	# the last: tshark must not look for phones on USB
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -fno-strict-aliasing -D_GNU_SOURCE -DCONFIG_USE_SYSTEM_HEAP
 -I$umts/include -I$c/common/sms/include -I$c/common/lte_phy -I$c/common/lte_sec/include -I$c/modem/lte_ue -I$c/tower/core -I$uicc/include -I$ss"
san="-fsanitize=address,undefined -fno-sanitize-recover=all"
all="$umts/dch.c $umts/wcdma.c $umts/umts_rrc.c $umts/umts_link.c $umts/umts_sec.c $umts/umts_nas.c $umts/umts_core.c $umts/umts_ue.c $c/common/sms/sms.c $c/common/lte_sec/s3_lte_sec.c $ss/crypto/aes-internal.c
 $ss/crypto/aes-internal-enc.c $c/tower/core/tower_attach.c $c/tower/core/tower_core.c $c/tower/core/tower_dl.c $c/modem/lte_ue/s3_softsim.c $c/modem/lte_ue/s3_lte_dl.c
 $uicc/utils/ss_profile.c $ss/milenage/milenage.c $ss/milenage/milenage_usim.c"
rc=0; step() { echo; echo "=== $1"; shift; "$@" || { echo "FAILED"; rc=1; }; }
# shellcheck disable=SC2086
{
cc $flags $san "$here/sec_test.c" -o sec_test
for turns in 1 0; do cc $flags $san -DUMTS_TURNS=$turns "$here/rrc_test.c" "$umts/umts_rrc.c" "$umts/dch.c" "$umts/wcdma.c" -o rrc_test$turns; done
cc $flags $san "$here/link_test.c" "$umts/umts_link.c" "$umts/umts_rrc.c" "$umts/umts_sec.c" "$umts/dch.c" "$umts/wcdma.c" -o link_test
cc $flags $san "$here/sign_in_test.c" $all -o sign_in_test
cc $flags -shared -fPIC "$umts/umts_sec.c" -o umts_sec.so
}
step "cipher and integrity: published vectors" ./sec_test
step "RRC, a cell on one board" ./rrc_test1; step "RRC, on two" ./rrc_test0
if command -v tshark > /dev/null; then for turns in 1 0; do ./rrc_test$turns bearers | python3 "$here/bearer_check.py" || rc=1; done; fi
step "layer 2" ./link_test
step "phones and cell" ./sign_in_test
if command -v tshark > /dev/null; then step "the recorded sign-ins, read by tshark" python3 "$here/session_check.py" .
else echo "NOTE: no tshark, no outside judge for the messages"; fi
echo; [ $rc = 0 ] && echo "UMTS TESTS PASS" || echo "UMTS TESTS FAILED"
exit $rc
