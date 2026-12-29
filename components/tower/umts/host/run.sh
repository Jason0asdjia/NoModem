#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh [runs a case (3)]: the 3G cell on a PC. The layers' glue and timetable without a radio (chain.c); then the boards' apps as they are, each a
# process of its own, over a made-up cable (board.c): our phone signs in to the cell, two phones at once, the hearing board, the heat. gcc with -m32.
set -eu
here=$(cd "$(dirname "$0")" && pwd); cell=$here/..; repo=$(cd "$here/../../../.." && pwd); c=$repo/components; umts=$c/common/umts; ue=$c/modem/umts_ue
uicc=$repo/third_party/onomondo-uicc; ss=$uicc/src/softsim; out=${OUT:-$here/build}; mkdir -p "$out/inc/freertos" "$out/inc/driver" "$out/inc/soc"; cd "$out"
for f in sdr_os esp_heap_caps esp_phy_init esp_random esp_system esp_timer driver/temperature_sensor soc/rtc freertos/FreeRTOS freertos/task; do echo '#include "board.h"' > inc/$f.h; done
: > inc/sdkconfig.h; : > inc/esp_attr.h
python3 "$cell/gen_dl20.py" dl.S; python3 "$umts/gen_k9.py" .; python3 "$cell/gen_code.py" code.c
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -fno-strict-aliasing -D_GNU_SOURCE -DCONFIG_USE_SYSTEM_HEAP -Iinc -I$here -I$cell -I$umts/include -I$ue
 -I$c/common/sms/include -I$c/common/esp_sdr/include -I$c/common/board_xtal/include -I$c/common/lte_phy -I$c/common/lte_sec/include -I$c/modem/lte_ue -I$c/tower/core -I$c/tower/enb/pie/host -I$uicc/include -I$ss"
host="-DTOWER_HOST=1 -DUMTS_PDUS=256 -DUMTS_RX_PDUS=128 -DS3_LTE_RLC_SDU_BYTES="; one=578; two="1202 -DUMTS_BODY=82"	# as in the firmware: one board, two
layers="$umts/dch.c $umts/umts_rrc.c $umts/umts_link.c $umts/umts_nas.c $umts/umts_sec.c $umts/wcdma.c $c/common/sms/sms.c $c/common/lte_sec/s3_lte_sec.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $c/modem/lte_ue/s3_softsim.c $uicc/utils/ss_profile.c $c/modem/lte_ue/s3_lte_dl.c"
core="$umts/umts_core.c $cell/umts_cell.c $cell/wcdma_dl.c $cell/wcdma_sysinfo.c $c/tower/core/tower_attach.c $c/tower/core/tower_core.c $c/tower/core/tower_dl.c $c/tower/core/tower_host.c"
ear="$cell/ear_prach.c $cell/ear_rach.c $cell/ear_rec.c"; pie="-DPIE_S=\"dl.S\" $here/pie.c $c/tower/enb/pie/host/pie_emu.c"
# shellcheck disable=SC2086
{
for turns in 1 0; do cc $flags $host$([ $turns = 1 ] && echo $one || echo $two) -DUMTS_TURNS=$turns -fsanitize=address,undefined -fno-sanitize-recover=all "$here/chain.c" $core $umts/umts_ue.c $layers -lm -o chain$turns; done
board="$flags -m32 -msse2 -mfpmath=sse $here/board.c"
cc $board $host$one -DUMTS_TURNS=1 -DCONFIG_UMTS_CELL_ALLOW_TX=1 "$repo/apps/umts_cell/main/cell.c" code.c $core $ear $layers $pie -lm -o cell
for v in c pie; do cc $flags -m32 $([ $v = c ] || echo -DESP_PLATFORM -DIRAM_ATTR= -DDRAM_ATTR= -I.) "$here/viterbi_test.c" "$umts/wcdma.c" "$c/tower/enb/pie/host/pie_emu.c" -lm -o viterbi_$v; done
cc $flags "$here/code_test.c" code.c "$cell/ear_prach.c" "$umts/wcdma.c" -lm -o code_test
cc $board -DUMTS_TURNS=0 "$here/gen.c" "$cell/wcdma_dl.c" "$cell/wcdma_sysinfo.c" "$ue/umts_tx.c" "$umts/wcdma.c" $pie -lm -o gen
cc ${board% *} -DUMTS_TURNS=0 "$here/down.c" "$cell/wcdma_dl.c" "$cell/wcdma_sysinfo.c" "$umts/dch.c" "$umts/wcdma.c" $pie -lm -o down
cc $board "$repo/apps/umts_cell/main/ear.c" $ear "$cell/ear_sync.c" "$cell/ear_dch.c" "$umts/dch.c" "$umts/wcdma_rx.c" "$umts/wcdma.c" -lm -o ear
cc $board -DCONFIG_UMTS_PHONE_ALLOW_TX=1 "$repo/apps/umts_phone/main/app_main.c" "$ue/umts_tx.c" "$ue/umts_fire.c" "$umts/wcdma_rx.c" "$umts/umts_ue.c" $layers -lm -o phone
}
rc=0; fail() { echo "  FAIL: $1"; rc=1; }
for turns in 1 0; do
	./chain$turns "${1:-3}" || rc=1
	if command -v tshark > /dev/null; then echo "=== the system information, read by tshark"; ./chain$turns bch | python3 "$here/sysinfo_check.py" || rc=1; fi
done
echo "=== the decoder's vector code against plain C"
./viterbi_c > viterbi_c.log; ./viterbi_pie > viterbi_pie.log; echo "  $(grep -c good viterbi_c.log) of $(grep -c rate viterbi_c.log) blocks good"
cmp viterbi_c.log viterbi_pie.log || fail "not the same"
echo "=== the packets' dedicated channel down, read by down.py"
./down 14 words > down.txt && python3 "$here/down.py" words < down.txt || fail "the packets' channel down"
./code_test || fail "the random access code of gen_code.py is not that of ear_code_init()"
both() { rm -f cable; name=$1; shift; "$@" > "$name.log" 2>&1 & other; wait; }	# two boards on one cable: "$@", and other()
last() { grep "$1" "$2" | tail -1 | sed 's/^/  /'; }
card="999700000000001 465b5ce8b199b49faa5f0a2ee238a6bc cd63cb71954a9f4e48a5994e37a02baf"	# made up: keys of TS 35.208 test set 1
export RUN_S

echo "=== our phone on our cell, crystals 2 ppm apart: sign-in, data session, pings"
RUN_S=11; other() { PPM=2 ./phone cable 1 "200:a 10 3" > phone.log 2>&1; }
both cell ./cell cable 0 "60:s 100 5 0 0 $card"
last SIGNED phone.log; last PING phone.log; last silences cell.log
grep -q 'PING 2 ANSWERED' phone.log && ! grep 'silences' cell.log | tail -1 | grep -vq ' 0 bad' || fail "see cell.log, phone.log"

echo "=== a shop phone and ours at once, the shop phone 14 dB stronger: both read"
RUN_S=6; other() { PPM=0.3 PAIR=14 ./gen cable 1 > pair.log 2>&1; }
both cell2 ./cell cable 0 "60:s 100 5 0 0"
last silences cell2.log; grep silences cell2.log | grep -q "messages 2[0-9] good.* 0 bad, our own beside another's \(2[0-9]\) of \1" || fail "see cell2.log"

echo "=== what must be refused; the heat; a key"
RUN_S=9; other() { ./phone cable 1 > /dev/null 2>&1; }
both hot env HOT=2000 ./cell cable 0 "60:s 100 9 0 0" "200:s 100 5 0 0 123450000000001 ${card#* }" "400:s 100 5 0 0 $card"
[ "$(grep -c REFUSED hot.log)" = 2 ] && grep -q 'after 4 s.*TOO HOT' hot.log || fail "see hot.log"
both key ./cell cable 0 "60:s 100 5 1 0" "3000:x"; grep -q 'after 2 s.*stopped by a key' key.log || fail "see key.log"

echo "=== the hearing board: messages, then a dedicated channel: a call's with speech and signalling; packets' with signalling"
RUN_S=7
for key in S D; do
other() { PPM=-6 NOISE=25 ./ear cable 2 "3050:$key" > ear$key.log 2>&1; }
[ $key = S ] || export PACKETS=1
both gen$key ./gen cable 3
python3 - $key <<'P' || fail "see gen$key.log, ear$key.log"
import sys
def lines(name): return [l.split()[1:3] for l in open(name) if l.split()[1] in 'rhud' and (l.split()[1] != 'h' or int(l.split()[2][:2], 16) & 4)]   # (not the frames marked as bad)
sent, heard = lines(f'gen{sys.argv[1]}.log'), lines(f'ear{sys.argv[1]}.log')
for kind, lost in ('r', 3), ('h', 2), ('d', 8), ('u', 1):
    s, h = ([x for k, x in l if k == kind] for l in (sent, heard))
    print('  %s: %d sent, %d heard' % (kind, len(s), len(h)))
    if [x for x in h if x not in s] or len(h) < len(s) - lost: sys.exit(1)
P
done
rm -f cable; echo; [ $rc = 0 ] && echo "UMTS CELL TESTS PASS" || echo "UMTS CELL TESTS FAILED"
exit $rc
