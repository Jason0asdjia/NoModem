#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh [runs a case (3)]: the 3G cell and phone on a PC. The layers' glue and timetable without a radio (chain.c); how the phone reads our cell and one
# unlike it (phone_test); then the boards' apps as they are, each a process of its own, over a made-up cable (board.c): the phone on the cell on one board, on
# two, and on one with other settings (other_cell.py); two phones at once, the hearing board. gcc with -m32.
set -eu
here=$(cd "$(dirname "$0")" && pwd); cell=$here/..; repo=$(cd "$here/../../../.." && pwd); c=$repo/components; umts=$c/common/umts; ue=$c/modem/umts_ue
uicc=$repo/third_party/onomondo-uicc; ss=$uicc/src/softsim; out=${OUT:-$here/build}; mkdir -p "$out/inc/freertos" "$out/inc/soc"; cd "$out"
for f in sdr_os esp_heap_caps esp_phy_init esp_random esp_system esp_timer soc/rtc freertos/FreeRTOS freertos/task freertos/queue freertos/semphr; do echo '#include "board.h"' > inc/$f.h; done
: > inc/sdkconfig.h; : > inc/esp_attr.h
# of the 4G phone's own header the 3G phone needs this alone
echo '#include "lte_ue.h"
#include "s3_lte_nas.h"
struct lte_ue { struct lte_ue_config config; uint8_t state; bool busy; struct lte_ue_status status; };' > inc/lte_ue_priv.h
python3 "$cell/gen_dl20.py" dl.S; python3 "$umts/gen_k9.py" .; python3 "$cell/gen_code.py" code.c
flags="-O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-pointer-sign -fno-strict-aliasing -D_GNU_SOURCE -DCONFIG_USE_SYSTEM_HEAP -Iinc -I$here -I$cell -I$umts/include -I$ue -I$ue/include
 -I$c/common/sms/include -I$c/common/esp_sdr/include -I$c/common/board_xtal/include -I$c/common/lte_phy -I$c/common/lte_sec/include -I$c/modem/lte_ue -I$c/modem/lte_ue/include -I$c/common/lte_phy/include -I$c/tower/core -I$c/tower/enb/pie/host -I$uicc/include -I$ss"
host="-DTOWER_HOST=1 -DS3_LTE_RLC_SDU_BYTES="; one="578 -DUMTS_PDUS=160 -DUMTS_RX_PDUS=192"; two="1202 -DUMTS_BODY=82 -DUMTS_PDUS=256 -DUMTS_RX_PDUS=256"	# as in the firmware: one board, two
layers="$umts/dch.c $umts/umts_rrc.c $umts/umts_link.c $umts/umts_nas.c $umts/umts_sec.c $umts/wcdma.c $c/common/sms/sms.c $c/common/lte_sec/s3_lte_sec.c $ss/crypto/aes-internal.c $ss/crypto/aes-internal-enc.c
 $ss/milenage/milenage.c $ss/milenage/milenage_usim.c $c/modem/lte_ue/s3_softsim.c $uicc/utils/ss_profile.c $c/modem/lte_ue/s3_lte_dl.c"
core="$umts/umts_core.c $cell/umts_cell.c $cell/wcdma_dl.c $cell/wcdma_sysinfo.c $c/tower/core/tower_attach.c $c/tower/core/tower_core.c $c/tower/core/tower_dl.c $c/tower/core/tower_host.c"
ear="$cell/ear_prach.c $cell/ear_rach.c $cell/ear_rec.c"; pie="-DPIE_S=\"dl.S\" $here/pie.c $c/tower/enb/pie/host/pie_emu.c"
# shellcheck disable=SC2086
{
for turns in 1 0; do cc $flags $host$([ $turns = 1 ] && echo $one || echo $two) -DUMTS_TURNS=$turns -fsanitize=address,undefined -fno-sanitize-recover=all "$here/chain.c" $core $umts/umts_ue.c $layers -lm -o chain$turns; done
board="$flags -m32 -msse2 -mfpmath=sse $here/board.c"
for turns in 1 0; do cc $board $host$([ $turns = 1 ] && echo $one || echo $two) -DUMTS_TURNS=$turns -DCONFIG_UMTS_CELL_ALLOW_TX=1 "$repo/apps/umts_cell/main/cell.c" code.c $core $ear $cell/ear_dch.c $layers $pie -lm -o cell$turns; done
cc $board $host$one -DCONFIG_UMTS_CELL_ALLOW_TX=1 -I"$repo/apps/umts_cell/main" "$here/big.c" "$umts/umts_ue.c" code.c $core $ear $cell/ear_dch.c $layers $pie -lm -o big
for v in c pie; do cc $flags -m32 $([ $v = c ] || echo -DESP_PLATFORM -DIRAM_ATTR= -DDRAM_ATTR= -I.) "$here/viterbi_test.c" "$umts/wcdma.c" "$c/tower/enb/pie/host/pie_emu.c" -lm -o viterbi_$v; done
cc $flags "$here/code_test.c" code.c "$cell/ear_prach.c" "$umts/wcdma.c" -lm -o code_test
for turns in 1 0; do cc ${board% *} -DUMTS_TURNS=$turns "$here/down.c" "$cell/wcdma_dl.c" "$cell/wcdma_sysinfo.c" "$umts/dch.c" "$umts/wcdma.c" $pie -lm -o down$turns; done
cc $board -DUMTS_TURNS=0 "$here/gen.c" "$cell/wcdma_dl.c" "$cell/wcdma_sysinfo.c" "$ue/umts_tx.c" "$umts/dch.c" "$umts/wcdma.c" $pie -lm -o gen
cc $board -DUMTS_TURNS=0 "$repo/apps/umts_cell/main/ear.c" $ear "$cell/ear_sync.c" "$cell/ear_dch.c" "$umts/dch.c" "$umts/wcdma_rx.c" "$umts/wcdma.c" -lm -o ear
cc $flags -fsanitize=address,undefined -fno-sanitize-recover=all "$here/phone_test.c" "$ue/umts_si.c" "$ue/umts_fach.c" "$cell/wcdma_sysinfo.c" "$cell/wcdma_dl.c" "$umts/dch.c" "$umts/wcdma.c" -lm -o phone_test
rm -rf other; python3 "$here/other_cell.py" "$repo" other
there() { echo "$*" | sed "s|$umts/|other/components/common/umts/|g; s|$cell/ear|other/components/tower/umts/ear|g; s|$cell/w|other/components/tower/umts/w|g; s|$cell/u|other/components/tower/umts/u|g; s|-I$cell |-Iother/components/tower/umts |g"; }
cc $(there "$board $host$two -DUMTS_TURNS=0 -DCONFIG_UMTS_CELL_ALLOW_TX=1 $core $ear $layers $pie") other/apps/umts_cell/main/cell.c -lm -o cell_other
cc $(there "$board $ear $cell/ear_sync.c $cell/ear_dch.c $umts/dch.c $umts/wcdma_rx.c $umts/wcdma.c") -DUMTS_TURNS=0 other/apps/umts_cell/main/ear.c -lm -o ear_other
cp "$c/modem/lte_ue/lte_ue_text.c" text.c	# a copy: beside it is the real lte_ue_priv.h
cc $board -DCONFIG_LTE_NETIF_ALLOW_TX=1 -DCONFIG_LTE_NETIF_MTU=576 -DCONFIG_LTE_BOARD_XTAL_PPB=1 "$here/phone.c" "$ue"/umts_*.c "$umts/wcdma_rx.c" "$umts/umts_ue.c" text.c $layers -lm -o phone
}
rc=0; fail() { echo "  FAIL: $1"; rc=1; }
for turns in 1 0; do
	./chain$turns "${1:-3}" || rc=1
	if command -v tshark > /dev/null; then echo "=== the system information, read by tshark"; ./chain$turns bch | python3 "$here/sysinfo_check.py" $((40 - 6 * turns)) || rc=1; fi
done
echo "=== how the phone reads a cell"
python3 "$here/phone_test.py" > other.txt && ./phone_test < other.txt || fail "phone_test"
echo "=== the decoder's vector code against plain C"
./viterbi_c > viterbi_c.log; ./viterbi_pie > viterbi_pie.log; echo "  $(grep -c good viterbi_c.log) of $(grep -c rate viterbi_c.log) blocks good"
cmp viterbi_c.log viterbi_pie.log || fail "not the same"
echo "=== the packets' dedicated channel down, read by down.py"
for turns in 1 0; do ./down$turns 14 words > down.txt && python3 "$here/down.py" words $((2 - turns)) < down.txt || fail "the packets' channel down"; done; rm -f words
./code_test || fail "the random access code of gen_code.py is not that of ear_code_init()"
both() { rm -f cable; name=$1; shift; "$@" > "$name.log" 2>&1 & other; wait; }	# two boards on one cable: "$@", and other()
last() { grep "$1" "$2" | tail -1 | sed 's/^/  /'; }
card="999700000000001 fec86ba6eb707ed08905757b1bb44b8f 1006020f0a478bf6b699f15c062e42b3"	# made up: keys of TS 35.208 test set 3
export RUN_S

echo "=== the phone on the cell on one board, crystals 2 ppm apart: sign-in, cipher, pings in blocks of 488 bits, a text each way"
said() { log=$1; shift; for line; do grep -q "$line" "$log" || fail "$log: no '$line'"; done; grep -E "online|ANSWERED|TEXT|back after|bursts sent" "$log" | cut -c1-170 | tail -7 | sed 's/^/  /'; }
RUN_S=24; other() { PPM=2 PAUSE=5000 ./phone cable 1 "200:a 23" "16000:t 15550100 World" > phone1.log 2>&1; }
both cell1 ./cell1 cable 0 "60:s 100 5 0 3 $card" "14000:t 99910001 Hello"
said phone1.log 'ciphered (UEA1)' 'PING 1 ANSWERED' 'TEXT from 15550100: Hello' 'TEXT SENT'
grep -q 'to 15550100: World' cell1.log || fail "the phone's text is not in cell1.log"
grep silences cell1.log | tail -1 | sed 's/.*messages \([0-9]*\) good.*dB), \([0-9]*\) bad.*/\1 \2/' | { read -r good bad; echo "  $good messages read, $bad answers without one"; [ "$good" -gt 20 ] && [ $((20 * bad)) -le "$good" ]; } || fail "cell1.log: answers that the phone did not take"

echo "=== the phone's crystal goes away by 0.2 ppm a second (warm-up: 0.05), 10 ppm in all: connected, at rest, back from rest"
RUN_S=50; other() { DRIFT=.2 PAUSE=40000 ./phone cable 1 "200:a 49" "45000:t 15550100 Awake" > phone0.log 2>&1; }
both drift ./cell1 cable 0 "60:s 100 5 0 2 $card"
said phone0.log 'ciphered (UEA1)' 'TEXT SENT' 'cell lost 0,'
[ "$(grep -c ONLINE phone0.log)" = 1 ] || fail "phone0.log: not the same link"

echo "=== the cell's crystal goes away by 0.15 ppm a second: its carrier and its clock follow, the phone stays"
RUN_S=40; other() { PAUSE=30000 ./phone cable 1 "200:a 39" "35000:t 15550100 Awake" > phone4.log 2>&1; }
export DRIFT=-.15 WARM=.4; both warm ./cell1 cable 0 "60:s 100 5 0 2 $card"; unset DRIFT WARM
said phone4.log 'ciphered (UEA1)' 'TEXT SENT' 'cell lost 0,'
[ "$(grep -c ONLINE phone4.log)" = 1 ] || fail "phone4.log: not the same link"
grep "true time" warm.log | sed 's/^/  /'; awk '/true time/ && $6 < 5 { ok = 1 } END { exit !ok }' warm.log || fail "warm.log: the clock does not follow"

echo "=== packets on a dedicated channel on one board: an ordinary phone (big.c); a second one (chip by chip) signs in beside it, with pings and a text each way; once a second a bank is late"
RUN_S=26; other() { PPM=2 PAUSE=2000 ./phone cable 1 "7000:a 18" "20000:t 15550100 World" > phone5.log 2>&1; }
both big env SECOND=1 BUSY=2000 LATE=2500 ./big cable 0 "60:s 100 5 0 7 $card 999700000000002 ${card#* }" "17000:t 99910001 Hello"
said phone5.log 'PING 3 ANSWERED' 'TEXT from 15550100: Hello' 'TEXT SENT'
grep -E "big:|channel:" big.log | tail -2 | sed 's/^/  /' | cut -c1-250
grep "big:" big.log | tail -1 | grep -q "on the channel.*wrong 0" && grep "channel:" big.log | tail -1 | sed 's/.*frames, \([0-9]*\) blocks good, \([0-9]*\) bad.*/\1 \2/' | { read -r good bad; [ "$good" -gt 500 ] && [ $((50 * bad)) -le "$good" ]; } || fail "big.log: the channel"

echo "=== on two boards, with the large blocks, the cable open for 3 s: the link goes on"
three() { f=$1; shift; export BOARDS=3; rm -f cable; PPM=2 "$@" > "$f.log" 2>&1 & PPM=-3 ./ear$o cable 2 > ear$o.log 2>&1 & ./cell$c cable 0 "60:s 100 5 0 3 $card" > cell$c.log 2>&1 & wait; unset BOARDS; }
RUN_S=17; o=; c=0; three phone2 env FADE=8000:11000 PAUSE=500 ./phone cable 1 "200:a 16"
said phone2.log 'ciphered (UEA1)' 'PING 3 ANSWERED' 'the cell is back after'
[ "$(grep -c ONLINE phone2.log)" = 1 ] && awk '/ANSWERED/ && $1 > 11 { ok = 1 } END { exit !ok }' phone2.log || fail "phone2.log: not the same link"

echo "=== on a cell with other settings"
RUN_S=9; o=_other; c=_other; three phone3 ./phone cable 1 "200:a 8"
said phone3.log 'code 400' '7680 chips after' 'code 2 of 64, 75 x' 'PING 1 ANSWERED'

echo "=== what must be refused; a key"
RUN_S=9; other() { ./phone cable 1 > /dev/null 2>&1; }
both refused ./cell1 cable 0 "60:s 100 9 0 0" "200:s 100 5 0 0 123450000000001 ${card#* }"
[ "$(grep -c REFUSED refused.log)" = 2 ] || fail "see refused.log"
both key ./cell1 cable 0 "60:s 100 5 1 0" "3000:x"; grep -q 'after 2 s.*stopped by a key' key.log || fail "see key.log"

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
