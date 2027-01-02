#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# The NB-IoT cell on the PC. run.sh: the vector code against C, and with numpy the receiver against phone.py; with pycrate and cryptography, too, a device
# in Python signs in to the whole cell, without and with lost blocks, and under ASan/UBSan; then several at once (many_test.py). run.sh <folder with srsRAN 4G's source srsRAN_4G and its build b>: also the
# signals, as the DAC gets them, judged by srsRAN's NB-IoT receiver. With pycrate on PYTHONPATH its ASN.1 reads the messages, too.
set -eu
cd "$(dirname "$0")"; o=${TMPDIR:-/tmp}/nb_host; r=../../../..; phy=$r/components/common/lte_phy; e=../../enb; mkdir -p "$o"
cf="-O2 -g -Wall -Wextra -D_GNU_SOURCE -fno-strict-aliasing -include $r/components/common/sdr_os/include/sdr_builtins.h -I.. -I. -I$e -I$e/pie/host -I$phy"
own="../nb_dl.c ../nb_wave.c $e/enb_code.c $phy/sequence.c"
# shellcheck disable=SC2086
{
cc $cf -m32 -msse2 -mfpmath=sse -fsanitize=address,undefined -fno-sanitize-recover=all -Wno-pointer-to-int-cast -o "$o/pie" pie.c $e/pie/host/pie_emu.c $own -lm
"$o/pie" ../nb_pie.S
cc $cf -o "$o/air" air.c nb_ref.c $own -lm
}
"$o/air" "$o/none.cf" 1 2 0 -30 > "$o/messages"
# what a synthesizer 190 Hz too low leaves, the signal makes up for: as without both, to -26 dB
"$o/air" "$o/a.cf" 50 2 0 -200 > /dev/null; "$o/air" "$o/b.cf" 50 2 -190 -200 190 > /dev/null; "$o/air" "$o/c.cf" 50 2 -190 -200 > /dev/null
python3 -c '
import array, math, sys
def read(n): a = array.array("f"); a.frombytes(open(n, "rb").read()); return a
a, b, c = map(read, sys.argv[1:]); e = lambda x: 10 * math.log10(sum((p - q) ** 2 for p, q in zip(a, x)) / sum(p * p for p in a))
print("PASS" if e(b) < -26 < e(c) else "FAIL", "the carrier between the synthesizer'"'"'s steps: %.0f dB beside its place, %.0f without" % (e(b), e(c))); sys.exit(not e(b) < -26 < e(c))' "$o/a.cf" "$o/b.cf" "$o/c.cf" || exit 1
rm -f "$o/a.cf" "$o/b.cf" "$o/c.cf"
if python3 -c 'import pycrate_asn1dir' 2> /dev/null; then python3 messages.py < "$o/messages" > "$o/messages.txt" && echo "PASS the messages (pycrate; $o/messages.txt)"; else echo "SKIP the messages: no pycrate"; fi
core=$PWD/../../core; here=$core/host; . "$here/common.sh"; host="-DTOWER_HOST=1 -DTOWER_HOST_HEAD=32 -US3_LTE_RLC_SDU_BYTES -DS3_LTE_RLC_SDU_BYTES=608"	# as in the firmware
inc="-I.. -I$e -I$phy -I$phy/include -I$repo/components/common/esp_sdr/include"
library() {	# name, more flags: the cell without its radio
	mkdir -p "$o/$1"; rm -f "$o/$1"/*
	for f in site_stub.c ../nb_site.c $core/tower_host.c $core/tower_attach.c $core/tower_conn.c $ue/s3_lte_dl.c $srcs; do echo "$flags $sizes $host -fPIC -D_GNU_SOURCE $inc $2 -c $f -o $o/$1/$(basename "$f" .c).o"; done > "$o/jobs"
	for f in ../nb_ul.c ../nb_dl.c $e/enb_code.c $phy/sequence.c $phy/turbo.c $phy/turbo_ref.c $phy/cbsegm.c $phy/tc_interl_lte.c; do
		echo "$flags -w -fPIC -D_GNU_SOURCE -include $repo/components/common/sdr_os/include/sdr_builtins.h $inc $2 -c $f -o $o/$1/$(basename "$f" .c).o"; done >> "$o/jobs"
	xargs -P "$(nproc)" -L 1 "${CC:-cc}" < "$o/jobs"
	# shellcheck disable=SC2086
	"${CC:-cc}" -shared $2 -o "$o/$1.so" "$o/$1"/*.o -lm
}
bad=0
# The app as it is on the 3G tests' made-up board (no device there): crystals that are far off, and a chip that warms away from the synthesizer's settings.
b=$repo/components/tower/umts/host; mkdir -p "$o/board/inc/freertos"; rm -f "$o"/board/*.o
for f in sdr_os esp_heap_caps esp_phy_init esp_random esp_system esp_timer freertos/FreeRTOS freertos/task; do echo '#include "board.h"' > "$o/board/inc/$f.h"; done
echo '#define SDR_RTC_NOINIT' >> "$o/board/inc/sdr_os.h"; : > "$o/board/inc/sdkconfig.h"; : > "$o/board/inc/esp_attr.h"
all="-I$o/board/inc -I$b $inc $flags $sizes $host -m32 -msse2 -mfpmath=sse -ffunction-sections -D_GNU_SOURCE -DCONFIG_NB_CELL_ALLOW_TX=1 -I$repo/components/common/board_xtal/include -I$repo/components/common/esp_sdr/src"
for f in ../nb_ul.c ../nb_dl.c $e/enb_code.c $phy/sequence.c $phy/turbo.c $phy/turbo_ref.c $phy/cbsegm.c $phy/tc_interl_lte.c; do
	cc $all -w -include "$repo/components/common/sdr_os/include/sdr_builtins.h" -c "$f" -o "$o/board/$(basename "$f" .c).o"; done
cc $all "$repo/apps/nb_cell/main/app_main.c" "$b/board.c" ../nb_wave.c ../nb_site.c nb_ref.c "$o"/board/*.o $core/tower_host.c $core/tower_attach.c $core/tower_conn.c $ue/s3_lte_dl.c $srcs \
	-Wl,--gc-sections,--unresolved-symbols=ignore-all -no-pie -lm -o "$o/board/cell"
for t in "0 0 0" "-21500 3 0" "30000 1 0" "-20000 .4 -.15"; do	# the crystal, ppb; seconds a setting fits, 0: always; ppm the crystal goes away in a second
	set -- $t "$@"
	rm -f "$o/cable"
	XTAL=$1 PPM=$(($1 / 1000)).$((${1#-} % 1000)) WARM=$2 DRIFT=$3 BOARDS=1 RUN_S=12 "$o/board/cell" "$o/cable" 3 "100:s 10 8 0 70" > "$o/board/said" || true
	end=$(grep 'silent after' "$o/board/said" || tail -1 "$o/board/said"); off=$(sed -n 's/.*at most \([0-9]*\)\.[0-9]* us beside.*/\1/p' "$o/board/said")
	case "$end" in *"after 9 s (0). Subframes not in time 0,"*) [ "${off:-9}" -lt 5 ] && echo "PASS the app for 10 s ($t), at most $off us beside the true time" || { echo "FAIL the app: $off us beside the true time ($t)"; bad=1; } ;;
	*) echo "FAIL the app ($t): $end"; bad=1 ;; esac
	shift 3
done
rm -f "$o/cable"
if python3 -c 'import numpy' 2> /dev/null; then
	library plain ""
	python3 ul_test.py "$o/plain.so" "${ROUNDS:-20}" || bad=1
	if python3 -W ignore -c 'import pycrate_asn1dir, cryptography' 2> /dev/null; then
		library asan "-fsanitize=address,undefined -fno-sanitize-recover=undefined"
		for t in "plain -30 0" "plain -8 0" "plain -20 0.15" "plain -20 0.2" "asan -20 0.1"; do	# noise under a tone in dB, share of blocks lost (with more a link breaks now and then, and this device does not begin anew)
			set -- $t "$@"
			pre=; [ "$1" = plain ] || pre="$("${CC:-cc}" -print-file-name=libasan.so) $("${CC:-cc}" -print-file-name=libubsan.so)"
			MS=300000 ASAN_OPTIONS=detect_leaks=0 LD_PRELOAD="$pre" python3 -W ignore site_test.py "$o/$1.so" "$2" "$3" > "$o/site" 2>&1 || bad=1
			echo "$(tail -1 "$o/site") ($t)"; shift 3
		done
		# several devices at once; STARTS=39 LOSSES="0 0.05 0.2": more of them (some hours on one core)
		for s in $(seq 0 "${STARTS:-0}"); do for l in ${LOSSES:-0.05}; do for n in 2 4 8; do echo "$n $l $s"; done; done; done |
			xargs -P "$(nproc)" -L 1 sh -c 'timeout 1800 python3 -W ignore many_test.py '"$o/plain.so"' "$0" "$1" "$2" 2>&1 | tail -1' > "$o/many"
		cat "$o/many"; [ "$(grep -c "^PASS" "$o/many")" = "$(grep -c "" "$o/many")" ] || bad=1
	fi
fi
[ $# -gt 0 ] || exit $bad
S=$1/srsRAN_4G B=$1/b
cc -O2 -march=native -w -D_GNU_SOURCE -I"$B/lib/include" -I"$S/lib/include" -o "$o/judge_dl" judge_dl.c "$B/lib/src/phy/libsrsran_phy.a" -lfftw3f -lm -lstdc++ -lpthread
for t in "2 0 -30" "8 3000 -15" "130 -700 -20" "254 0 -15" "378 300 -15"; do	# cell, offset in Hz, noise under a tone in dB (with more of it srsRAN loses the frequency)
	set -- $t
	"$o/air" "$o/air.cf" 5000 "$1" "$2" "$3" | grep '^sib. ' | cut -d' ' -f1,3 > "$o/sent"
	"$o/judge_dl" "$o/air.cf" "$1" > "$o/heard" 2>&1 && grep '^sib. [0-9a-f]\{52\}$' "$o/heard" | cmp -s - "$o/sent" && echo "PASS cell $t: $(tail -1 "$o/heard")" || { echo "FAIL cell $t"; bad=1; }
done
rm -f "$o/air.cf"
exit $bad
