#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh: link_test, both sides of a link in simulated time.
# run.sh <folder of DECT-NR-Plus-SDR> <its build> <srsRAN 4G's source> <its build>: also judge, in both directions.
set -eu
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../../../.." && pwd); phy=$repo/components/common/lte_phy; nr=$repo/components/common/nr; enb=$repo/components/tower/enb
o=${TMPDIR:-/tmp}/dect_host; mkdir -p "$o"; printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$o/esp_attr.h"
printf '#include <stdint.h>\nuint32_t esp_random(void);\n' > "$o/esp_random.h"
inc="-include $repo/components/common/sdr_os/include/sdr_builtins.h -I$enb/host/stub -I$enb/host -I$phy -I$phy/include -I$nr -I$nr/include -I$here/.. -I$here/../include
 -I$repo/components/common/lte_sec/include -I$repo/third_party/onomondo-uicc/src/softsim -I$repo/third_party/onomondo-uicc/include -I$repo/components/common/esp_sdr/include -I$repo/components/common/sdr_os/include -I$o"
cf="-O2 -g -D_GNU_SOURCE -fno-strict-aliasing -fPIC -fvisibility=hidden -DPUSCH_ARENA_BYTES=36864 -DCONFIG_USE_SYSTEM_HEAP ${CFLAGS_MORE:-}"
aes=$repo/third_party/onomondo-uicc/src/softsim/crypto/aes-internal
src="$nr/nr_front.c $enb/host/host_stubs.c $repo/components/common/lte_sec/s3_lte_sec.c $aes.c $aes-enc.c"
for f in dft_pruned vecstub sequence cbsegm turbo turbo_ref tc_interl_lte; do src="$src $phy/$f.c"; done
# shellcheck disable=SC2086
{
for f in dect_send dect_hear dect_mac dect_ip; do cc $cf $inc -Wall -Wextra -c "$here/../$f.c" -o "$o/$f.o"; done
cc $cf $inc -w -shared -Wl,-Bsymbolic -ffunction-sections -Wl,--gc-sections -o "$o/libwire.so" "$here/wire.c" "$o/dect_send.o" "$o/dect_hear.o" "$o/dect_mac.o" $src -lm
}
# shellcheck disable=SC2086
cc $cf $inc -include "$o/esp_random.h" -Wall -Wextra -c "$here/../dect_link.c" -o "$o/dect_link.o"
# shellcheck disable=SC2086
cc $cf $inc -w -ffunction-sections -Wl,--gc-sections -Wl,--wrap=s3_lte_ctr,--wrap=dect_find,--wrap=dect_control,--wrap=dect_block,--wrap=dect_send_symbol,--wrap=sdr_phy_worker_start,--wrap=sdr_phy_worker_submit_if_idle,--wrap=sdr_phy_worker_join -o "$o/link_test" "$here/link_test.c" "$o/dect_mac.o" "$o/dect_ip.o" "$o/dect_link.o" "$o/dect_send.o" "$o/dect_hear.o" $src -lm -lpthread
[ $# -eq 0 ] || [ -n "${BUILD_ONLY:-}" ] || "$o/link_test" 20 8 6
if [ $# -eq 0 ]; then
	# a crystal that drifts 1 ppm in 20 s; one far off, and a break; reading and building half as slow again
	"$o/link_test" 30 8 3; WARM=-6 "$o/link_test" 60 8 0; "$o/link_test" 20 -20 3 20 100 6; "$o/link_test" 15 15 -3 18 130; "$o/link_test" 15 0 0 25 60
	# a third of the packets spoiled one way, a tenth the other
	"$o/link_test" 60 -5 3 18 100 1e9 1 33 10
	# the fixed side at the end of its range: weak, and the signal twice
	"$o/link_test" 60 3 3 12 100 1e9 4 0 0 -3.4
	# IPv6: encrypted, 5 and 20 % of the packets spoiled each way; open, at the end of the range
	export IP=1
	SECURE=1 "$o/link_test" 40 7 3 20 100 1e9 4 5 5; SECURE=1 "$o/link_test" 40 -7 3 20 100 1e9 4 20 20; RELEASE=2 "$o/link_test" 40 3 -3 11 100 1e9 4 0 0 -2
	# encrypted: both sides restart; another key, and one side without: no link
	SECURE=1 RESTART=12 "$o/link_test" 30 5 3; for i in 2 3 4; do SECURE=$i "$o/link_test" 5; done
	# a beacon louder than the answer and before it, in the same capture
	for i in 1 2 3 4; do LOUD=1 SECURE=$((i % 2)) SEED=$i "$o/link_test" 8 $((3 * i - 12)) 3 20; done
	# 40 starts, every second one encrypted, 8 at a time: joined, with an address and packets both ways within 12 s; most with the first request
	bad=0 once=0
	for i in 0 1 2 3 4; do
		for j in 1 2 3 4 5 6 7 8; do (SECURE=$((j % 2)) SEED=$((8 * i + j)) timeout 120 "$o/link_test" 12 $((5 * i + 2 * j - 18)) 3 $((10 + j)) 100 1e9 4 5 5 > "$o/start$j.txt" || echo "start $((8 * i + j)) of 40: bad ($?; 124: the time was up)" "$(tail -n 5 "$o/start$j.txt")") & done
		wait
		bad=$((bad + 8 - $(cat "$o"/start?.txt | grep -c '^PASS' || true)))
		once=$((once + $(cat "$o"/start?.txt | grep -c '^portable.* requests 1,' || true)))
	done
	echo "40 starts, $bad bad, $once with the first request"
	[ "$once" -ge 20 ] || bad=$((bad + 1))
	python3 -I "$here/inet6_test.py" || bad=1
	core=$repo/components/tower/core
	sed -n '/^\/\* net, wire: packets/,/^\/\* A piece of load/p' "$repo/apps/dect/main/app_main.c" | sed '$d' > "$o/app_pc.inc"
	# shellcheck disable=SC2086
	cc $cf -Wall -Wextra -shared -DTOWER_HOST=1 -DS3_LTE_RLC_SDU_BYTES=1282 -I"$core/host" -I"$core" -I"$repo/components/modem/lte_ue" $inc -fvisibility=default -o "$o/libboard.so" "$here/pc_board.c" "$core/tower_host.c" && python3 -I "$here/pc_test.py" "$o/libboard.so" || bad=1
	python3 -I "$here/secure_test.py" "$o/libwire.so" || bad=1
	exit $((bad > 0))
fi
D=$1 B=$2 S=$3 SB=$4
L=$B/lib/src
[ "$o/judge" -nt "$here/judge.cc" ] || c++ -std=gnu++23 -O2 -w -march=native -DENABLE_ASSERT -DENABLE_LOG -DHAVE_AVX -DHAVE_AVX2 -DHAVE_FMA -DHAVE_SSE "-DDEVICE=\"$D/configurations/nrf_usrpB210/rdc.json\"" -I"$here" -I"$S/lib/include" -I"$SB/lib/include" -I/usr/include/eigen3 -I"$D/lib/include" \
 -I"$D/external" -I"$B/lib/include" "$here/judge.cc" -o "$o/judge" -L"$o" -Wl,-rpath,"$o" -lwire -Wl,--start-group $(find "$L" -name 'libdectnrp_*.a') "$SB/lib/src/phy/libsrsran_phy.a" -Wl,--end-group -luhd -lfftw3f -lvolk -lpthread -ldl -lm
[ -z "${BUILD_ONLY:-}" ] || exit 0
bad=0
"$o/judge" mac || bad=1
for way in up down; do
	for mcs in 0 1 2 3 4; do for n in 2 3 4 5; do "$o/judge" $way "${ROUNDS:-100}" $mcs $n $((1 + n % 2)) 40000 25 || bad=1; done; done
done
exit $bad
