#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh: link_test, both sides of a link in simulated time.
# run.sh <folder of DECT-NR-Plus-SDR> <its build> <srsRAN 4G's source> <its build>: also judge, in both directions.
set -eu
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../../../.." && pwd); phy=$repo/components/common/lte_phy; nr=$repo/components/common/nr; enb=$repo/components/tower/enb
o=${TMPDIR:-/tmp}/dect_host; mkdir -p "$o"; printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$o/esp_attr.h"
printf '#include <stdint.h>\nuint32_t esp_random(void);\n' > "$o/esp_random.h"
inc="-include $repo/components/common/sdr_os/include/sdr_builtins.h -I$enb/host/stub -I$enb/host -I$phy -I$phy/include -I$nr -I$nr/include -I$here/.. -I$here/../include
 -I$repo/components/common/esp_sdr/include -I$repo/components/common/sdr_os/include -I$o"
cf="-O2 -g -D_GNU_SOURCE -fno-strict-aliasing -fPIC -fvisibility=hidden -DPUSCH_ARENA_BYTES=36864 ${CFLAGS_MORE:-}"
src="$nr/nr_front.c $enb/host/host_stubs.c"
for f in dft_pruned vecstub sequence cbsegm turbo turbo_ref tc_interl_lte; do src="$src $phy/$f.c"; done
# shellcheck disable=SC2086
{
for f in dect_send dect_hear dect_mac; do cc $cf $inc -Wall -Wextra -c "$here/../$f.c" -o "$o/$f.o"; done
cc $cf $inc -w -shared -Wl,-Bsymbolic -ffunction-sections -Wl,--gc-sections -o "$o/libwire.so" "$here/wire.c" "$o/dect_send.o" "$o/dect_hear.o" "$o/dect_mac.o" $src -lm
}
# shellcheck disable=SC2086
cc $cf $inc -include "$o/esp_random.h" -Wall -Wextra -c "$here/../dect_link.c" -o "$o/dect_link.o"
# shellcheck disable=SC2086
cc $cf $inc -w -ffunction-sections -Wl,--gc-sections -Wl,--wrap=dect_find,--wrap=dect_control,--wrap=dect_block,--wrap=dect_send_symbol,--wrap=sdr_phy_worker_start,--wrap=sdr_phy_worker_submit_if_idle,--wrap=sdr_phy_worker_join -o "$o/link_test" "$here/link_test.c" "$o/dect_mac.o" "$o/dect_link.o" "$o/dect_send.o" "$o/dect_hear.o" $src -lm -lpthread
[ $# -eq 0 ] || [ -n "${BUILD_ONLY:-}" ] || "$o/link_test" 20 8 6
if [ $# -eq 0 ]; then
	# a crystal that drifts 1 ppm in 20 s; one far off, and a break; reading and building half as slow again
	"$o/link_test" 30 8 3; WARM=-6 "$o/link_test" 60 8 0; "$o/link_test" 20 -20 3 20 100 6; "$o/link_test" 15 15 -3 18 130; "$o/link_test" 15 0 0 25 60
	# a third of the packets spoiled one way, a tenth the other
	"$o/link_test" 60 -5 3 18 100 1e9 1 33 10
	# the fixed side at the end of its range: weak, and the signal twice
	"$o/link_test" 60 3 3 12 100 1e9 4 0 0 -3.4
	exit 0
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
