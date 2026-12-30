#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# run.sh <srsRAN 4G's source> <its build>: the phone's receivers judged with subframes of srsRAN's own cell, its
# transmitters by that cell's receiver, on the PC.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../../.." && pwd)
S=$1 B=$2
c=$repo/components/common enb=$repo/components/tower/enb phy=$c/lte_phy l20=$repo/components/modem/lte20
o=${OUT:-$here/build}
mkdir -p "$o/inc"
: > "$o/inc/sdkconfig.h"
printf '#ifndef DRAM_ATTR\n#define DRAM_ATTR\n#endif\n' > "$o/inc/esp_attr.h"
src="$here/phone.c $phy/dl_rar.c $l20/lte20_front.c $l20/lte20_pdcch.c $l20/lte20_pdsch.c $enb/host/host_stubs.c"
for f in symbol_stream sequence crc zc_sequence dft_pruned vecstub ul_precode cell_regs cbsegm tc_interl_lte rm_turbo ra turbo turbo_ref lte_tables system_info mac_pdu pucch1a; do src="$src $phy/$f.c"; done
# shellcheck disable=SC2086
cc -O2 -g -w -D_GNU_SOURCE -fno-strict-aliasing -fPIC -fvisibility=hidden -DPUSCH_ARENA_BYTES=65536 '-Dheap_caps_aligned_alloc(to,n,caps)=aligned_alloc(to,n)' \
 -include "$c/sdr_os/include/sdr_builtins.h" -I"$o/inc" -I"$enb/host/stub" -I"$phy" -I"$phy/include" -I"$l20" -I"$l20/include" -I"$c/esp_sdr/include" -I"$c/sdr_os/include" \
 -shared -Wl,-Bsymbolic,--gc-sections -ffunction-sections -o "$o/libphone.so" $src -lm
for j in judge_dl judge_ul; do
# shellcheck disable=SC2046
cc -march=native -DLV_HAVE_AVX2 -DLV_HAVE_AVX -DLV_HAVE_SSE -DLV_HAVE_FMA -D_GNU_SOURCE -O2 -w -o "$o/$j" -I"$S/lib/include" -I"$B/lib/include" "$here/$j.c" \
 -L"$o" -Wl,-rpath,"$o" -lphone -Wl,--start-group $(find "$B/lib" -name 'libsrsran_phy.a' -o -name 'libsupport.a' -o -name 'libsrslog.a') -Wl,--end-group -lfftw3f -lm -lstdc++ -lpthread
done
bad=0
for prb in 50 100; do "$o/judge_dl" $prb "${SNR:-20}" "${ROUNDS:-200}" || bad=1; "$o/judge_ul" $prb "${ROUNDS:-200}" || bad=1; done
exit $bad
