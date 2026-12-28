#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Linux/GCC, little endian. From the repo root, with the pre-change dl_rar.c:
#   git show BASE:components/common/lte_phy/dl_rar.c > /tmp/before.c
#   sh components/common/lte_phy/tests/pbch_replay.sh /tmp/before.c aligned.bin
# Input per record: four int32 (PCI, word count, frame start at 15.36 MS/s,
# CFO in Hz), then that many uint32 capture words at 16 MS/s, as in esp_sdr_rx.h.
# This compares decoders, not synchronization. No recordings are bundled.
set -eu
[ "$#" = 2 ] || { echo "usage: $0 before.c aligned.bin" >&2; exit 2; }
phy=$(cd "$(dirname "$0")/.." && pwd)
common=$phy/..
host=$common/../tower/enb/host
tmp=$(mktemp -d "${TMPDIR:-/tmp}/replay.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
build() {
    "${CC:-gcc}" -O2 -std=gnu11 -fno-strict-aliasing -ffunction-sections -fdata-sections \
        -I"$host/stub" -I"$phy" -I"$phy/include" -I"$common/esp_sdr/include" -I"$common/sdr_os/include" \
        "$phy/tests/pbch_replay.c" "$phy/tests/pbch_arena.c" "$phy/sequence.c" "$phy/dft_pruned.c" "$host/host_stubs.c" "$1" \
        -Wl,--gc-sections -lm -o "$2"
}
build "$1" "$tmp/before"
build "$phy/dl_rar.c" "$tmp/after"
"$tmp/before" < "$2" > "$tmp/a"
"$tmp/after" < "$2" > "$tmp/b"
# Per side: return code, ok, PRBs, PHICH duration and resource, SFN, ports.
paste "$tmp/a" "$tmp/b" > "$tmp/rows"
awk '{
    if (NF != 14) exit 2
    before += $2; after += $9
    if ($2) for (i = 1; i <= 7; i++) if ($i != $(i+7)) { changed++; break }
    print NR, $0
} END {
    printf "%d records, before %d, after %d, changed or lost hits %d\n", NR, before, after, changed > "/dev/stderr"
    if (changed) exit 1
}' "$tmp/rows"
