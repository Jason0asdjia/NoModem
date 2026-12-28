#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# Host only (GCC or Clang, GNU-compatible or Darwin linker): sh components/common/lte_phy/tests/pbch.sh
# Extra arguments are passed to cc, e.g. -fsanitize=address,undefined.
set -eu
cd "$(dirname "$0")/../../../.."
phy=components/common/lte_phy
tmp=$(mktemp -d "${TMPDIR:-/tmp}/pbch.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
case $(uname -s) in
    Darwin) strip=-Wl,-dead_strip ;;
    *) strip=-Wl,--gc-sections ;;
esac
cat > "$tmp/compat.h" <<'HEADER'
#include <complex.h>
#ifndef CMPLXF
#define CMPLXF(x,y) __builtin_complex((float)(x),(float)(y))
#endif
HEADER
# Discard unrelated PHY paths that depend on the embedded runtime.
"${CC:-cc}" -std=gnu11 -O2 -fno-strict-aliasing -ffunction-sections -fdata-sections \
    -Wno-unknown-attributes -include "$tmp/compat.h" -Icomponents/tower/enb/host/stub -I"$phy" -I"$phy/include" \
    -Icomponents/common/esp_sdr/include -Icomponents/common/sdr_os/include \
    "$@" "$phy/tests/pbch.c" "$phy/tests/pbch_arena.c" "$phy/sequence.c" "$phy/dl_rar.c" "$strip" -lm -o "$tmp/pbch"
"$tmp/pbch"
