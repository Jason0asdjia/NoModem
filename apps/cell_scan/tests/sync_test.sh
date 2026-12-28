#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# The same C stand-ins for the S3 vector kernels as the PHY host tests.
set -eu
cd "$(dirname "$0")/.."
phy=../../components/common/lte_phy
host=../../components/tower/enb/host
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sync.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
"${CC:-cc}" -std=gnu11 -O2 -Wall -fno-strict-aliasing -DCS_REF_LEN=NR_PSS_LEN \
    -Imain -I"$host/stub" -I"$phy" -I"$phy/include" -I../../components/common/esp_sdr/include -I../../components/common/sdr_os/include \
    "$@" tests/sync_test.c main/pss.c main/sss.c main/synth.c "$phy/dft_pruned.c" "$host/host_stubs.c" -lm -o "$tmp/sync"
"$tmp/sync"
