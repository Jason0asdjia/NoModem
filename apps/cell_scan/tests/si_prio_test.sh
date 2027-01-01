#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
set -eu
cd "$(dirname "$0")/.."
common=../../components/common
tmp=$(mktemp -d "${TMPDIR:-/tmp}/si_prio.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
"${CC:-cc}" -std=gnu11 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-sanitize-recover=all -Imain \
    -I../../components/tower/enb/host/stub -I$common/lte_phy -I$common/lte_phy/include -I$common/esp_sdr/include -I$common/sdr_os/include \
    tests/si_prio_test.c main/sib1.c -o "$tmp/si_prio"
"$tmp/si_prio"
