#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# The driver's host tests: the synthesizer's settings (pll_test.c), the turns on a chip that warms up (turn_test.c).
set -eu
cd "$(dirname "$0")"
out=${OUT:-$(mktemp -d)}
flags="-O2 -Wall -Wextra -Werror -fsanitize=address,undefined"
# shellcheck disable=SC2086
${CC:-cc} $flags pll_test.c -lm -o "$out/pll"
# shellcheck disable=SC2086
${CC:-cc} $flags -DCONFIG_IDF_TARGET_ESP32S3=1 -Istub -I../include -I../../sdr_os/include -I../../../tower/enb/host/stub -I../../../../third_party/esp-sdr \
 turn_test.c ../src/esp_sdr.c -lm -o "$out/turn"
"$out/pll"
"$out/turn"
