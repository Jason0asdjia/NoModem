#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
set -eu
cd "$(dirname "$0")"
out=${OUT:-$(mktemp -d)}
${CC:-cc} -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -Istub -I../include xtal_test.c ../board_xtal.c -lm -o "$out/xtal"
"$out/xtal"
