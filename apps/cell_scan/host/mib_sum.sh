#!/bin/sh
# SPDX-License-Identifier: AGPL-3.0-or-later
# mib_sum_test.c against the tower's host library (components/tower/enb/host/run.sh dl builds it; nothing transmits).
set -eu
here=$(cd "$(dirname "$0")" && pwd); repo=$(cd "$here/../../.." && pwd); enb=$repo/components/tower/enb; h=$enb/host
sh "$h/run.sh" dl
phy=$repo/components/common/lte_phy
${CC:-cc} -m32 -msse2 -mfpmath=sse -O2 -Wall -Wno-unused-function -Wno-format -fno-strict-aliasing -D_GNU_SOURCE \
 -include "$repo/components/common/sdr_os/include/sdr_builtins.h" -I"$h/stub" -I"$h" -I"$enb" -I"$enb/m4" -I"$enb/proto_stream" \
 -I"$phy" -I"$phy/include" -I"$repo/components/common/esp_sdr/include" -I"$repo/components/common/sdr_os/include" \
 -I"$repo/third_party/srsran/include" -I"$h/build" "$here/mib_sum_test.c" "$h/build/m32/lib.a" -lm -o "$h/build/mib_sum"
[ $# = 0 ] || exit 0
"$h/build/mib_sum"
