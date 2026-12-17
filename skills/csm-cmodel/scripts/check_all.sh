#!/usr/bin/env bash
# check_all.sh - bit-exact acceptance test of a C IP model against the golden vectors.
#
# Usage: scripts/check_all.sh <model_dir>
#   <model_dir> holds ip/s2dip.h and either libs2dip.a or the ip/*.c sources.
# Builds scripts/s2dip_check.c against the model, runs every assets/golden/*.gvec.gz,
# checks the trig-table hash, and exits 0 only if everything matches.
set -euo pipefail
SKILL="$(cd "$(dirname "$0")/.." && pwd)"
MODEL="$(cd "${1:?usage: check_all.sh <model_dir>}" && pwd)"
OUT="${TMPDIR:-/tmp}/s2dip_check.$$"
mkdir -p "$OUT"
trap 'rm -rf "$OUT"' EXIT

CFLAGS="-O2 -std=c99 -Wall -Wextra -D_POSIX_C_SOURCE=200809L"
if [ -f "$MODEL/libs2dip.a" ] && [ "$MODEL/libs2dip.a" -nt "$MODEL/ip/s2dip_search.c" ]; then
  LIB="$MODEL/libs2dip.a"
else
  for f in "$MODEL"/ip/*.c; do gcc $CFLAGS -I"$MODEL/ip" -c "$f" -o "$OUT/$(basename "${f%.c}").o"; done
  ar rcs "$OUT/libs2dip.a" "$OUT"/*.o
  LIB="$OUT/libs2dip.a"
fi
gcc $CFLAGS -I"$MODEL/ip" "$SKILL/scripts/s2dip_check.c" "$LIB" -lm -o "$OUT/s2dip_check"

rc=0
want_trig="e792cb1d1c3a4695"
got_trig=$("$OUT/s2dip_check" --trig | sed -n 's/.*= \([0-9a-f]\{16\}\)$/\1/p')
if [ "$got_trig" = "$want_trig" ]; then echo "trig table           ok ($got_trig)"
else echo "trig table           FAIL: hash $got_trig, want $want_trig"; rc=1; fi

for f in "$SKILL"/assets/golden/*.gvec.gz; do
  name=$(basename "$f" .gvec.gz)
  if res=$(zcat "$f" | "$OUT/s2dip_check"); then
    printf "%-20s ok   (%s)\n" "$name" "$(echo "$res" | tail -1)"
  else
    printf "%-20s FAIL\n" "$name"
    echo "$res" | head -40
    rc=1
  fi
done
[ $rc -eq 0 ] && echo "PASS: bit-exact on every golden vector" || echo "FAIL"
exit $rc
