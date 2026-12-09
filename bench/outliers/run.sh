#!/bin/bash
# The stray-point study of the modern point-cloud tiles (README.md). Builds a COPC of every cloud of
# clouds.tsv that is not one, renders it and measures every rule.
#   STUDY_LIB    a libddbt.so that reads DDBT_OUTLIER_VARIANT (branch outlier-groups: -2 every anchor as one
#                pixel, -1 no outlier rule, 0 the rule of 0.16.1)
#   SPACING_LIB  the rule's libddbt.so built with study.patch (DDBT_STUDY_SPACING: the cloud's spacing at
#                each pixel, which the metric reads)
#   RULE_LIB     the libddbt.so of the rule to measure
#   DDBT_BIN     the ddbt CLI (copc build)
#   OUT          where the COPCs, mosaics and results go (default ./out; nothing of it is committed)
set -euo pipefail
D=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-$D/out}
export OUT
mkdir -p "$OUT/copc" "$OUT/masks" "$OUT/shots"
gcc -O2 -shared -fPIC -o "$OUT/liblabel.so" "$D/label.c"
: > "$OUT/results.jsonl"
grep -v '^#' "$D/clouds.tsv" | while IFS=$'\t' read -r n p k desc; do
  c=$OUT/copc/$n.copc.laz
  if [ "$k" = laz ]; then [ -e "$c" ] || "$DDBT_BIN" copc build "$p" "$c" > /dev/null; else ln -sf "$p" "$c"; fi
  zs=$(DDBT_LIB=$RULE_LIB python3 "$D/zooms.py" "$c") || { echo "$n: no tiles (no CRS)" >&2; continue; }
  for v in -2 -1 0; do
    DDBT_LIB=$STUDY_LIB DDBT_OUTLIER_VARIANT=$v python3 "$D/measure.py" "$c" "$n" "$v" "$zs" 16 >> "$OUT/results.jsonl"
  done
  DDBT_LIB=$SPACING_LIB DDBT_STUDY_SPACING=1 python3 "$D/measure.py" "$c" "$n" spacing "$zs" 16 >> "$OUT/results.jsonl"
  DDBT_LIB=$RULE_LIB python3 "$D/measure.py" "$c" "$n" rule "$zs" 16 >> "$OUT/results.jsonl"
done
python3 "$D/analyse.py"
python3 "$D/table.py"
