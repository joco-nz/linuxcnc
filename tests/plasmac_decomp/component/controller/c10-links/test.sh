#!/bin/sh
set -eu
tmp=$(mktemp)
tmp_system=$(mktemp)
trap 'rm -f "$tmp" "$tmp_system"' EXIT
python3 ../../../common/gen_c10_links.py "$tmp" >/dev/null
cmp "$tmp" ../../../common/plasmac_c10_links.hal
python3 ../../../common/gen_c10_links.py --thread servo-thread "$tmp_system" >/dev/null
cmp "$tmp_system" ../../../system/qtplasmac/candidate/candidate_links.hal
