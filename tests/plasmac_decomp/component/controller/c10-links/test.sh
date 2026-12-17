#!/bin/sh
set -eu
tmp=$(mktemp)
tmp_system=$(mktemp)
tmp_config=$(mktemp)
trap 'rm -f "$tmp" "$tmp_system" "$tmp_config"' EXIT
python3 ../../../common/gen_c10_links.py "$tmp" >/dev/null
cmp "$tmp" ../../../common/plasmac_c10_links.hal
python3 ../../../common/gen_c10_links.py --thread servo-thread "$tmp_system" >/dev/null
cmp "$tmp_system" ../../../system/qtplasmac/candidate/candidate_links.hal
python3 ../../../common/gen_c10_links.py --thread servo-thread "$tmp_config" >/dev/null
cmp "$tmp_config" ../../../../../configs/sim/qtplasmac/qtplasmac_c10_links.hal
