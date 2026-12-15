#!/bin/sh
set -eu
tmp=$(mktemp)
trap 'rm -f "$tmp"' EXIT
python3 ../../../common/gen_c10_links.py "$tmp" >/dev/null
cmp "$tmp" ../../../common/plasmac_c10_links.hal
