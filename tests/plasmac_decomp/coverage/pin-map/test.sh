#!/bin/sh
set -eu
tmp_json=$(mktemp)
tmp_md=$(mktemp)
trap 'rm -f "$tmp_json" "$tmp_md"' EXIT
python3 ../gen_pin_map.py "$tmp_json" "$tmp_md" >/dev/null
cmp "$tmp_json" ../pin_behavior.json
cmp "$tmp_md" ../pin_behavior.md
