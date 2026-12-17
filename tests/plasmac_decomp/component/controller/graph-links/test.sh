#!/bin/sh
set -eu
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 ../../../../../plasmac_decomp/graph_links.py --level all --dot-only --outdir "$tmp" >/dev/null
cmp "$tmp/c10_component_graph.dot" ../../../../../plasmac_decomp/c10_component_graph.dot
cmp "$tmp/c10_pin_graph.dot" ../../../../../plasmac_decomp/c10_pin_graph.dot
cmp "$tmp/c10_design_overview.dot" ../../../../../plasmac_decomp/c10_design_overview.dot
