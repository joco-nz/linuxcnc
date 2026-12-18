#!/bin/sh
set -eu
ROOT=../../../../..
for comp in "$ROOT"/src/hal/components/plasma_*.comp; do
    name=$(basename "$comp")
    grep -q '^description' "$comp"
    grep -q 'Implementation notes' "$comp"
    cmp "$comp" "$ROOT/plasmac_decomp/c10-package/src/$name"
done
links="$ROOT/tests/plasmac_decomp/common/plasmac_c10_links.hal"
grep -q 'External pin mirrors' "$links"
grep -q 'Component status and component-to-component data' "$links"
grep -q 'C10 control -> subcomponents' "$links"
grep -q 'Offset feedback converters' "$links"
grep -q 'Execution order' "$links"
