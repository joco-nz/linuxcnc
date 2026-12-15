#!/bin/sh
set -eu
cat ../c10-links-load/load-components.hal ../../../common/plasmac_c10_links.hal > combined.hal
printf 'show thread\n' >> combined.hal
halrun -f combined.hal
