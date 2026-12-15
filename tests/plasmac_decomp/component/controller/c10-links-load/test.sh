#!/bin/sh
set -eu
cat load-components.hal ../../../common/plasmac_c10_links.hal > combined.hal
printf 'start\nloadusr -w sleep 0.02\nstop\n' >> combined.hal
halrun -f combined.hal
