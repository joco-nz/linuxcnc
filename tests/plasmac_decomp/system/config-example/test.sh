#!/bin/sh
set -eu
python3 check_structure.py
python3 check_nets.py
PLASMAC_DROPIN_CANDIDATE_HAL=../../../../configs/sim/qtplasmac/qtplasmac_metric_c10.hal \
    exec python3 ../dropin/run_dropin.py
