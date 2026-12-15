#!/bin/sh
set -eu
halrun -f run.hal > actual.raw 2>&1
python3 ../../../compat/dump_pins.py actual.raw > actual.pins
python3 ../../../compat/check-pins.py ../../../compat/pins.baseline actual.pins --divergences ../../../compat/divergences.json
