#!/bin/sh
set -eu

halrun -f dump.hal > actual.raw 2>&1
python3 dump_pins.py actual.raw > actual.pins
python3 check-pins.py pins.baseline actual.pins
