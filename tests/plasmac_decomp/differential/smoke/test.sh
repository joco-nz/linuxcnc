#!/bin/sh
set -eu

halrun -f baseline.hal  > baseline.log  2>&1
halrun -f candidate.hal > candidate.log 2>&1
python3 ../../common/compare.py baseline.log candidate.log
