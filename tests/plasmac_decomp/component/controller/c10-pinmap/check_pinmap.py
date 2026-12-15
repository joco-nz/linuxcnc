#!/usr/bin/env python3
"""Verify c10_pinmap.yaml covers every baseline pin with matching type/direction."""
import json
import sys
from pathlib import Path

baseline = {}
for line in Path('../../../compat/pins.baseline').read_text().splitlines():
    if not line.strip():
        continue
    name, typ, direction = line.split()
    baseline[name.split('.', 1)[1]] = (typ, 'in' if direction == 'IN' else 'out')

mapped = {}
cur = None
for raw in Path('../../../../../plasmac_decomp/c10_pinmap.yaml').read_text().splitlines():
    line = raw.strip()
    if line.startswith('- external:'):
        cur = line.split(':', 1)[1].strip()
        mapped[cur] = {}
    elif cur and line.startswith('type:'):
        mapped[cur]['type'] = line.split(':', 1)[1].strip()
    elif cur and line.startswith('direction:'):
        mapped[cur]['direction'] = line.split(':', 1)[1].strip()

approved = json.loads(Path('../../../compat/divergences.json').read_text())
missing = sorted(set(baseline) - set(mapped))
wrong = []
for n, (typ, dirn) in baseline.items():
    if n not in mapped:
        continue
    mapped_pair = (mapped[n].get('type'), mapped[n].get('direction'))
    if mapped_pair == (typ, dirn):
        continue
    divergence = approved.get('plasmac.' + n)
    if (divergence and [typ, dirn] == [divergence['baseline'][0],
                                       divergence['baseline'][1].lower()] and
            list(mapped_pair) == [divergence['candidate'][0],
                                  divergence['candidate'][1].lower()]):
        continue
    wrong.append(n)
if missing or wrong:
    print(f"FAIL: missing={missing[:5]} wrong={wrong[:5]}")
    sys.exit(1)
print(f"PASS: C10 pin map covers {len(baseline)} baseline pins")
