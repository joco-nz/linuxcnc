#!/usr/bin/env python3
"""Compare baseline and candidate system runs.

The HAL sampler trace is the authority for discrete state/actuator
equivalence.  Each column is reduced to its ordered transition sequence so
wall-clock differences in closed-loop runs do not hide or invent value
changes.  Checkpoint values are compared with scenario tolerances.
"""

from itertools import groupby

SAMPLER_COLUMNS = [
    'state', 'stop', 'torch', 'arc-ok', 'feed-hold', 'program-pause',
    'program-resume', 'program-run', 'program-stop', 'thc-active',
    'thc-enabled', 'cornerlock', 'voidlock', 'led-up', 'led-down',
    'sensor-active', 'probe-test-error', 'z-offset-enable',
    'xy-offset-enable', 'consumable-changing', 'cut-recovering',
]


def read_sampler(path):
    rows = []
    overruns = 0
    with open(path, encoding='utf-8', errors='replace') as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == 'overrun':
                overruns += 1
                continue
            if not fields[0].isdigit():
                continue
            if len(fields) != len(SAMPLER_COLUMNS) + 1:
                raise ValueError(
                    f'{path}: expected {len(SAMPLER_COLUMNS)+1} columns, '
                    f'got {len(fields)}: {line.rstrip()}')
            rows.append(fields)
    if overruns:
        raise ValueError(f'{path}: {overruns} sampler overrun(s)')
    if not rows:
        raise ValueError(f'{path}: no samples found')
    columns = {}
    for index, name in enumerate(SAMPLER_COLUMNS, 1):
        values = [row[index] for row in rows]
        columns[name] = [value for value, _ in groupby(values)]
    return columns, len(rows)


def compare_sampler(baseline_path, candidate_path):
    errors = []
    try:
        base, base_rows = read_sampler(baseline_path)
        cand, cand_rows = read_sampler(candidate_path)
    except (OSError, ValueError) as exc:
        return [str(exc)]

    for name in SAMPLER_COLUMNS:
        if base[name] != cand[name]:
            errors.append(
                f'sampler column {name!r} transition sequence differs:\n'
                f'  baseline : {base[name]}\n'
                f'  candidate: {cand[name]}')
    return errors
