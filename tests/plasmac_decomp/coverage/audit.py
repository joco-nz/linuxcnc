#!/usr/bin/env python3
"""Coverage audit for the PlasmaC decomposition contract.

Checks:
1. every baseline `plasmac.*` pin is referenced by at least one automated test
   or documented as a halcompile timing pin,
2. every baseline state is mapped to a matrix test that dynamically observes
   it in the committed `observed_states.jsonl` artifact (for baseline and
   candidate), or is documented as unreachable.
"""

import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DECOMP = HERE.parent
ROOT = DECOMP.parents[1]

BASELINE_PINS = DECOMP / 'compat' / 'pins.baseline'
BEHAVIOR_DIVERGENCES = DECOMP / 'compat' / 'behavior-divergences.json'
REQUIRED_DIVERGENCES = {'LA-03', 'LA-04', 'LA-05', 'external-estop'}
BASELINE_COMP = ROOT / 'src' / 'hal' / 'components' / 'plasmac.comp'
OBSERVED = HERE / 'observed_states.jsonl'

PIN_EXEMPT = {
    'plasmac.time': 'halcompile automatic function timing pin',
    'plasmac.tmax-increased': 'halcompile automatic timing-counter pin',
}

STATE_TESTS = {
    'IDLE': ('T01',),
    'PROBE_HEIGHT': ('T09',),
    'PROBE_DOWN': ('T09',),
    'PROBE_UP': ('T09',),
    'ZERO_HEIGHT': ('T09',),
    'PIERCE_HEIGHT': ('T09',),
    'TORCH_ON': ('T09',),
    'ARC_OK': ('T09',),
    'PIERCE_DELAY': ('T09',),
    'PUDDLE_JUMP': ('T08',),
    'CUT_HEIGHT': ('T09',),
    'CUT_MODE_01': ('T09',),
    'CUT_MODE_2': ('T04',),
    'PAUSE_AT_END': ('T09',),
    'SAFE_HEIGHT': ('T09',),
    'MAX_HEIGHT': ('T10',),
    'END_CUT': ('T09',),
    'END_JOB': ('T09',),
    'TORCHPULSE': ('T10',),
    'PAUSED_MOTION': ('T12',),
    'OHMIC_TEST': ('T07',),
    'PROBE_TEST': ('T07',),
    'SCRIBING': ('T13',),
    'CONSUMABLE_CHANGE_ON': ('T12',),
    'CONSUMABLE_CHANGE_OFF': ('T12',),
    'CUT_RECOVERY_ON': ('T12',),
    'CUT_RECOVERY_OFF': ('T12',),
}

STATE_EXEMPT = {
    'DEBUG': 'no assignment to DEBUG exists in the baseline state machine',
}

TEST_SUFFIXES = {'.hal', '.sh', '.py', '.ngc', '.comp', '.txt'}


def baseline_state_names():
    text = BASELINE_COMP.read_text()
    match = re.search(r'static const char \*state_names\[\]\s*=\s*\{(.*?)\};',
                      text, re.S)
    if not match:
        raise RuntimeError('state_names table not found in baselined plasmac')
    return re.findall(r'"([A-Z0-9_]+)"', match.group(1))


def test_sources():
    """Yield every automated-test source that can reference pins."""
    for path in DECOMP.rglob('*'):
        if not path.is_file() or path.suffix not in TEST_SUFFIXES:
            continue
        rel = path.relative_to(DECOMP)
        if rel.parts[0] in ('compat', 'coverage'):
            continue
        if path.name in ('pins.baseline', 'README.md'):
            continue
        yield rel, path.read_text(errors='ignore')


def load_observed():
    observed = {}
    if not OBSERVED.exists():
        return observed
    for line in OBSERVED.read_text().splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        observed.setdefault(record['test'], {}).setdefault(
            record['side'], set()).update(str(int(x)) for x in record['states'])
    return observed


def main():
    errors = []
    sources = list(test_sources())
    joined = [(str(rel), text) for rel, text in sources]

    pins = [line.split()[0] for line in BASELINE_PINS.read_text().splitlines()
            if line.strip()]
    pin_missing = []
    for pin in pins:
        if pin in PIN_EXEMPT:
            continue
        if not any(pin in text for _, text in joined):
            pin_missing.append(pin)
    for pin in pin_missing:
        errors.append(f'pin {pin} is not referenced by any automated test')

    states = baseline_state_names()
    if len(states) != 28:
        errors.append(f'expected 28 baseline states, found {len(states)}')
    for name in states:
        if name in STATE_EXEMPT:
            continue
        tests = STATE_TESTS.get(name)
        if not tests:
            errors.append(f'state {name} has no mapped test')
            continue
        for tag in tests:
            if not (DECOMP / 'system' / 'matrix').glob(f'{tag.lower()}-*'):
                errors.append(f'state {name} maps to missing matrix test {tag}')
    for name in STATE_TESTS:
        if name not in states:
            errors.append(f'state map contains unknown state {name}')

    try:
        divergences = json.loads(BEHAVIOR_DIVERGENCES.read_text())
    except (OSError, ValueError) as exc:
        divergences = {}
        errors.append(f'cannot read approved behavior divergences: {exc}')
    for finding in sorted(REQUIRED_DIVERGENCES - set(divergences)):
        errors.append(f'approved behavior divergence {finding} is not recorded')
    for finding, record in sorted(divergences.items()):
        if record.get('status') != 'approved':
            errors.append(f'behavior divergence {finding} status is not approved')
        if not record.get('summary'):
            errors.append(f'behavior divergence {finding} has no summary')
        tests = record.get('tests') or []
        if not tests:
            errors.append(f'behavior divergence {finding} has no tests')
        for test in tests:
            if not (DECOMP / test).exists():
                errors.append(f'behavior divergence {finding} test {test} is missing')

    observed = load_observed()
    if not observed:
        errors.append(f'missing observed state artifact {OBSERVED}')
    for name, tests in STATE_TESTS.items():
        number = str(states.index(name))
        for tag in tests:
            for side in ('baseline', 'candidate'):
                if number not in observed.get(tag, {}).get(side, set()):
                    errors.append(
                        f'state {number} ({name}) not observed in {tag} '
                        f'{side} trace')

    if errors:
        print('FAIL: PlasmaC decomposition coverage audit')
        for error in errors:
            print(f'  {error}')
        return 1
    covered = len(pins) - len(PIN_EXEMPT)
    reachable = len(states) - len(STATE_EXEMPT)
    print(f'PASS: coverage audit ({covered}/{len(pins)} pins, '
          f'{reachable}/{len(states)} states, '
          f'{len(divergences)} approved behavior divergences; '
          f'{len(PIN_EXEMPT)} pin and {len(STATE_EXEMPT)} state exemptions)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
