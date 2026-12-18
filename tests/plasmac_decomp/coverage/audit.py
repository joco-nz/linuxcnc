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
STATE_BEHAVIOR = HERE / 'state_behavior.json'
STATE_LEVELS = {'value', 'sequence', 'exempt'}
PIN_BEHAVIOR = HERE / 'pin_behavior.json'
STATUSES = {'asserted', 'covered', 'exempt'}
ASSERTING_KINDS = {'sampler', 'assert', 'noop'}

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

    try:
        behavior = json.loads(PIN_BEHAVIOR.read_text())
    except (OSError, ValueError) as exc:
        behavior = {}
        errors.append(f'cannot read pin behavior map: {exc}')
    behavior_pins = behavior.get('pins', {})
    baseline_map = {}
    for line in BASELINE_PINS.read_text().splitlines():
        if line.strip():
            name, typ, direction = line.split()
            baseline_map[name] = (typ, direction)
    for name, (typ, direction) in sorted(baseline_map.items()):
        record = behavior_pins.get(name)
        if not record:
            errors.append(f'pin behavior map is missing {name}')
            continue
        if (record.get('type'), record.get('direction')) != (typ, direction):
            errors.append(f'pin behavior map changed {name} type/direction')
        status = record.get('status')
        if status not in STATUSES:
            errors.append(f'pin behavior map has invalid status {name}={status}')
        evidence = record.get('evidence') or []
        if not evidence:
            errors.append(f'pin behavior map has no evidence for {name}')
        kinds = {item.get('kind') for item in evidence}
        if status == 'asserted' and not (kinds & ASSERTING_KINDS):
            errors.append(f'pin behavior map marks {name} asserted without '
                          f'asserting evidence')
        if (direction == 'OUT' and name not in PIN_EXEMPT and
                kinds <= {'manifest'}):
            errors.append(f'output pin {name} has only manifest evidence')
    extra = set(behavior_pins) - set(baseline_map)
    if extra:
        errors.append(f'pin behavior map has unknown pins: {sorted(extra)[:5]}')
    summary = behavior.get('summary', {})
    counted = {
        'asserted': sum(1 for r in behavior_pins.values()
                        if r.get('status') == 'asserted'),
        'covered': sum(1 for r in behavior_pins.values()
                       if r.get('status') == 'covered'),
        'exempt': sum(1 for r in behavior_pins.values()
                      if r.get('status') == 'exempt'),
    }
    for key, value in counted.items():
        if summary.get(key) != value:
            errors.append(f'pin behavior summary {key}={summary.get(key)} '
                          f'does not match {value}')
    covered_out = [name for name, record in behavior_pins.items()
                   if record.get('status') == 'covered' and
                   record.get('direction') == 'OUT']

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

    try:
        state_behavior = json.loads(STATE_BEHAVIOR.read_text())
    except (OSError, ValueError) as exc:
        state_behavior = {}
        errors.append(f'cannot read state behavior map: {exc}')
    behavior_states = state_behavior.get('states', {})
    for name in states:
        record = behavior_states.get(name)
        if not record:
            errors.append(f'state behavior map is missing {name}')
            continue
        level = record.get('level')
        if level not in STATE_LEVELS:
            errors.append(f'state behavior map has invalid level {name}={level}')
        if name in STATE_EXEMPT and level != 'exempt':
            errors.append(f'state {name} should be exempt, got {level}')
        if name not in STATE_EXEMPT and level not in ('value', 'sequence'):
            errors.append(f'state {name} has no sequence assertion')
        if name not in STATE_EXEMPT:
            for side in ('baseline', 'candidate'):
                if not record.get('observed_tests', {}).get(side):
                    errors.append(f'state {name} not observed on {side}')
    state_summary = state_behavior.get('summary', {})
    counted_levels = {
        'value': sum(1 for r in behavior_states.values() if r.get('level') == 'value'),
        'sequence': sum(1 for r in behavior_states.values() if r.get('level') == 'sequence'),
        'exempt': sum(1 for r in behavior_states.values() if r.get('level') == 'exempt'),
    }
    for key, value in counted_levels.items():
        if state_summary.get(key) != value:
            errors.append(f'state behavior summary {key}='
                          f'{state_summary.get(key)} does not match {value}')
    if state_summary.get('transitions_observed', 0) < 1:
        errors.append('state behavior map records no observed transitions')

    if errors:
        print('FAIL: PlasmaC decomposition coverage audit')
        for error in errors:
            print(f'  {error}')
        return 1
    covered = len(pins) - len(PIN_EXEMPT)
    reachable = len(states) - len(STATE_EXEMPT)
    for name in covered_out:
        print(f'NOTE: output pin {name} is covered but not value-asserted')
    print(f'PASS: coverage audit ({covered}/{len(pins)} pins: '
          f'{counted["asserted"]} asserted, {counted["covered"]} covered, '
          f'{counted["exempt"]} exempt; '
          f'{reachable}/{len(states)} states, '
          f'{len(divergences)} approved behavior divergences; '
          f'states {counted_levels["value"]} value / '
          f'{counted_levels["sequence"]} sequence / '
          f'{counted_levels["exempt"]} exempt; '
          f'transitions {state_summary.get("transitions_observed")}/'
          f'{state_summary.get("transitions_declared")} declared)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
