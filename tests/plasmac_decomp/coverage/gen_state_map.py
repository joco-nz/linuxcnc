#!/usr/bin/env python3
"""Generate the per-state behavior map for the PlasmaC baseline contract.

For every state it records which matrix tests observe it on each side, the
observed inbound/outbound transitions, checkpoints captured while in the
state that are actually referenced by checks.py, the owning component's unit
tests, and the measured line coverage of the baseline region and candidate
component.
"""

import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DECOMP = HERE.parent
ROOT = DECOMP.parents[1]
BASELINE_COMP = ROOT / 'src' / 'hal' / 'components' / 'plasmac.comp'
OBSERVED = HERE / 'observed_states.jsonl'
COVERAGE = HERE / 'measure' / 'coverage.json'
CHECKS = DECOMP / 'system' / 'qtplasmac' / 'common' / 'checks.py'
COMPONENT_TESTS = DECOMP / 'component'

STATE_COMPONENTS = {
    'IDLE': ['plasmac'], 'PROBE_HEIGHT': ['probe'], 'PROBE_DOWN': ['probe'],
    'PROBE_UP': ['probe'], 'ZERO_HEIGHT': ['probe'],
    'PIERCE_HEIGHT': ['pierce'], 'TORCH_ON': ['torch'], 'ARC_OK': ['torch'],
    'PIERCE_DELAY': ['pierce'], 'PUDDLE_JUMP': ['pierce'],
    'CUT_HEIGHT': ['pierce'], 'CUT_MODE_01': ['cut'], 'CUT_MODE_2': ['cut'],
    'PAUSE_AT_END': ['cut'], 'SAFE_HEIGHT': ['cut'], 'MAX_HEIGHT': ['cut'],
    'END_CUT': ['cut'], 'END_JOB': ['cut'], 'TORCHPULSE': ['torch'],
    'PAUSED_MOTION': ['recovery'], 'OHMIC_TEST': ['torch'],
    'PROBE_TEST': ['recovery'], 'SCRIBING': ['scribe'],
    'CONSUMABLE_CHANGE_ON': ['recovery'],
    'CONSUMABLE_CHANGE_OFF': ['recovery'],
    'CUT_RECOVERY_ON': ['recovery'], 'CUT_RECOVERY_OFF': ['recovery'],
    'DEBUG': [],
}
TEST_DIRS = {
    'plasmac': 'controller', 'arc': 'arc', 'program': 'program',
    'probe': 'probe', 'torch': 'torch', 'pierce': 'pierce', 'thc': 'thc',
    'cut': 'cut', 'recovery': 'recovery', 'scribe': 'scribe',
}
EXEMPT = {'DEBUG': 'no assignment to DEBUG exists in the baseline state machine'}


def state_names():
    """Return the baseline state names in numeric order."""
    text = BASELINE_COMP.read_text()
    match = re.search(r'static const char \*state_names\[\]\s*=\s*\{(.*?)\};',
                      text, re.S)
    return re.findall(r'"([A-Z0-9_]+)"', match.group(1))


def strip_code(line):
    """Remove comments and string literals before brace/regex parsing."""
    line = line.split('//', 1)[0]
    return re.sub(r'"[^"]*"', '""', line)


def declared_transitions():
    """Parse state assignments at the top level of the main switch(state)."""
    lines = BASELINE_COMP.read_text().splitlines()
    switch = None
    for index, line in enumerate(lines):
        if re.search(r'switch\s*\(\s*state\s*\)', line):
            switch = index
            break
    transitions = set()
    if switch is None:
        return transitions
    depth = 0
    current = None
    for line in lines[switch:]:
        code = strip_code(line)
        match = re.match(r'\s*case\s+([A-Z0-9_]+)\s*:', code)
        if depth == 1 and match:
            current = match.group(1)
        if current:
            for dest in re.findall(r'\bstate\s*=\s*([A-Z][A-Z0-9_]+)\s*;', code):
                transitions.add((current, dest))
        depth += code.count('{') - code.count('}')
    return transitions


def load_observed():
    """Load observed states, transitions and checkpoint states per side."""
    data = {}
    for line in OBSERVED.read_text().splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        side = record['side']
        entry = data.setdefault(side, {
            'states': {}, 'transitions': set(), 'checkpoints': []})
        for state in record['states']:
            entry['states'].setdefault(int(state), set()).add(record['test'])
        for src, dst in record.get('transitions', []):
            entry['transitions'].add((int(src), int(dst)))
        for name, state in record.get('checkpoints', {}).items():
            if state is not None:
                entry['checkpoints'].append(
                    (record['test'], name, int(state)))
    return data


def unit_tests(components):
    """List the component test directories for the owning components."""
    tests = []
    for component in components:
        directory = COMPONENT_TESTS / TEST_DIRS.get(component, component)
        if directory.is_dir():
            tests.extend(sorted(
                f'component/{TEST_DIRS.get(component, component)}/{path.name}'
                for path in directory.iterdir() if path.is_dir()))
    return tests


def coverage_alignment():
    """Load the measured baseline/candidate coverage rows, if present."""
    if not COVERAGE.exists():
        return {}
    data = json.loads(COVERAGE.read_text())
    return {row['state']: row for row in data.get('alignment', [])}


def build():
    """Build the complete state behavior map and its summary."""
    names = state_names()
    observed = load_observed()
    declared = declared_transitions()
    alignment = coverage_alignment()
    asserted_names = set(re.findall(r"'([a-z0-9_]+)'", CHECKS.read_text()))
    transitions = observed.get('baseline', {}).get('transitions', set())
    states = {}
    for number, name in enumerate(names):
        checkpoints = []
        for test, cp_name, state in observed.get('baseline', {}).get(
                'checkpoints', []):
            if state == number and cp_name in asserted_names:
                checkpoints.append({'test': test, 'checkpoint': cp_name})
        inbound = sorted(str(a) for a, b in transitions if b == number)
        outbound = sorted(str(b) for a, b in transitions if a == number)
        declared_out = sorted(
            dst for src, dst in declared
            if src == name and names.index(dst) != number)
        if name in EXEMPT:
            level = 'exempt'
        elif checkpoints:
            level = 'value'
        else:
            level = 'sequence'
        align = alignment.get(name, {})
        states[name] = {
            'number': number,
            'owner': ','.join(STATE_COMPONENTS.get(name, [])) or '-',
            'level': level,
            'observed_tests': {
                side: sorted(observed.get(side, {}).get('states', {}).get(
                    number, []))
                for side in ('baseline', 'candidate')},
            'asserted_checkpoints': checkpoints,
            'inbound': inbound,
            'outbound': outbound,
            'declared_unobserved': sorted(set(declared_out) - set(outbound)),
            'unit_tests': unit_tests(STATE_COMPONENTS.get(name, [])),
            'baseline_region_percent': align.get('baseline_line_percent'),
            'candidate_component_percent':
                align.get('candidate_component_line_percent'),
        }
    unobserved = sorted(f'{src} -> {dst}' for src, dst in declared
                        if (names.index(src), names.index(dst))
                        not in transitions)
    summary = {
        'states': len(states),
        'value': sum(1 for v in states.values() if v['level'] == 'value'),
        'sequence': sum(1 for v in states.values() if v['level'] == 'sequence'),
        'exempt': sum(1 for v in states.values() if v['level'] == 'exempt'),
        'transitions_observed': len(transitions),
        'transitions_declared': len(declared),
        'transitions_unobserved': len(unobserved),
    }
    return {'summary': summary, 'states': states,
            'unobserved_transitions': unobserved}


def markdown(data):
    """Render the state behavior map as Markdown."""
    lines = [
        '# State behavior map',
        '',
        'Generated by `tests/plasmac_decomp/coverage/gen_state_map.py`; do not hand-edit.',
        '',
        f"Summary: {data['summary']['states']} states, "
        f"{data['summary']['value']} value-asserted, "
        f"{data['summary']['sequence']} sequence-asserted, "
        f"{data['summary']['exempt']} exempt; "
        f"{data['summary']['transitions_observed']}/"
        f"{data['summary']['transitions_declared']} declared transitions observed.",
        '',
        'Declared transitions are parsed from `state = ...` assignments in the',
        'baseline main switch.  "Unobserved" means not seen in the recorded',
        'matrix traces, which sample at the servo period; it is a path-coverage',
        'backlog, not proof that a transition is unreachable.',
        '',
        '| # | State | Level | Owner | Asserted checkpoints | In | Out | '
        'Unobserved declared out | Unit tests | Baseline % | Candidate % |',
        '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |',
    ]
    for name, record in data['states'].items():
        cps = ', '.join(f"{c['test']}:{c['checkpoint']}"
                        for c in record['asserted_checkpoints']) or '-'
        lines.append(
            f"| {record['number']} | {name} | {record['level']} | "
            f"{record['owner']} | {cps} | "
            f"{', '.join(record['inbound']) or '-'} | "
            f"{', '.join(record['outbound']) or '-'} | "
            f"{', '.join(record['declared_unobserved']) or '-'} | "
            f"{len(record['unit_tests'])} | "
            f"{record['baseline_region_percent']} | "
            f"{record['candidate_component_percent']} |")
    lines += ['', '## Declared transitions not observed', '']
    for item in data['unobserved_transitions']:
        lines.append(f'- {item}')
    lines.append('')
    return '\n'.join(lines)


def main(argv):
    """Write the JSON and Markdown state maps."""
    out_json = Path(argv[1]) if len(argv) > 1 else HERE / 'state_behavior.json'
    out_md = Path(argv[2]) if len(argv) > 2 else HERE / 'state_behavior.md'
    data = build()
    out_json.write_text(json.dumps(data, indent=2) + '\n')
    out_md.write_text(markdown(data))
    print(f'Wrote {out_json} and {out_md}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
