#!/usr/bin/env python3
"""Generate the per-pin behavior map for the PlasmaC baseline contract.

Every baseline plasmac.* pin is classified by the strongest evidence the
automated tests provide: exact sampler comparison, asserted checkpoint value,
predicate wait, HAL show, stimulus/wiring, or manifest-only.  The output makes
"covered" (the pin appears somewhere) distinguishable from "asserted" (a test
checks its value).
"""

import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DECOMP = HERE.parent
ROOT = DECOMP.parents[1]
BASELINE_PINS = DECOMP / 'compat' / 'pins.baseline'
OVERRIDES = HERE / 'pin_behavior_overrides.json'
TEST_UI = DECOMP / 'system' / 'qtplasmac' / 'common' / 'test-ui.hal'
TEST_UI_PY = DECOMP / 'system' / 'qtplasmac' / 'common' / 'test-ui.py'
CHECKS = DECOMP / 'system' / 'qtplasmac' / 'common' / 'checks.py'

PIN_RE = re.compile(r'plasmac\.[a-z0-9][a-z0-9-]*')
SOURCES = {'.hal', '.py', '.sh', '.ngc', '.comp'}
EXEMPT = {
    'plasmac.time': 'halcompile automatic function timing pin',
    'plasmac.tmax-increased': 'halcompile automatic timing-counter pin',
}
ASSERTING = {'sampler', 'assert', 'noop'}


def baseline_pins():
    """Return (name, type, direction) for every baseline pin."""
    pins = []
    for line in BASELINE_PINS.read_text().splitlines():
        if line.strip():
            name, typ, direction = line.split()
            pins.append((name, typ, direction))
    return pins


def test_sources():
    """Yield (relative path, text) for every test source that can name a pin."""
    for path in sorted(DECOMP.rglob('*')):
        if not path.is_file() or path.suffix not in SOURCES:
            continue
        rel = path.relative_to(DECOMP)
        if rel.parts[0] in ('compat', 'coverage'):
            continue
        if '__pycache__' in rel.parts:
            continue
        yield rel.as_posix(), path.read_text(errors='ignore')


def checkpoint_pins():
    """Return the pins recorded at scenario checkpoints."""
    if not TEST_UI_PY.exists():
        return set()
    text = TEST_UI_PY.read_text()
    match = re.search(r'CHECKPOINT_PINS\s*=\s*\[(.*?)\]', text, re.S)
    return set(PIN_RE.findall(match.group(1))) if match else set()


def collect(baseline_names):
    """Scan the test sources and collect evidence kinds per pin."""
    evidence = {}
    checkpoints = checkpoint_pins()
    asserted_in_checks = set(PIN_RE.findall(CHECKS.read_text())) if CHECKS.exists() else set()
    for rel, text in test_sources():
        found = {}
        has_setter = 'set_pins(' in text or 'set_pin(' in text
        for pin in PIN_RE.findall(text):
            found.setdefault(pin, set()).add('reference')
        for line in text.splitlines():
            stripped = line.strip()
            if stripped.startswith('net '):
                for pin in PIN_RE.findall(line):
                    found.setdefault(pin, set()).add('net')
            if 'show pin' in line:
                for pin in PIN_RE.findall(line):
                    found.setdefault(pin, set()).add('show')
            if 'sampler.' in line and stripped.startswith('net '):
                for pin in PIN_RE.findall(line):
                    found.setdefault(pin, set()).add('sampler')
                # Sampler nets may name the signal (plasmac:foo) instead of
                # the pin (plasmac.foo).
                for signal in re.findall(r'plasmac:([a-z0-9-]+)', line):
                    pin = f'plasmac.{signal}'
                    if pin in baseline_names:
                        found.setdefault(pin, set()).add('sampler')
            if re.search(r'wait_pin\s*\(', line):
                for pin in PIN_RE.findall(line):
                    found.setdefault(pin, set()).add('wait')
            if re.search(r'(setp|set_pin|set_p)\b', line):
                for pin in PIN_RE.findall(line):
                    found.setdefault(pin, set()).add('stimulus')
            if has_setter and re.search(
                    r"['\"]plasmac\.[a-z0-9-]+['\"]\s*:", line):
                for pin in PIN_RE.findall(line):
                    found.setdefault(pin, set()).add('stimulus')
        for pin, kinds in list(found.items()):
            if pin.endswith('-mirror') and pin[:-len('-mirror')] in baseline_names:
                found.setdefault(pin[:-len('-mirror')], set()).add('mirror')
            for kind in kinds:
                if kind == 'reference':
                    continue
                evidence.setdefault(pin, {}).setdefault(kind, set()).add(rel)
    for pin in checkpoints:
        evidence.setdefault(pin, {}).setdefault('checkpoint', set()).add(
            'system/qtplasmac/common/test-ui.py')
    for pin in asserted_in_checks:
        evidence.setdefault(pin, {}).setdefault('assert', set()).add(
            'system/qtplasmac/common/checks.py')
    return evidence


def load_overrides():
    """Load curated classifications that scanners cannot infer."""
    if not OVERRIDES.exists():
        return {}
    return json.loads(OVERRIDES.read_text()).get('pins', {})


def build():
    """Build the complete pin behavior map and its summary."""
    baseline_names = {name for name, _typ, _dir in baseline_pins()}
    evidence = collect(baseline_names)
    overrides = load_overrides()
    pins = {}
    for name, typ, direction in baseline_pins():
        kinds = evidence.get(name, {})
        kinds.setdefault('manifest', set()).add('compat/pins.baseline')
        records = []
        for kind in sorted(kinds):
            for source in sorted(kinds[kind]):
                records.append({'kind': kind, 'source': source})
        override = overrides.get(name, {})
        for record in override.get('evidence', []):
            if record not in records:
                records.append(record)
        if name in EXEMPT:
            status = 'exempt'
        elif override.get('status'):
            status = override['status']
        elif any(record['kind'] in ASSERTING for record in records):
            status = 'asserted'
        else:
            status = 'covered'
        pins[name] = {
            'type': typ,
            'direction': direction,
            'status': status,
            'evidence': records,
        }
    summary = {
        'pins': len(pins),
        'asserted': sum(1 for p in pins.values() if p['status'] == 'asserted'),
        'covered': sum(1 for p in pins.values() if p['status'] == 'covered'),
        'exempt': sum(1 for p in pins.values() if p['status'] == 'exempt'),
        'asserted_out': sum(1 for p in pins.values()
                            if p['status'] == 'asserted' and p['direction'] == 'OUT'),
        'asserted_in': sum(1 for p in pins.values()
                           if p['status'] == 'asserted' and p['direction'] == 'IN'),
    }
    return {'summary': summary, 'pins': pins}


def markdown(data):
    """Render the pin behavior map as a Markdown table."""
    lines = [
        '# Pin behavior map',
        '',
        'Generated by `tests/plasmac_decomp/coverage/gen_pin_map.py`; do not hand-edit.',
        '',
        f"Summary: {data['summary']['pins']} pins, "
        f"{data['summary']['asserted']} asserted "
        f"({data['summary']['asserted_in']} IN, {data['summary']['asserted_out']} OUT), "
        f"{data['summary']['covered']} covered, {data['summary']['exempt']} exempt.",
        '',
        '| Pin | Type | Dir | Status | Evidence |',
        '| --- | --- | --- | --- | --- |',
    ]
    for name, record in sorted(data['pins'].items()):
        evidence = ', '.join(
            f"{item['kind']}:{item['source']}" for item in record['evidence'])
        lines.append(
            f"| `{name}` | {record['type']} | {record['direction']} | "
            f"{record['status']} | {evidence} |")
    lines.append('')
    return '\n'.join(lines)


def main(argv):
    """Write the JSON and Markdown behavior maps."""
    out_json = Path(argv[1]) if len(argv) > 1 else HERE / 'pin_behavior.json'
    out_md = Path(argv[2]) if len(argv) > 2 else HERE / 'pin_behavior.md'
    data = build()
    out_json.write_text(json.dumps(data, indent=2) + '\n')
    out_md.write_text(markdown(data))
    print(f"Wrote {out_json} and {out_md}")
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
