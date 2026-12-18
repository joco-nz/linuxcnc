#!/usr/bin/env python3
"""Aggregate gcov data from the baseline/candidate coverage scenarios.

The generated HAL C sources carry #line directives back to the .comp files, so
gcov reports line and branch coverage against the real component sources.
Results are aggregated per side and per .comp, with a state-alignment table
for the baseline state machine.
"""

import argparse
import gzip
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
DECOMP = HERE.parents[1]
ROOT = DECOMP.parents[1]
COMP_DIR = ROOT / 'src' / 'hal' / 'components'

BASELINE_MODULES = ['plasmac']
CANDIDATE_MODULES = [
    'plasma_arc', 'plasma_program', 'plasma_probe', 'plasma_torch',
    'plasma_pierce', 'plasma_thc', 'plasma_cut', 'plasma_recovery',
    'plasma_scribe', 'plasma_controller',
]

STATE_COMPONENTS = {
    'IDLE': ['plasma_controller'],
    'PROBE_HEIGHT': ['plasma_probe'],
    'PROBE_DOWN': ['plasma_probe'],
    'PROBE_UP': ['plasma_probe'],
    'ZERO_HEIGHT': ['plasma_probe'],
    'PIERCE_HEIGHT': ['plasma_pierce'],
    'TORCH_ON': ['plasma_torch'],
    'ARC_OK': ['plasma_torch'],
    'PIERCE_DELAY': ['plasma_pierce'],
    'PUDDLE_JUMP': ['plasma_pierce'],
    'CUT_HEIGHT': ['plasma_pierce'],
    'CUT_MODE_01': ['plasma_cut'],
    'CUT_MODE_2': ['plasma_cut'],
    'PAUSE_AT_END': ['plasma_cut'],
    'SAFE_HEIGHT': ['plasma_cut'],
    'MAX_HEIGHT': ['plasma_cut'],
    'END_CUT': ['plasma_cut'],
    'END_JOB': ['plasma_cut'],
    'TORCHPULSE': ['plasma_torch'],
    'PAUSED_MOTION': ['plasma_recovery'],
    'OHMIC_TEST': ['plasma_torch'],
    'PROBE_TEST': ['plasma_recovery'],
    'SCRIBING': ['plasma_scribe'],
    'CONSUMABLE_CHANGE_ON': ['plasma_recovery'],
    'CONSUMABLE_CHANGE_OFF': ['plasma_recovery'],
    'CUT_RECOVERY_ON': ['plasma_recovery'],
    'CUT_RECOVERY_OFF': ['plasma_recovery'],
    'DEBUG': [],
}


def state_names():
    text = (COMP_DIR / 'plasmac.comp').read_text()
    import re
    match = re.search(r'state_names\[\]\s*=\s*\{(.*?)\};', text, re.S)
    return re.findall(r'"([A-Z0-9_]+)"', match.group(1))


def state_regions():
    """Map each baseline state to its source-line region in the main switch."""
    text = (COMP_DIR / 'plasmac.comp').read_text().splitlines()
    import re
    switch_line = None
    for index, line in enumerate(text):
        if re.search(r'switch\s*\(\s*state\s*\)', line):
            switch_line = index + 1
            break
    cases = {}
    for index, line in enumerate(text):
        if switch_line and index + 1 < switch_line:
            continue
        match = re.match(r'\s*case\s+([A-Z0-9_]+)\s*:', line)
        if match and match.group(1) not in cases:
            cases[match.group(1)] = index + 1
    ordered = sorted(cases.items(), key=lambda item: item[1])
    regions = {}
    for position, (name, start) in enumerate(ordered):
        end = ordered[position + 1][1] if position + 1 < len(ordered) else start + 200
        regions[name] = (start, end)
    return regions


def run_gcov(gcno, gcda, source, work):
    tmp = work / 'obj'
    tmp.mkdir()
    shutil.copy(gcno, tmp / gcno.name)
    shutil.copy(gcda, tmp / gcda.name)
    links = work / 'src' / 'hal' / 'components'
    links.mkdir(parents=True)
    for comp in COMP_DIR.glob('*.comp'):
        (links / comp.name).symlink_to(comp)
    result = subprocess.run(
        ['gcov', '--json-format', '-b', '-c', '-o', str(tmp), str(source)],
        cwd=work, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f'gcov failed for {source.name}: {result.stderr[-500:]}')
    outputs = list(work.glob('*.gcov.json.gz'))
    if not outputs:
        raise RuntimeError(f'gcov produced no JSON for {source.name}')
    return json.loads(gzip.open(outputs[0], 'rt').read())


def merge(acc, comp, lines, branches):
    entry = acc.setdefault(comp, {'lines': {}, 'branches': {}})
    for number, count in lines.items():
        entry['lines'][number] = max(entry['lines'].get(number, 0), count)
    for number, (taken, total) in branches.items():
        old = entry['branches'].get(number, (0, total))
        entry['branches'][number] = (max(old[0], taken), total)


def summarize(acc):
    out = {}
    for comp, entry in sorted(acc.items()):
        total = len(entry['lines'])
        covered = sum(1 for count in entry['lines'].values() if count > 0)
        branch_total = sum(total for _taken, total in entry['branches'].values())
        branch_taken = sum(taken for taken, _total in entry['branches'].values())
        out[comp] = {
            'lines_total': total,
            'lines_covered': covered,
            'line_percent': round(100.0 * covered / total, 1) if total else 0.0,
            'branches_total': branch_total,
            'branches_taken': branch_taken,
            'branch_percent': round(100.0 * branch_taken / branch_total, 1)
                             if branch_total else 0.0,
        }
    return out


def uncovered_ranges(entry):
    numbers = sorted(n for n, count in entry['lines'].items() if count == 0)
    ranges = []
    for number in numbers:
        if ranges and number == ranges[-1][1] + 1:
            ranges[-1][1] = number
        else:
            ranges.append([number, number])
    return ranges


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--build', required=True)
    parser.add_argument('--gcda', required=True)
    parser.add_argument('--json', required=True)
    parser.add_argument('--md', required=True)
    args = parser.parse_args()
    build = Path(args.build)
    gcda_root = Path(args.gcda)

    gcno = {path.stem: path for path in (build / 'gcno').glob('*.gcno')}
    sources = {path.stem: path for path in (build / 'c').glob('*.c')}

    acc = {'baseline': {}, 'candidate': {}, 'component': {}}
    scenario_lines = {}
    runs = []
    specs = []
    for top in sorted(p for p in gcda_root.iterdir() if p.is_dir()):
        if top.name == 'component':
            for test_dir in sorted(p for p in top.iterdir() if p.is_dir()):
                specs.append((f'component:{test_dir.name}', 'component', test_dir))
        else:
            for side in ('baseline', 'candidate'):
                if (top / side).is_dir():
                    specs.append((top.name, side, top / side))
    for scenario, side, side_dir in specs:
        covered = {}
        for gcda in sorted(side_dir.rglob('*.gcda')):
            module = gcda.stem
            if module not in gcno or module not in sources:
                continue
            with tempfile.TemporaryDirectory(prefix='gcov-') as tmpname:
                work = Path(tmpname)
                data = run_gcov(gcno[module], gcda, sources[module], work)
            for entry in data.get('files', []):
                name = entry.get('file', '')
                if not name.endswith('.comp'):
                    continue
                comp = Path(name).name
                lines = {line['line_number']: line['count']
                         for line in entry.get('lines', [])
                         if line['count'] is not None}
                branches = {}
                for line in entry.get('lines', []):
                    edges = line.get('branches') or []
                    if edges:
                        branches[line['line_number']] = (
                            sum(1 for edge in edges if edge['count'] > 0),
                            len(edges))
                merge(acc[side], comp, lines, branches)
                covered.setdefault(comp, set()).update(
                    n for n, c in lines.items() if c > 0)
        scenario_lines[(scenario, side)] = covered
        runs.append((scenario, side))

    # Marginal new lines per scenario in run order.
    seen = {'baseline': {}, 'candidate': {}, 'component': {}}
    marginal = []
    for scenario, side in runs:
        for comp, lines in scenario_lines[(scenario, side)].items():
            before = seen[side].setdefault(comp, set())
            new = lines - before
            before.update(lines)
            marginal.append({'scenario': scenario, 'side': side,
                             'component': comp, 'new_lines': len(new)})

    summaries = {side: summarize(files) for side, files in acc.items()}
    comparison = []
    for comp in sorted(set(acc['candidate']) | set(acc['component'])):
        entries = [acc[side][comp] for side in ('candidate', 'component')
                   if comp in acc[side]]
        total = set()
        covered = set()
        for entry in entries:
            total.update(entry['lines'])
            covered.update(n for n, c in entry['lines'].items() if c > 0)
        comparison.append({
            'component': comp,
            'system_line_percent':
                summaries['candidate'].get(comp, {}).get('line_percent'),
            'component_line_percent':
                summaries['component'].get(comp, {}).get('line_percent'),
            'combined_line_percent':
                round(100.0 * len(covered) / len(total), 1) if total else 0.0,
        })
    regions = state_regions()
    alignment = []
    for name in state_names():
        if name not in STATE_COMPONENTS:
            continue
        start, end = regions.get(name, (0, 0))
        entry = acc['baseline'].get('plasmac.comp', {'lines': {}, 'branches': {}})
        region_lines = {n: c for n, c in entry['lines'].items()
                        if start <= n < end}
        region_total = len(region_lines)
        region_covered = sum(1 for c in region_lines.values() if c > 0)
        comps = STATE_COMPONENTS[name]
        cand_total = sum(summaries['candidate'].get(f'{c}.comp', {}).get('lines_total', 0)
                         for c in comps)
        cand_covered = sum(summaries['candidate'].get(f'{c}.comp', {}).get('lines_covered', 0)
                           for c in comps)
        alignment.append({
            'state': name,
            'baseline_region': [start, end],
            'baseline_line_percent': round(100.0 * region_covered / region_total, 1)
                                     if region_total else None,
            'candidate_components': comps,
            'candidate_component_line_percent': round(100.0 * cand_covered / cand_total, 1)
                                                if cand_total else None,
        })

    report = {
        'runs': [{'scenario': s, 'side': side} for s, side in runs],
        'summaries': summaries,
        'comparison': comparison,
        'alignment': alignment,
        'marginal': marginal,
        'uncovered': {
            side: {comp: uncovered_ranges(entry)
                   for comp, entry in files.items()}
            for side, files in acc.items()
        },
    }
    Path(args.json).write_text(json.dumps(report, indent=2) + '\n')

    lines = [
        '# Coverage report',
        '',
        'Generated by `tests/plasmac_decomp/coverage/measure/gcov_report.py`.',
        '',
        f"Scenarios: {len(set(s for s, _ in runs))} "
        f"({', '.join(sorted(set(s for s, _ in runs)))})",
        '',
        '## Per-file coverage',
        '',
        '| Side | Component | Lines | Line % | Branches | Branch % |',
        '| --- | --- | --- | --- | --- | --- |',
    ]
    for side in ('baseline', 'candidate', 'component'):
        for comp, data in summaries[side].items():
            lines.append(
                f"| {side} | `{comp}` | {data['lines_covered']}/"
                f"{data['lines_total']} | {data['line_percent']} | "
                f"{data['branches_taken']}/{data['branches_total']} | "
                f"{data['branch_percent']} |")
    lines += [
        '',
        '## Candidate system vs component-test coverage',
        '',
        '| Component | System line % | Component line % | Combined line % |',
        '| --- | --- | --- | --- |',
    ]
    for row in comparison:
        lines.append(
            f"| `{row['component']}` | {row['system_line_percent']} | "
            f"{row['component_line_percent']} | {row['combined_line_percent']} |")
    lines += [
        '',
        '## State alignment (baseline region vs candidate component-wide)',
        '',
        '| State | Baseline region | Baseline line % | Candidate component(s) | Candidate line % |',
        '| --- | --- | --- | --- | --- |',
    ]
    for row in alignment:
        lines.append(
            f"| {row['state']} | {row['baseline_region'][0]}-"
            f"{row['baseline_region'][1]} | {row['baseline_line_percent']} | "
            f"{', '.join(row['candidate_components']) or '-'} | "
            f"{row['candidate_component_line_percent']} |")
    lines += [
        '',
        '## Scenario marginal coverage',
        '',
        '| Scenario | Side | Component | New lines |',
        '| --- | --- | --- | --- |',
    ]
    for row in marginal:
        if row['new_lines']:
            lines.append(f"| {row['scenario']} | {row['side']} | "
                         f"`{row['component']}` | {row['new_lines']} |")
    lines += ['', '## Uncovered line ranges', '']
    for side in ('baseline', 'candidate', 'component'):
        for comp, ranges in report['uncovered'][side].items():
            text = ', '.join(f'{a}-{b}' if a != b else str(a) for a, b in ranges)
            lines.append(f'- {side} `{comp}`: {text or "none"}')
    Path(args.md).write_text('\n'.join(lines) + '\n')
    print(f'Wrote {args.json} and {args.md}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
