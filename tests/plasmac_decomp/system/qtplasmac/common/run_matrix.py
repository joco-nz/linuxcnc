#!/usr/bin/env python3
"""Run one baseline-vs-candidate system scenario from the T matrix."""

import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
QT_ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import checks
import compare_system


SCENARIOS = {
    'T01': ('t01', 40),
    'T02': ('t02', 40),
    'T03': ('t03', 40),
    'T04': ('t04', 40),
    'T05': ('t05', 40),
    'T06': ('t06', 40),
    'T07': ('t07', 50),
    'T08': ('t08', 40),
    'T09': ('t09', 40),
    'T10': ('t10', 40),
    'T11': ('t11', 50),
    'T12': ('t12', 50),
    'T13': ('t13', 50),
    'T14': ('t14', 40),
    'T15': ('t15', 80),
    'T16': ('t16', 50),
    'T17': ('t17', 50),
    'T18': ('t18', 50),
    'T19': ('t19', 90),
}


def run_side(side, scenario, tmp, timeout):
    cfgdir = QT_ROOT / side
    trace = tmp / f'{side}.jsonl'
    sampler = tmp / f'{side}.sampler'
    log = tmp / f'{side}.log'
    env = os.environ.copy()
    env['PLASMAC_SCENARIO'] = scenario
    env['PLASMAC_TRACE'] = str(trace)
    env['PLASMAC_SAMPLER_TRACE'] = str(sampler)
    gcov_root = os.environ.get('PLASMAC_GCOV_ROOT')
    if gcov_root:
        env['GCOV_PREFIX'] = os.path.join(gcov_root, scenario, side)
        env['GCOV_PREFIX_STRIP'] = '0'
    varfile = cfgdir / 'test.var'
    if varfile.exists():
        varfile.unlink()
    with open(log, 'w', encoding='utf-8') as out:
        proc = subprocess.run(
            ['linuxcnc', '-r', 'test.ini'],
            cwd=str(cfgdir), env=env, stdout=out, stderr=subprocess.STDOUT,
            timeout=timeout)
    for cleanup in (cfgdir / 'test.var', cfgdir / 'test.var.bak'):
        if cleanup.exists():
            cleanup.unlink()
    return proc.returncode, trace, sampler, log


def main(argv):
    if len(argv) != 2:
        print(f'usage: {argv[0]} Txx', file=sys.stderr)
        return 2
    tag = argv[1].upper()
    if tag not in SCENARIOS:
        print(f'unknown matrix scenario {tag}', file=sys.stderr)
        return 2
    scenario, timeout = SCENARIOS[tag]
    errors = []
    with tempfile.TemporaryDirectory(prefix=f'plasmac-{tag}-') as tmpname:
        tmp = Path(tmpname)
        results = {}
        for side in ('baseline', 'candidate'):
            try:
                rc, trace, sampler, log = run_side(side, scenario, tmp, timeout)
            except subprocess.TimeoutExpired:
                errors.append(f'{side} LinuxCNC run timed out')
                continue
            results[side] = (rc, trace, sampler, log)
            if rc != 0:
                log_tail = log.read_text(errors='replace')[-2000:]
                errors.append(f'{side} LinuxCNC exited with {rc}:\n{log_tail}')
        if not errors:
            base = results['baseline']
            cand = results['candidate']
            errors.extend(compare_system.compare_sampler(base[2], cand[2]))
            coverage_file = os.environ.get('PLASMAC_COVERAGE_FILE')
            if coverage_file:
                import json
                for side, result in (('baseline', base), ('candidate', cand)):
                    try:
                        cols, _ = compare_system.read_sampler(result[2])
                        states = cols['state']
                        _events, checkpoints = checks.load_trace(result[1])
                        checkpoint_states = {
                            name: values.get('plasmac.state-out')
                            for name, values in checkpoints.items()
                        }
                        with open(coverage_file, 'a', encoding='utf-8') as stream:
                            stream.write(json.dumps({
                                'test': tag,
                                'side': side,
                                'states': states,
                                'transitions': [
                                    [a, b] for a, b in zip(states, states[1:])],
                                'checkpoints': checkpoint_states,
                            }) + '\n')
                    except Exception:
                        pass
            try:
                b_events, b_cp = checks.load_trace(base[1])
                c_events, c_cp = checks.load_trace(cand[1])
                validator = checks.CHECKS.get(tag)
                if validator:
                    errors.extend(validator(b_events, b_cp, c_events, c_cp))
            except Exception as exc:
                errors.append(f'trace check failed: {exc}')
    if errors:
        print(f'FAIL: {tag}')
        for error in errors:
            print(f'  {error}')
        return 1
    print(f'PASS: {tag} baseline/candidate system differential')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
