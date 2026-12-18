#!/usr/bin/env python3
"""Run a baseline-vs-candidate drop-in test using the real QtPlasmaC HAL netlist.

The real `configs/sim/qtplasmac/qtplasmac_metric.hal` is copied verbatim for
the baseline.  For the candidate only the controller loadrt/addf lines are
replaced by C1-C9 + C10 and the generated component link file; every net,
setp, and other HAL statement remains byte-identical to the real netlist.
"""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
QT_ROOT = HERE.parent / 'qtplasmac'
COMMON = QT_ROOT / 'common'
CONFIGS = ROOT / 'configs' / 'sim' / 'qtplasmac'
GEN_LINKS = ROOT / 'tests' / 'plasmac_decomp' / 'common' / 'gen_c10_links.py'

sys.path.insert(0, str(COMMON))
import checks
import compare_system

CANDIDATE_LOADS = '''loadrt plasma_arc names=arc
loadrt plasma_program names=program
loadrt plasma_probe names=probe
loadrt plasma_torch names=torch
loadrt plasma_pierce names=pierce
loadrt plasma_thc names=thc
loadrt plasma_cut names=cut
loadrt plasma_recovery names=recovery
loadrt plasma_scribe names=scribe
loadrt plasma_controller names=plasmac'''


def write_postgui(path):
    """Write the headless I/O HAL used in place of the Qt post-GUI file."""
    path.write_text(f'''# Headless drop-in test I/O for the real QtPlasmaC HAL netlist.
loadusr -Wn sim-torch sim-torch
loadusr -Wn sensor-sim python3 {COMMON / 'sensor_sim.py'}
loadrt sampler depth=65536 cfg=ssbbbbbbbbbbbbbbbbbbb
source {COMMON / 'plasmac_params.hal'}
source {COMMON / 'sampler_setup.hal'}
net plasmac:torch-on => sim-torch.start sensor-sim.torch-on-in
net plasmac:cut-volts plasmac.cut-volts => sim-torch.voltage-in
net sim:torch-volts sim-torch.voltage-out => sensor-sim.torch-voltage-in
net plasmac:axis-position => sensor-sim.z-position-in
net sim:float sensor-sim.float-out => db_float.in
net sim:ohmic sensor-sim.ohmic-out => db_ohmic.in
net sim:breakaway sensor-sim.breakaway-out => db_breakaway.in
net sim:arc-ok-in sensor-sim.arc-ok-out => db_arc-ok.in
net sim:arc-voltage sensor-sim.arc-voltage-out => plasmac.arc-voltage-in
''')


def write_ini(path, side, hal_path, postgui_path, extra_hal=()):
    """Write a headless INI from the real QtPlasmaC metric include."""
    inc = (CONFIGS / 'qtplasmac_metric_ini.inc').read_text()
    # Drop the GUI-oriented sections and point all paths at the test fixture.
    inc = inc.replace('''[FILTER]
PROGRAM_EXTENSION       = .ngc,.nc,.tap GCode File (*.ngc, *.nc, *.tap)
ngc                     = qtplasmac_gcode
nc                      = qtplasmac_gcode
tap                     = qtplasmac_gcode

''', '')
    lines = []
    for line in inc.splitlines():
        if line.startswith('PARAMETER_FILE'):
            line = 'PARAMETER_FILE = test.var'
        elif line.startswith('SUBROUTINE_PATH'):
            line = f'SUBROUTINE_PATH = {COMMON}:{ROOT / "nc_files"}'
        elif line.startswith('USER_M_PATH'):
            line = (f'USER_M_PATH = {ROOT / "nc_files" / "examples" / "plasmac" / "m_files"}:'
                    f'{ROOT / "nc_files" / "plasmac" / "m_files"}')
        elif line.startswith('TOOL_TABLE'):
            line = f'TOOL_TABLE = {CONFIGS / "metric_tool.tbl"}'
        elif line.startswith('POSITION_FILE'):
            line = 'POSITION_FILE = test.pos'
        elif line.startswith('MACHINE '):
            line = f'MACHINE = qtplasmac-dropin-{side}'
        elif line.startswith('HALFILE'):
            line = f'HALFILE = {hal_path}'
            for item in extra_hal:
                line += f'\nHALFILE = {item}'
            line += f'\nHALFILE = {postgui_path}'
        elif line.startswith('POSTGUI_HALFILE'):
            continue
        lines.append(line)
    inc = '\n'.join(lines) + '\n'
    display = f'''[DISPLAY]
DISPLAY = {COMMON / 'test-ui.py'}
POSITION_OFFSET = RELATIVE
POSITION_FEEDBACK = ACTUAL
MAX_FEED_OVERRIDE = 1.5
DEFAULT_LINEAR_VELOCITY = 100
MIN_LINEAR_VELOCITY = 1
MAX_LINEAR_VELOCITY = 350
INCREMENTS = 10, 1, .1, .01, .001
PROGRAM_PREFIX = {COMMON}
INTRO_TIME = 0

'''
    path.write_text(display + inc)


def prepare(tmp, side):
    """Create one side's config directory, HAL and INI."""
    cfg = tmp / side
    cfg.mkdir()
    real_hal = (CONFIGS / 'qtplasmac_metric.hal').read_text()
    # hal_manualtoolchange launches a Tk window; drop only that GUI helper for
    # the headless harness.  All controller nets/setps remain unchanged.
    real_hal = real_hal.replace(
        'loadusr -W hal_manualtoolchange\n',
        '# headless drop-in: GUI manualtoolchange helper omitted\n', 1)
    example_hal = os.environ.get('PLASMAC_DROPIN_CANDIDATE_HAL')
    extra_hal = []
    if side == 'baseline':
        hal = real_hal
    elif example_hal:
        # Load a documented C10 config verbatim (apart from the Tk tool-change
        # helper).  Copy files it sources next to it so relative paths work.
        source = Path(example_hal)
        hal = source.read_text().replace(
            'loadusr -W hal_manualtoolchange\n',
            '# headless drop-in: GUI manualtoolchange helper omitted\n', 1)
        for line in hal.splitlines():
            if line.startswith('source '):
                dependency = (source.parent /
                              line.split(None, 1)[1].strip()).resolve()
                if dependency.exists():
                    shutil.copy(dependency, cfg / dependency.name)
        comp_hal = source.parent / 'qtplasmac_comp.hal'
        if comp_hal.exists():
            shutil.copy(comp_hal, cfg / comp_hal.name)
            extra_hal.append(cfg / comp_hal.name)
    else:
        hal = real_hal.replace('loadrt plasmac\n', CANDIDATE_LOADS + '\n', 1)
        links = cfg / 'candidate_links.hal'
        subprocess.run(
            [sys.executable, str(GEN_LINKS), '--thread', 'servo-thread',
             str(links)], check=True, stdout=subprocess.DEVNULL)
        hal = hal.replace(
            'addf motion-controller servo-thread\n',
            f'addf motion-controller servo-thread\nsource {links}\n', 1)
        hal = hal.replace('addf plasmac servo-thread\n', '', 1)
    hal_path = cfg / 'qtplasmac_metric.hal'
    hal_path.write_text(hal)
    postgui = cfg / 'dropin_postgui.hal'
    write_postgui(postgui)
    ini = cfg / 'test.ini'
    write_ini(ini, side, hal_path, postgui, extra_hal)
    return cfg


def run_side(tmp, side, timeout=50):
    """Run one side and return (rc, trace, sampler, log) paths."""
    cfg = prepare(tmp, side)
    trace = tmp / f'{side}.jsonl'
    sampler = tmp / f'{side}.sampler'
    log = tmp / f'{side}.log'
    env = os.environ.copy()
    env['PLASMAC_SCENARIO'] = 'dropin'
    env['PLASMAC_TRACE'] = str(trace)
    env['PLASMAC_SAMPLER_TRACE'] = str(sampler)
    gcov_root = os.environ.get('PLASMAC_GCOV_ROOT')
    if gcov_root:
        env['GCOV_PREFIX'] = os.path.join(gcov_root, 'dropin', side)
        env['GCOV_PREFIX_STRIP'] = '0'
    with open(log, 'w', encoding='utf-8') as out:
        proc = subprocess.run(
            ['linuxcnc', '-r', 'test.ini'], cwd=str(cfg), env=env,
            stdout=out, stderr=subprocess.STDOUT, timeout=timeout)
    return proc.returncode, trace, sampler, log


def main():
    """Run both sides, compare traces and apply the drop-in checks."""
    errors = []
    with tempfile.TemporaryDirectory(prefix='plasmac-dropin-') as tmpname:
        tmp = Path(tmpname)
        results = {}
        for side in ('baseline', 'candidate'):
            try:
                rc, trace, sampler, log = run_side(tmp, side)
            except subprocess.TimeoutExpired:
                errors.append(f'{side} drop-in LinuxCNC run timed out')
                continue
            results[side] = (rc, trace, sampler, log)
            if rc != 0:
                tail = log.read_text(errors='replace')[-3000:]
                errors.append(f'{side} drop-in run exited with {rc}:\n{tail}')
        if not errors:
            base = results['baseline']
            cand = results['candidate']
            errors.extend(compare_system.compare_sampler(base[2], cand[2]))
            try:
                b_events, b_cp = checks.load_trace(base[1])
                c_events, c_cp = checks.load_trace(cand[1])
                errors.extend(checks.check_dropin(b_events, b_cp,
                                                 c_events, c_cp))
            except Exception as exc:
                errors.append(f'drop-in trace check failed: {exc}')
    if errors:
        print('FAIL: DROPIN')
        for error in errors:
            print(f'  {error}')
        return 1
    print('PASS: real QtPlasmaC HAL drop-in differential')
    return 0


if __name__ == '__main__':
    sys.exit(main())
