#!/usr/bin/env python3
"""Verify the documented C10 example is exactly the stock config plus the
documented controller substitutions."""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
CFG = ROOT / 'configs' / 'sim' / 'qtplasmac'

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


def compare(name, expected, actual):
    if expected != actual:
        import difflib
        diff = ''.join(difflib.unified_diff(
            expected.splitlines(True), actual.splitlines(True),
            fromfile=f'expected {name}', tofile=f'actual {name}'))
        print(f'FAIL: {name} differs from the documented transformation')
        print(diff[-3000:])
        return False
    return True


def main():
    ok = True
    stock = (CFG / 'qtplasmac_metric.hal').read_text()
    expected = stock.replace('loadrt plasmac\n', CANDIDATE_LOADS + '\n', 1)
    expected = expected.replace('addf plasmac servo-thread\n',
                                'source ./qtplasmac_c10_links.hal\n', 1)
    ok &= compare('qtplasmac_metric_c10.hal', expected,
                  (CFG / 'qtplasmac_metric_c10.hal').read_text())

    inc = (CFG / 'qtplasmac_metric_ini.inc').read_text()
    for old, new in [
            ('PARAMETER_FILE          = metric_parameters.txt',
             'PARAMETER_FILE          = metric_c10_parameters.txt'),
            ('POSITION_FILE           = metric_position.txt',
             'POSITION_FILE           = metric_c10_position.txt'),
            ('MACHINE                 = qtplasmac-metric',
             'MACHINE                 = qtplasmac-metric-c10'),
            ('HALFILE = ./qtplasmac_metric.hal',
             'HALFILE = ./qtplasmac_metric_c10.hal')]:
        inc = inc.replace(old, new, 1)
    ok &= compare('qtplasmac_metric_c10_ini.inc', inc,
                  (CFG / 'qtplasmac_metric_c10_ini.inc').read_text())

    launcher = (CFG / 'qtplasmac_l_metric.ini').read_text()
    launcher = launcher.replace(
        'MDI_HISTORY_FILE        = metric_mdi_history.txt',
        'MDI_HISTORY_FILE        = metric_c10_mdi_history.txt', 1)
    launcher = launcher.replace('#INCLUDE qtplasmac_metric_ini.inc',
                                '#INCLUDE qtplasmac_metric_c10_ini.inc', 1)
    ok &= compare('qtplasmac_l_metric_c10.ini', launcher,
                  (CFG / 'qtplasmac_l_metric_c10.ini').read_text())

    if ok:
        print('PASS: C10 example matches the documented stock-config diff')
        return 0
    return 1


if __name__ == '__main__':
    sys.exit(main())
