#!/usr/bin/env python3
"""Scenario-specific assertions for the T01-T16 system test matrix."""

import json
import math


def load_trace(path):
    events = []
    checkpoints = {}
    with open(path, encoding='utf-8') as stream:
        for line in stream:
            record = json.loads(line)
            if record.get('type') == 'event':
                events.append(record)
            elif record.get('type') == 'checkpoint':
                checkpoints[record['name']] = record['values']
    return events, checkpoints


def event_names(events):
    return [event['name'] for event in events]


def expect(condition, message, errors):
    if not condition:
        errors.append(message)


def approx(a, b, abs_tol=0.0, rel_tol=0.0):
    if a is None or b is None:
        return False
    return math.isclose(float(a), float(b), abs_tol=abs_tol, rel_tol=rel_tol)


def check_t01(base_events, base_cp, cand_events, cand_cp):
    errors = []
    required = ['power_on_done', 'program_idle', 'program_running',
                'program_paused', 'program_resumed', 'program_done',
                'machine_off', 'machine_on_again']
    cand_names = event_names(cand_events)
    for name in required:
        expect(name in cand_names, f'T01 missing event {name}', errors)
    for cp_name in ('machine_off', 'machine_on_again'):
        expect(cp_name in cand_cp, f'T01 missing checkpoint {cp_name}', errors)
    if 'machine_off' in cand_cp:
        cp = cand_cp['machine_off']
        expect(cp.get('plasmac.state-out') == 0,
               f'T01 machine off state is {cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T01 machine off left torch on', errors)
        expect(cp.get('plasmac.z-offset-counts') == 0.0,
               f'T01 machine off z offset is {cp.get("plasmac.z-offset-counts")}', errors)
        expect(cp.get('plasmac.x-offset-counts') == 0.0,
               f'T01 machine off x offset is {cp.get("plasmac.x-offset-counts")}', errors)
        expect(cp.get('plasmac.y-offset-counts') == 0.0,
               f'T01 machine off y offset is {cp.get("plasmac.y-offset-counts")}', errors)
    if 'machine_on_again' in cand_cp:
        cp = cand_cp['machine_on_again']
        expect(cp.get('plasmac.state-out') == 0,
               f'T01 machine on state is {cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T01 machine on left torch on', errors)
    return errors


def check_t09(base_events, base_cp, cand_events, cand_cp):
    errors = []
    for label, events, cps in (('baseline', base_events, base_cp),
                               ('candidate', cand_events, cand_cp)):
        names = event_names(events)
        for required in ('cut_begin', 'cut_done', 'final_stats'):
            expect(required in names, f'T09 {label} missing {required}', errors)
        if 'cut_active' in cps:
            cp = cps['cut_active']
            expect((cp.get('plasmac.current-feed-rate') or 0) > 0,
                   f'T09 {label} current-feed-rate={cp.get("plasmac.current-feed-rate")}', errors)
            expect((cp.get('plasmac.requested-feed-rate') or 0) > 0,
                   f'T09 {label} requested-feed-rate={cp.get("plasmac.requested-feed-rate")}', errors)
        if 'pause_at_end' in cps:
            cp = cps['pause_at_end']
            expect(cp.get('plasmac.state-out') == 13,
                   f'T09 {label} pause-at-end state='
                   f'{cp.get("plasmac.state-out")}', errors)
            expect(cp.get('plasmac.feed-hold') is True,
                   f'T09 {label} pause-at-end feed hold not set', errors)
            expect(cp.get('plasmac.stop-type-out') in (1, 2),
                   f'T09 {label} pause-at-end stop-type='
                   f'{cp.get("plasmac.stop-type-out")}', errors)
        if 'cut_done' in cps:
            cp = cps['cut_done']
            expect(cp.get('plasmac.pierce-count') == 1,
                   f'T09 {label} pierce-count={cp.get("plasmac.pierce-count")}', errors)
            expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.05),
                   f'T09 {label} cut-length={cp.get("plasmac.cut-length")}', errors)
            expect(cp.get('plasmac.torch-on') is False,
                   f'T09 {label} torch remained on', errors)
            expect(cp.get('plasmac.z-offset-counts') == 0.0,
                   f'T09 {label} z offset not cleared', errors)
    return errors


def check_t11(base_events, base_cp, cand_events, cand_cp):
    errors = []
    for label, events, cps in (('baseline', base_events, base_cp),
                               ('candidate', cand_events, cand_cp)):
        names = event_names(events)
        for cp_name in ('after_cut_1', 'after_cut_2'):
            expect(cp_name in cps, f'T11 {label} missing {cp_name}', errors)
            if cp_name in cps:
                cp = cps[cp_name]
                expect(cp.get('plasmac.pierce-count') == 1,
                       f'T11 {label} {cp_name} pierce-count={cp.get("plasmac.pierce-count")}', errors)
                expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.05),
                       f'T11 {label} {cp_name} cut-length={cp.get("plasmac.cut-length")}', errors)
                expect(cp.get('plasmac.state-out') == 0,
                       f'T11 {label} {cp_name} state={cp.get("plasmac.state-out")}', errors)
        expect('final_stats' in names, f'T11 {label} missing final_stats', errors)
    return errors


def check_t02(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('mode0_normal_begin', 'mode0_normal_done',
                     'first_torch_on', 'restore_voltage', 'retry_cut_done',
                     'arc_voltage_dropped', 'after_arc_lost',
                     'after_abort', 'mode0_arc_lost_done'):
        expect(required in names, f'T02 missing event {required}', errors)
    if 'retry_cut_done' in cand_cp:
        cp = cand_cp['retry_cut_done']
        expect(cp.get('plasmac.pierce-count') == 2,
               f'T02 retry pierce-count={cp.get("plasmac.pierce-count")}', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T02 retry state={cp.get("plasmac.state-out")}', errors)
    if 'after_arc_lost' in cand_cp:
        cp = cand_cp['after_arc_lost']
        expect(cp.get('plasmac.arc-ok-out') is False,
               'T02 arc-ok remained true after voltage loss', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T02 torch remained on after arc loss', errors)
    return errors


def check_t03(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('mode1_cut_begin', 'mode1_cut_done', 'mode1_cut_done',
                     'arc_ok_dropped', 'after_arc_ok_lost',
                     'mode1_arc_lost_done'):
        expect(required in names, f'T03 missing event {required}', errors)
    if 'mode1_cut_done' in cand_cp:
        cp = cand_cp['mode1_cut_done']
        expect(cp.get('plasmac.pierce-count') == 1,
               f'T03 pierce-count={cp.get("plasmac.pierce-count")}', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T03 state={cp.get("plasmac.state-out")}', errors)
    if 'after_arc_ok_lost' in cand_cp:
        cp = cand_cp['after_arc_ok_lost']
        expect(cp.get('plasmac.arc-ok-out') is False,
               'T03 arc-ok remained true after external loss', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T03 torch remained on after external arc loss', errors)
    return errors


def check_t04(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('mode2_before_move', 'mode2_move_up',
                     'mode2_move_down', 'mode2_cut_done'):
        expect(required in cand_cp, f'T04 missing checkpoint {required}', errors)
    if 'mode2_move_up' in cand_cp and 'mode2_before_move' in cand_cp:
        z0 = cand_cp['mode2_before_move'].get('plasmac.z-offset-counts')
        z1 = cand_cp['mode2_move_up'].get('plasmac.z-offset-counts')
        expect(z1 is not None and z0 is not None and z1 > z0,
               f'T04 move-up did not increase Z offset ({z0} -> {z1})', errors)
    if 'mode2_move_down' in cand_cp and 'mode2_move_up' in cand_cp:
        z1 = cand_cp['mode2_move_up'].get('plasmac.z-offset-counts')
        z2 = cand_cp['mode2_move_down'].get('plasmac.z-offset-counts')
        expect(z2 is not None and z1 is not None and z2 < z1,
               f'T04 move-down did not decrease Z offset ({z1} -> {z2})', errors)
    if 'mode2_cut_done' in cand_cp:
        cp = cand_cp['mode2_cut_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T04 final state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T04 torch remained on', errors)
    return errors


def check_t05(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('pid_step_high', 'pid_step_low', 'height_override_set',
                     'thc_normal_done', 'top_limit_pause', 't05_done'):
        expect(required in names, f'T05 missing event {required}', errors)
    if 'pid_start' in cand_cp and 'pid_step_high' in cand_cp:
        z0 = cand_cp['pid_start'].get('plasmac.z-offset-counts')
        z1 = cand_cp['pid_step_high'].get('plasmac.z-offset-counts')
        expect(z0 is not None and z1 is not None and z1 != z0,
               f'T05 THC did not respond to voltage step ({z0} -> {z1})', errors)
    if 'pid_step_low' in cand_cp and 'pid_step_high' in cand_cp:
        z1 = cand_cp['pid_step_high'].get('plasmac.z-offset-counts')
        z2 = cand_cp['pid_step_low'].get('plasmac.z-offset-counts')
        expect(z1 is not None and z2 is not None and z2 > z1,
               f'T05 THC did not reverse on low voltage ({z1} -> {z2})', errors)
    if 'height_override_set' in cand_cp and 'pid_step_low' in cand_cp:
        z2 = cand_cp['pid_step_low'].get('plasmac.z-offset-counts')
        z3 = cand_cp['height_override_set'].get('plasmac.z-offset-counts')
        expect(z2 is not None and z3 is not None and z3 > z2,
               f'T05 height override did not move Z ({z2} -> {z3})', errors)
    if 'thc_normal_done' in cand_cp:
        cp = cand_cp['thc_normal_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T05 normal state={cp.get("plasmac.state-out")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 20.0, 0.1),
               f'T05 normal cut-length={cp.get("plasmac.cut-length")}', errors)
    if 'top_limit_pause' in cand_cp:
        cp = cand_cp['top_limit_pause']
        expect(cp.get('plasmac.torch-on') is False,
               'T05 limit left torch on', errors)
        expect(cp.get('plasmac.stop-type-out') in (0, 3),
               f'T05 limit stop-type={cp.get("plasmac.stop-type-out")}', errors)
    return errors


def check_t06(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('cornerlock_locked', 'cornerlock_unlocked',
                     'voidlock_locked', 'voidlock_unlocked', 't06_done'):
        expect(required in names, f'T06 missing event {required}', errors)
    if 'cornerlock_locked' in cand_cp:
        cp = cand_cp['cornerlock_locked']
        expect(cp.get('plasmac.cornerlock-is-locked') == 1,
               'T06 cornerlock did not lock', errors)
        expect(cp.get('plasmac.thc-active') is False,
               'T06 THC active while cornerlocked', errors)
    if 'cornerlock_unlocked' in cand_cp:
        cp = cand_cp['cornerlock_unlocked']
        expect(cp.get('plasmac.cornerlock-is-locked') == 0,
               'T06 cornerlock did not unlock', errors)
    if 'voidlock_locked' in cand_cp:
        cp = cand_cp['voidlock_locked']
        expect(cp.get('plasmac.voidlock-is-locked') == 1,
               'T06 voidlock did not lock', errors)
        expect(cp.get('plasmac.thc-active') is False,
               'T06 THC active while voidlocked', errors)
    if 'voidlock_unlocked' in cand_cp:
        cp = cand_cp['voidlock_unlocked']
        expect(cp.get('plasmac.voidlock-is-locked') == 0,
               'T06 voidlock did not unlock', errors)
    return errors


def check_t08(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('ramp_puddle_begin', 'ramp_puddle_done',
                     'wiggle_begin', 'wiggle_done',
                     'skip_ihs_begin', 'skip_ihs_done'):
        expect(required in names, f'T08 missing event {required}', errors)
    if 'ramp_puddle_done' in cand_cp:
        cp = cand_cp['ramp_puddle_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T08 ramp final state={cp.get("plasmac.state-out")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 20.0, 0.1),
               f'T08 ramp cut-length={cp.get("plasmac.cut-length")}', errors)
    if 'wiggle_done' in cand_cp:
        cp = cand_cp['wiggle_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T08 wiggle final state={cp.get("plasmac.state-out")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.1),
               f'T08 wiggle cut-length={cp.get("plasmac.cut-length")}', errors)
    if 'skip_ihs_done' in cand_cp:
        cp = cand_cp['skip_ihs_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T08 skip final state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.pierce-count') == 2,
               f'T08 skip pierce-count={cp.get("plasmac.pierce-count")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 20.0, 0.2),
               f'T08 skip cut-length={cp.get("plasmac.cut-length")}', errors)
    return errors


def check_t10(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('torch_pulse_on', 'torch_pulse_expired',
                     'torch_pulse_held', 'torch_pulse_hold_done',
                     'torch_pulse_abort_done', 'arc_fail_paused'):
        expect(required in names, f'T10 missing event {required}', errors)
    if 'torch_pulse_expired' in cand_cp:
        cp = cand_cp['torch_pulse_expired']
        expect(cp.get('plasmac.torch-on') is False,
               'T10 pulse remained on after expiry', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T10 pulse state={cp.get("plasmac.state-out")}', errors)
    if 'torch_pulse_held' in cand_cp:
        cp = cand_cp['torch_pulse_held']
        expect(cp.get('plasmac.torch-on') is True,
               'T10 held pulse turned off early', errors)
        expect(cp.get('plasmac.state-out') == 18,
               f'T10 hold state={cp.get("plasmac.state-out")}', errors)
    if 'torch_pulse_abort_done' in cand_cp:
        cp = cand_cp['torch_pulse_abort_done']
        expect(cp.get('plasmac.torch-on') is False,
               'T10 abort left torch on', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T10 abort state={cp.get("plasmac.state-out")}', errors)
    if 'arc_fail_paused' in cand_cp:
        cp = cand_cp['arc_fail_paused']
        expect(cp.get('plasmac.pierce-count') == 2,
               f'T10 arc-fail pierce-count={cp.get("plasmac.pierce-count")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T10 arc-fail left torch on', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T10 arc-fail state={cp.get("plasmac.state-out")}', errors)
    return errors


def check_t12(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('paused_at_idle', 'cut_recovery_on',
                     'laser_recovery_aligned', 'cut_recovery_off',
                     'consumable_on', 'consumable_off',
                     'paused_motion', 't12_done'):
        expect(required in names, f'T12 missing event {required}', errors)
    for cp_name, active_key, offset_key in (
            ('cut_recovery_on', 'plasmac.cut-recovering', 'plasmac.x-offset-counts'),
            ('consumable_on', 'plasmac.consumable-changing', 'plasmac.x-offset-counts')):
        if cp_name in cand_cp:
            cp = cand_cp[cp_name]
            expect(cp.get(active_key) is True, f'T12 {cp_name} inactive', errors)
            expect(cp.get(offset_key) == 20000.0,
                   f'T12 {cp_name} x offset={cp.get(offset_key)}', errors)
            expect(cp.get('plasmac.y-offset-counts') == 10000.0,
                   f'T12 {cp_name} y offset={cp.get("plasmac.y-offset-counts")}', errors)
    for cp_name in ('cut_recovery_off', 'consumable_off'):
        if cp_name in cand_cp:
            cp = cand_cp[cp_name]
            expect(cp.get('plasmac.x-offset-counts') == 0.0,
                   f'T12 {cp_name} x offset not cleared', errors)
            expect(cp.get('plasmac.y-offset-counts') == 0.0,
                   f'T12 {cp_name} y offset not cleared', errors)
    if 'laser_recovery_aligned' in cand_cp:
        cp = cand_cp['laser_recovery_aligned']
        expect(cp.get('plasmac.cut-recovering') is True,
               'T12 laser recovery lost cut-recovering', errors)
        expect(cp.get('plasmac.laser-recovery-state') == 3,
               f'T12 laser recovery state={cp.get("plasmac.laser-recovery-state")}', errors)
        expect(cp.get('plasmac.x-offset-counts') == 30000.0,
               f'T12 laser recovery x offset={cp.get("plasmac.x-offset-counts")}', errors)
        expect(cp.get('plasmac.y-offset-counts') == 15000.0,
               f'T12 laser recovery y offset={cp.get("plasmac.y-offset-counts")}', errors)
    if 'paused_motion' in cand_cp:
        cp = cand_cp['paused_motion']
        expect(cp.get('plasmac.paused-motion') is True,
               'T12 paused motion flag not set', errors)
        expect(approx(cp.get('plasmac.adaptive-feed'), 0.5, 0.01),
               f'T12 adaptive feed={cp.get("plasmac.adaptive-feed")}', errors)
    return errors


def check_t07(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('ohmic_probe_begin', 'ohmic_probe_done',
                     'offset_probe_begin', 'offset_probe_done',
                     'probe_test_hold', 'probe_test_done',
                     'probe_test_breakaway', 'probe_test_error_done',
                     'ohmic_test_hold', 'ohmic_test_done',
                     'tube_probe_out', 'tube_probe_in',
                     'offset_set_probe', 'ohmic_sense_on', 'ohmic_sense_off',
                     'offset_set_scribe', 'jog_inhibit', 'jog_override'):
        expect(required in names, f'T07 missing event {required}', errors)
    if 'ohmic_probe_done' in cand_cp:
        cp = cand_cp['ohmic_probe_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T07 ohmic probe state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.pierce-count') == 1,
               f'T07 ohmic probe pierce-count={cp.get("plasmac.pierce-count")}', errors)
    if 'offset_probe_done' in cand_cp:
        cp = cand_cp['offset_probe_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T07 offset probe state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.x-offset-counts') == 0.0,
               f'T07 offset probe x offset={cp.get("plasmac.x-offset-counts")}', errors)
        expect(cp.get('plasmac.y-offset-counts') == 0.0,
               f'T07 offset probe y offset={cp.get("plasmac.y-offset-counts")}', errors)
    if 'probe_test_hold' in cand_cp:
        cp = cand_cp['probe_test_hold']
        expect(cp.get('plasmac.probe-test-error') is False,
               'T07 probe test error unexpectedly set', errors)
        expect(cp.get('plasmac.z-offset-counts') != 0.0,
               'T07 probe test did not hold pierce height offset', errors)
    if 'probe_test_breakaway' in cand_cp:
        cp = cand_cp['probe_test_breakaway']
        expect(cp.get('plasmac.probe-test-error') is True,
               'T07 breakaway did not set probe-test-error', errors)
    if 'ohmic_test_hold' in cand_cp:
        cp = cand_cp['ohmic_test_hold']
        expect(cp.get('plasmac.ohmic-enable') is True,
               'T07 ohmic test did not enable ohmic sense', errors)
    if 'ohmic_test_done' in cand_cp:
        cp = cand_cp['ohmic_test_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T07 ohmic test final state={cp.get("plasmac.state-out")}', errors)
    if 'tube_probe_out' in cand_cp:
        cp = cand_cp['tube_probe_out']
        expect(cp.get('plasmac.probe-out') is True,
               'T07 tube mode did not assert probe-out', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T07 tube probe state={cp.get("plasmac.state-out")}', errors)
    if 'tube_probe_in' in cand_cp:
        cp = cand_cp['tube_probe_in']
        expect(cp.get('plasmac.probe-out') is False,
               'T07 tube mode did not release probe-out', errors)
    if 'offset_set_probe' in cand_cp:
        cp = cand_cp['offset_set_probe']
        expect(cp.get('plasmac.ohmic-enable') is True,
               'T07 offset probe did not enable ohmic', errors)
    if 'ohmic_sense_on' in cand_cp:
        cp = cand_cp['ohmic_sense_on']
        expect(cp.get('plasmac.ohmic-sense-out') is True,
               'T07 ohmic sense did not assert', errors)
    if 'ohmic_sense_off' in cand_cp:
        cp = cand_cp['ohmic_sense_off']
        expect(cp.get('plasmac.ohmic-sense-out') is False,
               'T07 ohmic sense did not release', errors)
    if 'offset_set_scribe' in cand_cp:
        cp = cand_cp['offset_set_scribe']
        expect(cp.get('plasmac.scribe-arm') is True,
               'T07 offset scribe did not arm', errors)
    if 'jog_inhibit' in cand_cp:
        cp = cand_cp['jog_inhibit']
        expect(cp.get('plasmac.jog-inhibit') is True,
               'T07 sensor did not inhibit jog', errors)
    if 'jog_override' in cand_cp:
        cp = cand_cp['jog_override']
        expect(cp.get('plasmac.jog-inhibit') is False,
               'T07 override-jog did not release jog inhibit', errors)
    return errors


def check_t13(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('scribe_begin', 'scribe_done', 'laser_begin', 'laser_done',
                     'spot_begin', 'spot_done', 'tube_begin', 'tube_done'):
        expect(required in names, f'T13 missing event {required}', errors)
    if 'scribe_arm_on' in cand_cp:
        cp = cand_cp['scribe_arm_on']
        expect(cp.get('plasmac.scribe-arm') is True,
               'T13 scribe arm did not assert', errors)
    if 'scribe_on' in cand_cp:
        cp = cand_cp['scribe_on']
        expect(cp.get('plasmac.scribe-on') is True,
               'T13 scribe on did not assert', errors)
    if 'scribe_done' in cand_cp:
        cp = cand_cp['scribe_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T13 scribe state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.scribe-arm') is False,
               'T13 scribe arm remained on', errors)
        expect(cp.get('plasmac.scribe-on') is False,
               'T13 scribe on remained on', errors)
    if 'laser_done' in cand_cp:
        cp = cand_cp['laser_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T13 laser state={cp.get("plasmac.state-out")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.1),
               f'T13 laser cut-length={cp.get("plasmac.cut-length")}', errors)
    if 'spot_done' in cand_cp:
        cp = cand_cp['spot_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T13 spot state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T13 spot left torch on', errors)
        expect(cp.get('plasmac.pierce-count') == 1,
               f'T13 spot pierce-count={cp.get("plasmac.pierce-count")}', errors)
    if 'tube_done' in cand_cp:
        cp = cand_cp['tube_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T13 tube state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.pierce-count') == 1,
               f'T13 tube pierce-count={cp.get("plasmac.pierce-count")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.1),
               f'T13 tube cut-length={cp.get("plasmac.cut-length")}', errors)
    return errors


def check_t14(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('dry_run_done', 'breakaway_trip', 'offset_limit_trip',
                     'low_cut_trip', 'invalid_pierce_height',
                     'external_torch_off', 't14_done'):
        expect(required in names, f'T14 missing event {required}', errors)
    if 'dry_run_done' in cand_cp:
        cp = cand_cp['dry_run_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T14 dry run state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'T14 dry run fired the torch', errors)
        expect(cp.get('plasmac.pierce-count') == 0,
               f'T14 dry run pierce-count={cp.get("plasmac.pierce-count")}', errors)
    for cp_name in ('breakaway_trip', 'offset_limit_trip'):
        if cp_name in cand_cp:
            cp = cand_cp[cp_name]
            expect(cp.get('plasmac.torch-on') is False,
                   f'T14 {cp_name} left torch on', errors)
            expect(cp.get('plasmac.state-out') == 0,
                   f'T14 {cp_name} state={cp.get("plasmac.state-out")}', errors)
    if 'invalid_pierce_height' in cand_cp:
        cp = cand_cp['invalid_pierce_height']
        expect(cp.get('plasmac.torch-on') is False,
               'T14 invalid height turned torch on', errors)
        expect(cp.get('plasmac.pierce-count') == 0,
               f'T14 invalid height pierce-count={cp.get("plasmac.pierce-count")}', errors)
    if 'low_cut_trip' in cand_cp:
        cp = cand_cp['low_cut_trip']
        expect(cp.get('plasmac.torch-on') is False,
               'T14 low-cut trip left torch on', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T14 low-cut trip state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.stop-type-out') in (0, 3),
               f'T14 low-cut stop-type={cp.get("plasmac.stop-type-out")}', errors)
    if 'external_torch_off' in cand_cp:
        cp = cand_cp['external_torch_off']
        expect(cp.get('plasmac.torch-on') is False,
               'T14 external torch-off left torch on', errors)
        expect(cp.get('plasmac.state-out') == 11,
               f'T14 external torch-off state={cp.get("plasmac.state-out")}', errors)
    return errors


def check_t15(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for index in range(3):
        for suffix in ('begin', 'done'):
            required = f'soak_cut_{index}_{suffix}'
            expect(required in names, f'T15 missing event {required}', errors)
        cp_name = f'soak_cut_{index}'
        if cp_name in cand_cp:
            cp = cand_cp[cp_name]
            expect(cp.get('plasmac.state-out') == 0,
                   f'T15 {cp_name} state={cp.get("plasmac.state-out")}', errors)
            expect(cp.get('plasmac.torch-on') is False,
                   f'T15 {cp_name} torch remained on', errors)
            expect(cp.get('plasmac.pierce-count') == 1,
                   f'T15 {cp_name} pierce-count={cp.get("plasmac.pierce-count")}', errors)
            expect(cp.get('plasmac.z-offset-counts') == 0.0,
                   f'T15 {cp_name} z offset not cleared', errors)
    return errors


def check_t16(base_events, base_cp, cand_events, cand_cp):
    errors = []
    report = None
    for event in cand_events:
        if event.get('name') == 'tmax_report':
            report = event.get('data', {})
    expect(report is not None, 'T16 missing tmax_report event', errors)
    if report is None:
        return errors
    period = 0.001
    tmax = report.get('tmax', {})
    required = ['plasmac.tmax', 'arc.tmax', 'program.tmax', 'probe.tmax',
                'torch.tmax', 'pierce.tmax', 'thc.tmax', 'cut.tmax',
                'recovery.tmax', 'scribe.tmax']
    for name in required:
        expect(name in tmax, f'T16 missing tmax for {name}', errors)
    for name, value in tmax.items():
        expect(value < 0.2 * period,
               f'T16 {name}={value:.9f}s exceeds 20% of period', errors)
    total = sum(value for name, value in tmax.items()
                if name in required and name != 'plasmac.tmax')
    expect(total < 0.5 * period,
           f'T16 candidate component total tmax={total:.9f}s exceeds 50% budget',
           errors)
    order_text = report.get('thread_order', '')
    order_names = ['arc', 'program', 'probe', 'torch', 'pierce', 'thc',
                   'cut', 'recovery', 'scribe', 'plasmac']
    positions = []
    lines = order_text.splitlines()
    for name in order_names:
        pos = None
        for index, line in enumerate(lines):
            tokens = line.split()
            if not tokens:
                continue
            last = tokens[-1].rstrip(':')
            if name == 'plasmac':
                if last == 'plasmac' or ('plasmac' in tokens and last == 'plasmac'):
                    pos = index
                    break
            elif last == name or (len(tokens) >= 2 and tokens[-2] == name):
                pos = index
                break
        if pos is None:
            errors.append(f'T16 thread order missing component {name}')
        else:
            positions.append((name, pos))
    if len(positions) == len(order_names):
        indices = [pos for _, pos in positions]
        expect(indices == sorted(indices),
               f'T16 component thread order is not ascending: {positions}', errors)
    return errors


def check_dropin(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('power_on_done', 'program_idle', 'cut_begin',
                     'cut_active', 'cut_done'):
        expect(required in names, f'dropin missing event {required}', errors)
    if 'cut_active' in cand_cp:
        cp = cand_cp['cut_active']
        expect(cp.get('plasmac.state-out') == 11,
               f'dropin cut-active state={cp.get("plasmac.state-out")}', errors)
        expect((cp.get('plasmac.current-feed-rate') or 0) > 0,
               f'dropin current-feed-rate={cp.get("plasmac.current-feed-rate")}', errors)
    if 'cut_done' in cand_cp:
        cp = cand_cp['cut_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'dropin cut-done state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.pierce-count') == 1,
               f'dropin pierce-count={cp.get("plasmac.pierce-count")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.2),
               f'dropin cut-length={cp.get("plasmac.cut-length")}', errors)
        expect(cp.get('plasmac.torch-on') is False,
               'dropin torch remained on', errors)
    return errors


def check_t17(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('partial_cut_done', 'fixed_cut_done',
                     'auto_cut_begin', 'auto_target', 'auto_cut_done',
                     'invalid_samples_begin', 'invalid_samples_target',
                     'invalid_samples_done', 'tiny_target_begin',
                     'tiny_target', 'tiny_target_done'):
        expect(required in names, f'T17 missing event {required}', errors)
    if 'auto_target' in cand_cp and 'auto_target' in base_cp:
        cand = cand_cp['auto_target']
        base = base_cp['auto_target']
        expect(approx(cand.get('plasmac.target-volts'), 120.0, 1e-3),
               f'T17 candidate target-volts={cand.get("plasmac.target-volts")}',
               errors)
        expect((base.get('plasmac.target-volts') or 0) > 500.0,
               f'T17 baseline did not exhibit LA-03 leak: '
               f'target-volts={base.get("plasmac.target-volts")}', errors)
        expect(cand.get('plasmac.state-out') == 11,
               f'T17 candidate auto state={cand.get("plasmac.state-out")}',
               errors)
    if 'auto_cut_done' in cand_cp:
        cp = cand_cp['auto_cut_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T17 auto done state={cp.get("plasmac.state-out")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 10.0, 0.2),
               f'T17 auto cut-length={cp.get("plasmac.cut-length")}', errors)
    if 'invalid_samples_target' in cand_cp and 'invalid_samples_target' in base_cp:
        cand = cand_cp['invalid_samples_target']
        base = base_cp['invalid_samples_target']
        expect(approx(cand.get('plasmac.target-volts'), 80.0, 1e-3),
               f'T17 candidate invalid-samples target='
               f'{cand.get("plasmac.target-volts")}', errors)
        expect((base.get('plasmac.target-volts') or 0) == 0.0,
               f'T17 baseline invalid-samples target='
               f'{base.get("plasmac.target-volts")}', errors)
    if 'invalid_samples_done' in cand_cp:
        cp = cand_cp['invalid_samples_done']
        expect(cp.get('plasmac.state-out') == 0,
               f'T17 invalid-samples done state={cp.get("plasmac.state-out")}',
               errors)
    if 'tiny_target' in cand_cp:
        value = cand_cp['tiny_target'].get('plasmac.target-volts')
        expect(value is not None and value != 0.0 and
               approx(value, 0.001, 1e-9),
               f'T17 tiny-target target-volts={value}', errors)
    if 'tiny_target_done' in cand_cp:
        expect(cand_cp['tiny_target_done'].get('plasmac.state-out') == 0,
               f'T17 tiny-target done state='
               f'{cand_cp["tiny_target_done"].get("plasmac.state-out")}', errors)
    return errors


def check_t18(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('bottom_limit_pause',):
        expect(required in names, f'T18 missing event {required}', errors)
    if 'bottom_limit_off' in cand_cp:
        cp = cand_cp['bottom_limit_off']
        expect(cp.get('plasmac.torch-on') is False,
               'T18 bottom limit left torch on', errors)
        expect((cp.get('plasmac.z-offset-counts') or 0) < 0,
               f'T18 bottom limit z offset={cp.get("plasmac.z-offset-counts")}',
               errors)
    if 'bottom_limit_pause' in cand_cp:
        cp = cand_cp['bottom_limit_pause']
        expect(cp.get('plasmac.torch-on') is False,
               'T18 bottom limit left torch on', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T18 bottom limit state={cp.get("plasmac.state-out")}', errors)
        expect(cp.get('plasmac.stop-type-out') in (0, 3),
               f'T18 bottom limit stop-type={cp.get("plasmac.stop-type-out")}',
               errors)
    return errors


def check_t19(base_events, base_cp, cand_events, cand_cp):
    errors = []
    names = event_names(cand_events)
    for required in ('sample_begin', 'sample_done'):
        expect(required in names, f'T19 missing event {required}', errors)
    for cp_name in ('probe_down', 'cutting', 'sample_done'):
        expect(cp_name in cand_cp, f'T19 missing checkpoint {cp_name}', errors)
    extremes = None
    for event in cand_events:
        if event.get('name') == 'height_extremes':
            extremes = event.get('data', {})
    expect(extremes is not None, 'T19 missing height_extremes event', errors)
    if 'probe_down' in cand_cp and 'cutting' in cand_cp and extremes:
        down = cand_cp['probe_down']
        cut = cand_cp['cutting']
        z_down = down.get('plasmac.z-offset-counts')
        z_cut = cut.get('plasmac.z-offset-counts')
        z_max = extremes.get('max_z_offset')
        axis_min = extremes.get('min_axis_z')
        expect(z_down is not None and z_down < 0,
               f'T19 probe Z offset={z_down}', errors)
        expect(z_max is not None and z_down is not None and z_max > z_down,
               f'T19 pierce did not retract ({z_down} -> {z_max})', errors)
        expect(z_cut is not None and z_max is not None and z_cut < z_max,
               f'T19 cut did not descend ({z_max} -> {z_cut})', errors)
        expect(axis_min is not None and axis_min < 95.0,
               f'T19 minimum axis Z={axis_min}', errors)
        expect(cut.get('plasmac.torch-on') is True,
               'T19 torch not on while cutting', errors)
        expect(cut.get('plasmac.state-out') == 11,
               f'T19 cutting state={cut.get("plasmac.state-out")}', errors)
        axis_z = cut.get('plasmac.axis-z-position')
        expect(axis_z is not None and axis_z < 95.0,
               f'T19 cutting axis Z={axis_z}', errors)
    if 'sample_done' in cand_cp:
        cp = cand_cp['sample_done']
        expect(cp.get('plasmac.torch-on') is False,
               'T19 torch remained on', errors)
        expect(cp.get('plasmac.state-out') == 0,
               f'T19 done state={cp.get("plasmac.state-out")}', errors)
        expect(approx(cp.get('plasmac.cut-length'), 580.0, 2.0),
               f'T19 cut-length={cp.get("plasmac.cut-length")}', errors)
    return errors


CHECKS = {
    'T01': check_t01,
    'T02': check_t02,
    'T03': check_t03,
    'T04': check_t04,
    'T05': check_t05,
    'T06': check_t06,
    'T07': check_t07,
    'T08': check_t08,
    'T09': check_t09,
    'T10': check_t10,
    'T11': check_t11,
    'T12': check_t12,
    'T13': check_t13,
    'T14': check_t14,
    'T15': check_t15,
    'T16': check_t16,
    'DROPIN': check_dropin,
    'T17': check_t17,
    'T18': check_t18,
    'T19': check_t19,
}
