#!/usr/bin/env python3
"""Shared headless scenario driver for baseline/candidate QtPlasmaC runs.

The scenario is selected with PLASMAC_SCENARIO.  An optional JSONL trace is
written to PLASMAC_TRACE.  The driver uses only the LinuxCNC Python status and
command APIs plus HAL pins; no GUI or X display is required.
"""

import json
import os
import sys
import subprocess
import threading
import time

import hal
import linuxcnc


COMMON_DIR = os.path.dirname(os.path.abspath(__file__))
SAMPLES_DIR = os.path.abspath(
    os.path.join(COMMON_DIR, '../../../../../nc_files/plasmac'))
T0 = time.time()
SCENARIO = os.environ.get('PLASMAC_SCENARIO', 't09')
TRACE_PATH = os.environ.get('PLASMAC_TRACE')
SAMPLER_PATH = os.environ.get('PLASMAC_SAMPLER_TRACE')

WATCH_BOOL = [
    'plasmac.state-out', 'plasmac.stop-type-out', 'plasmac.torch-on',
    'plasmac.arc-ok-out', 'plasmac.feed-hold', 'plasmac.program-pause',
    'plasmac.program-resume', 'plasmac.program-run', 'plasmac.program-stop',
    'plasmac.thc-active', 'plasmac.thc-enabled',
    'plasmac.cornerlock-is-locked', 'plasmac.voidlock-is-locked',
    'plasmac.led-up', 'plasmac.led-down', 'plasmac.sensor-active',
    'plasmac.ohmic-enable', 'plasmac.probe-out',
    'plasmac.probe-test-error', 'plasmac.z-offset-enable',
    'plasmac.xy-offset-enable', 'plasmac.safe-height-is-limited',
    'plasmac.paused-motion', 'plasmac.consumable-changing',
    'plasmac.cut-recovering', 'plasmac.scribe-arm', 'plasmac.scribe-on',
    'motion.feed-hold', 'motion.motion-enabled',
    'plasmac.pierce-count',
]

CHECKPOINT_PINS = [
    'plasmac.state-out', 'plasmac.stop-type-out', 'plasmac.torch-on',
    'plasmac.arc-ok-out', 'plasmac.arc-voltage-out', 'plasmac.target-volts',
    'plasmac.thc-active', 'plasmac.cornerlock-is-locked', 'plasmac.voidlock-is-locked', 'plasmac.pierce-count', 'plasmac.probe-test-error', 'plasmac.ohmic-enable', 'plasmac.z-offset-enable',
    'plasmac.z-offset-counts', 'plasmac.z-height', 'plasmac.probe-out',
    'plasmac.safe-height-is-limited',
    'plasmac.cut-length', 'plasmac.cut-time', 'plasmac.torch-time',
    'plasmac.run-time', 'plasmac.paused-time', 'plasmac.probe-time',
    'plasmac.rapid-time', 'plasmac.feed-hold', 'plasmac.program-pause',
    'plasmac.program-resume', 'plasmac.program-run', 'plasmac.program-stop',
    'plasmac.scribe-arm', 'plasmac.scribe-on', 'plasmac.consumable-changing',
    'plasmac.cut-recovering', 'plasmac.paused-motion', 'plasmac.adaptive-feed',
    'plasmac.laser-recovery-state', 'plasmac.ohmic-sense-out',
    'plasmac.c3-ohmic-enable', 'plasmac.c4-ohmic-enable',
    'plasmac.c7-ohmic-enable',
    'plasmac.jog-inhibit', 'plasmac.current-feed-rate',
    'plasmac.requested-feed-rate',
    'plasmac.axis-z-position', 'plasmac.z-offset-current',
    'plasmac.x-offset-counts', 'plasmac.y-offset-counts', 'halui.machine.is-on',
]


class Trace:
    def __init__(self, path, watch):
        self.path = path
        self.watch = watch
        self.lock = threading.Lock()
        self.file = open(path, 'w', encoding='utf-8') if path else None
        self.stop = threading.Event()
        self.previous = {}
        self.thread = None

    def write(self, record):
        if not self.file:
            return
        record = dict(record)
        record.setdefault('time', round(time.time() - T0, 4))
        with self.lock:
            self.file.write(json.dumps(record, sort_keys=True) + '\n')
            self.file.flush()

    def event(self, name, **data):
        self.write({'type': 'event', 'name': name, 'data': data})

    def checkpoint(self, name):
        values = {}
        for pin in CHECKPOINT_PINS:
            try:
                values[pin] = hal.get_value(pin)
            except Exception:
                pass
        self.write({'type': 'checkpoint', 'name': name, 'values': values})

    def pin(self, pin, value):
        self.write({'type': 'pin', 'pin': pin, 'value': value})

    def _run(self):
        while not self.stop.is_set():
            for pin in self.watch:
                try:
                    value = hal.get_value(pin)
                except Exception:
                    continue
                old = self.previous.get(pin, object())
                if value != old:
                    self.previous[pin] = value
                    self.write({'type': 'transition', 'pin': pin, 'value': value})
            time.sleep(0.002)

    def start(self):
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        if self.file:
            self.file.close()
            self.file = None


class Driver:
    def __init__(self):
        self.c = linuxcnc.command()
        self.s = linuxcnc.stat()
        self.e = linuxcnc.error_channel()
        self.trace = Trace(TRACE_PATH, WATCH_BOOL)
        self.sampler_proc = None

    def poll(self):
        self.s.poll()

    def wait(self, pred, timeout=15.0, desc='condition'):
        start = time.time()
        while time.time() - start < timeout:
            self.poll()
            if pred():
                return True
            time.sleep(0.01)
        self.trace.event('timeout', desc=desc)
        raise RuntimeError(f'timeout waiting for {desc}')

    def startup(self):
        def ready():
            s = self.s
            return not (
                s.angular_units == 0.0 or s.linear_units == 0.0 or
                s.axis_mask == 0 or s.cycle_time == 0.0 or
                s.exec_state != linuxcnc.EXEC_DONE or
                s.interp_state != linuxcnc.INTERP_IDLE or not s.inpos or
                s.max_acceleration == 0.0 or s.max_velocity == 0.0 or
                s.program_units == 0.0 or s.rapidrate == 0.0 or
                s.state != linuxcnc.RCS_DONE
            )
        self.wait(ready, 10, 'linuxcnc startup')
        self.trace.checkpoint('startup')

    def power_on(self):
        self.c.state(linuxcnc.STATE_ESTOP_RESET)
        self.c.wait_complete()
        self.c.state(linuxcnc.STATE_ON)
        self.c.wait_complete()
        self.wait(lambda: self.s.task_state == linuxcnc.STATE_ON, 10, 'task on')
        self.wait(lambda: hal.get_value('halui.machine.is-on'), 10, 'machine on')
        time.sleep(0.1)

    def home(self):
        self.c.home(-1)
        self.c.wait_complete()
        self.wait(lambda: all(self.s.homed[:4]), 20, 'homed')
        self.trace.checkpoint('homed')

    def run_program(self, program, timeout=20.0, wait_state_zero=True):
        self.c.mode(linuxcnc.MODE_AUTO)
        self.c.wait_complete()
        self.c.program_open(program if os.path.isabs(program)
                            else os.path.join(COMMON_DIR, program))
        self.c.auto(linuxcnc.AUTO_RUN, 0)
        self.wait(lambda: hal.get_value('halui.program.is-running') or
                  self.s.interp_state != linuxcnc.INTERP_IDLE, 5, 'program running')
        self.wait(lambda: self.s.interp_state == linuxcnc.INTERP_IDLE and
                  self.s.exec_state == linuxcnc.EXEC_DONE, timeout, 'program done')
        if wait_state_zero:
            idle_since = None
            start = time.time()
            while time.time() - start < 10:
                self.poll()
                if (hal.get_value('plasmac.state-out') == 0 and
                        hal.get_value('halui.program.is-idle')):
                    if idle_since is None:
                        idle_since = time.time()
                    elif time.time() - idle_since >= 0.15:
                        break
                else:
                    idle_since = None
                time.sleep(0.01)
            else:
                self.trace.event('timeout', desc='plasmac idle after program')
                raise RuntimeError('timeout waiting for stable plasmac idle')
        time.sleep(0.05)

    def mdi(self, text):
        self.c.mode(linuxcnc.MODE_MDI)
        self.c.wait_complete()
        self.c.mdi(text)
        self.c.wait_complete()
        self.wait(lambda: self.s.interp_state == linuxcnc.INTERP_IDLE and
                  self.s.exec_state == linuxcnc.EXEC_DONE, 5, f'MDI {text!r}')

    def start_program(self, program):
        self.c.mode(linuxcnc.MODE_AUTO)
        self.c.wait_complete()
        self.c.program_open(os.path.join(COMMON_DIR, program))
        self.c.auto(linuxcnc.AUTO_RUN, 0)
        self.wait(lambda: hal.get_value('halui.program.is-running') or
                  self.s.interp_state != linuxcnc.INTERP_IDLE, 5, 'program running')

    def wait_program_done(self, timeout=20.0, wait_state_zero=True):
        self.wait(lambda: self.s.interp_state == linuxcnc.INTERP_IDLE and
                  self.s.exec_state == linuxcnc.EXEC_DONE, timeout, 'program done')
        if wait_state_zero:
            idle_since = None
            start = time.time()
            while time.time() - start < 10:
                self.poll()
                if (hal.get_value('plasmac.state-out') == 0 and
                        hal.get_value('halui.program.is-idle')):
                    if idle_since is None:
                        idle_since = time.time()
                    elif time.time() - idle_since >= 0.15:
                        break
                else:
                    idle_since = None
                time.sleep(0.01)
            else:
                raise RuntimeError('timeout waiting for stable plasmac idle')
        time.sleep(0.05)

    def abort_program(self):
        self.c.abort()
        self.c.wait_complete()
        time.sleep(0.1)

    def wait_pin(self, pin, value, timeout=10.0, desc=None):
        return self.wait(lambda: hal.get_value(pin) == value, timeout,
                         desc or f'{pin}=={value}')

    def set_pin(self, pin, value):
        hal.set_p(pin, value)

    def set_pins(self, values):
        for pin, value in values.items():
            self.set_pin(pin, value)

    def start_sampler(self):
        if not SAMPLER_PATH:
            return
        self.sampler_proc = subprocess.Popen(
            ['halsampler', '-t', SAMPLER_PATH],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def stop_sampler(self):
        if self.sampler_proc is None:
            return
        self.sampler_proc.terminate()
        try:
            self.sampler_proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.sampler_proc.kill()
            self.sampler_proc.wait(timeout=2)
        self.sampler_proc = None

    def run(self):
        scenario = SCENARIOS.get(SCENARIO)
        if scenario is None:
            raise RuntimeError(f'unknown scenario {SCENARIO!r}')
        self.trace.start()
        try:
            self.startup()
            self.start_sampler()
            scenario(self)
            self.poll()
            self.trace.checkpoint('end')
        finally:
            self.stop_sampler()
            self.trace.close()


def scenario_t01(d):
    """Power-up, machine off/on, home, program idle/running/paused."""
    d.trace.event('power_on_begin')
    d.power_on()
    d.trace.event('power_on_done')
    d.home()
    d.trace.event('program_idle')
    d.trace.checkpoint('program_idle')

    d.c.mode(linuxcnc.MODE_AUTO)
    d.c.wait_complete()
    d.c.program_open(os.path.join(COMMON_DIR, 'dwell.ngc'))
    d.c.auto(linuxcnc.AUTO_RUN, 0)
    d.wait(lambda: hal.get_value('halui.program.is-running'), 5, 'dwell running')
    d.trace.event('program_running')
    time.sleep(0.2)
    d.c.auto(linuxcnc.AUTO_PAUSE)
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5, 'dwell paused')
    d.trace.event('program_paused')
    d.trace.checkpoint('program_paused')
    time.sleep(0.2)
    d.c.auto(linuxcnc.AUTO_RESUME)
    d.wait(lambda: hal.get_value('halui.program.is-running'), 5, 'dwell resumed')
    d.trace.event('program_resumed')
    d.wait(lambda: d.s.interp_state == linuxcnc.INTERP_IDLE and
           d.s.exec_state == linuxcnc.EXEC_DONE, 5, 'dwell done')
    time.sleep(0.1)
    d.trace.event('program_done')
    d.trace.checkpoint('program_done')

    # Machine off must clear offsets/torch and leave the controller idle.
    d.c.state(linuxcnc.STATE_OFF)
    d.c.wait_complete()
    d.wait(lambda: not hal.get_value('halui.machine.is-on'), 5, 'machine off')
    time.sleep(0.2)
    d.trace.event('machine_off')
    d.trace.checkpoint('machine_off')
    d.c.state(linuxcnc.STATE_ON)
    d.c.wait_complete()
    d.wait(lambda: d.s.task_state == linuxcnc.STATE_ON, 5, 'task on again')
    time.sleep(0.2)
    d.trace.event('machine_on_again')
    d.trace.checkpoint('machine_on_again')


def scenario_t09(d):
    """Basic full cut with feed control and end-of-cut transitions."""
    d.set_pin('plasmac.pause-at-end', 0.05)
    d.power_on()
    d.home()
    d.trace.event('cut_begin')
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'cut active')
    time.sleep(0.05)
    d.trace.checkpoint('cut_active')
    d.wait_pin('plasmac.state-out', 13, 5, 'pause at end')
    d.trace.checkpoint('pause_at_end')
    d.wait_program_done()
    d.trace.event('cut_done')
    d.trace.checkpoint('cut_done')
    d.poll()
    d.trace.event('final_stats',
                  pierce_count=hal.get_value('plasmac.pierce-count'),
                  cut_length=hal.get_value('plasmac.cut-length'),
                  cut_time=hal.get_value('plasmac.cut-time'),
                  torch_time=hal.get_value('plasmac.torch-time'))


def scenario_t11(d):
    """Program control and statistics reset/accumulation."""
    d.power_on()
    d.home()
    d.run_program('line.ngc')
    d.trace.checkpoint('after_cut_1')
    time.sleep(0.05)
    d.run_program('line.ngc')
    d.trace.checkpoint('after_cut_2')
    d.trace.event('final_stats',
                  pierce_count=hal.get_value('plasmac.pierce-count'),
                  cut_length=hal.get_value('plasmac.cut-length'),
                  cut_time=hal.get_value('plasmac.cut-time'),
                  torch_time=hal.get_value('plasmac.torch-time'),
                  run_time=hal.get_value('plasmac.run-time'))


def scenario_t02(d):
    """Mode 0 arc voltage classification, retry, and arc-lost path."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.arc-ok-low': 50, 'plasmac.arc-ok-high': 150,
        'plasmac.ok-sample-counts': 2, 'plasmac.ok-sample-threshold': 10,
        'plasmac.arc-fail-delay': 0.05, 'plasmac.arc-lost-delay': 0.05,
        'plasmac.arc-max-starts': 2, 'plasmac.restart-delay': 0.02,
        'plasmac.lowpass-frequency': 0,
        'plasmac.arc-voltage-scale': 1, 'plasmac.arc-voltage-offset': 0,
        'plasmac.zero-window': 0.1,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 100.0,
    })
    d.power_on()
    d.home()
    d.trace.event('mode0_normal_begin')
    d.run_program('line.ngc')
    d.trace.event('mode0_normal_done')
    d.trace.checkpoint('mode0_normal_done')

    # Arc fail plus retry: start with zero voltage, raise it before the
    # second attempt times out.
    d.set_pin('sensor-sim.scripted-voltage', 0.0)
    d.start_program('line.ngc')
    d.wait_pin('plasmac.torch-on', True, 5, 'first torch on')
    d.trace.event('first_torch_on')
    time.sleep(0.085)
    d.set_pin('sensor-sim.scripted-voltage', 100.0)
    d.trace.event('restore_voltage')
    d.wait_program_done()
    d.trace.event('retry_cut_done')
    d.trace.checkpoint('retry_cut_done')

    # Arc lost during the cut: voltage drops below the mode-0 window.
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'cut mode')
    time.sleep(0.1)
    d.set_pin('sensor-sim.scripted-voltage', 0.0)
    d.trace.event('arc_voltage_dropped')
    d.wait_pin('plasmac.arc-ok-out', False, 5, 'arc ok lost')
    time.sleep(0.1)
    d.trace.event('after_arc_lost')
    d.trace.checkpoint('after_arc_lost')
    d.abort_program()
    d.trace.event('after_abort')
    d.trace.checkpoint('after_abort')
    d.trace.event('mode0_arc_lost_done')


def scenario_t03(d):
    """Mode 1 external arc-ok: external input controls state."""
    d.set_pins({
        'plasmac.mode': 1,
        'plasmac.arc-lost-delay': 0.05,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 0.0,
        'sensor-sim.arc-ok-drop': 0,
    })
    d.power_on()
    d.home()
    d.trace.event('mode1_cut_begin')
    d.run_program('line.ngc')
    d.trace.event('mode1_cut_done')
    d.trace.checkpoint('mode1_cut_done')

    # Mode 1 uses external arc-ok: voltage can be zero while arc-ok is true,
    # and dropping external arc-ok pauses the cut after arc-lost-delay.
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'cut mode')
    time.sleep(0.1)
    d.set_pin('sensor-sim.arc-ok-drop', 1)
    d.trace.event('arc_ok_dropped')
    d.wait_pin('plasmac.arc-ok-out', False, 5, 'arc ok lost')
    time.sleep(0.1)
    d.trace.event('after_arc_ok_lost')
    d.trace.checkpoint('after_arc_ok_lost')
    d.abort_program()
    d.trace.event('mode1_arc_lost_done')


def scenario_t04(d):
    """Mode 2 external up/down THC."""
    d.set_pins({
        'plasmac.mode': 2,
        'plasmac.thc-enable': 1,
        'plasmac.pid-p-gain': 100.0,
        'plasmac.pid-i-gain': 0.0,
        'plasmac.pid-d-gain': 0.0,
        'plasmac.thc-feed-rate': 600.0,
        'plasmac.move-up': 0,
        'plasmac.move-down': 0,
    })
    d.power_on()
    d.home()
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 12, 8, 'mode2 cut mode')
    time.sleep(0.05)
    d.trace.checkpoint('mode2_before_move')
    d.set_pin('plasmac.move-up', 1)
    time.sleep(0.1)
    d.trace.event('mode2_move_up')
    d.trace.checkpoint('mode2_move_up')
    d.set_pin('plasmac.move-up', 0)
    time.sleep(0.05)
    d.set_pin('plasmac.move-down', 1)
    time.sleep(0.1)
    d.trace.event('mode2_move_down')
    d.trace.checkpoint('mode2_move_down')
    d.set_pin('plasmac.move-down', 0)
    d.wait_program_done()
    d.trace.event('mode2_cut_done')
    d.trace.checkpoint('mode2_cut_done')


def scenario_t05(d):
    """THC PID, deadband, height override, and top-limit pause."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 1,
        'plasmac.use-auto-volts': 0,
        'plasmac.pid-p-gain': 0.1,
        'plasmac.pid-i-gain': 0.01,
        'plasmac.pid-d-gain': 0.0,
        'plasmac.thc-threshold': 2.0,
        'plasmac.thc-feed-rate': 120.0,
        'plasmac.thc-delay': 0.0,
        'plasmac.height-override': 0.0,
        'plasmac.height-per-volt': 1.0,
        'plasmac.cornerlock-enable': 0,
        'plasmac.voidlock-enable': 0,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 100.0,
    })
    d.power_on()
    d.home()
    d.start_program('long_line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'cut mode')
    time.sleep(0.05)
    d.trace.checkpoint('pid_start')
    d.set_pin('sensor-sim.scripted-voltage', 112.0)
    time.sleep(0.15)
    d.trace.event('pid_step_high')
    d.trace.checkpoint('pid_step_high')
    d.set_pin('sensor-sim.scripted-voltage', 88.0)
    time.sleep(0.15)
    d.trace.event('pid_step_low')
    d.trace.checkpoint('pid_step_low')
    d.set_pin('plasmac.height-override', 1.0)
    time.sleep(0.15)
    d.trace.event('height_override_set')
    d.trace.checkpoint('height_override_set')
    d.set_pin('plasmac.height-override', 0.0)
    d.set_pin('sensor-sim.scripted-voltage', 100.0)
    d.wait_program_done()
    d.trace.event('thc_normal_done')
    d.trace.checkpoint('thc_normal_done')

    # Top soft-limit: demand a large upward THC move until the limit trips.
    d.set_pin('plasmac.pid-p-gain', 1.0)
    d.set_pin('plasmac.pid-i-gain', 0.0)
    d.set_pin('plasmac.thc-feed-rate', 600.0)
    d.set_pin('sensor-sim.scripted-voltage', 60.0)
    d.start_program('long_line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'limit cut mode')
    d.wait(lambda: hal.get_value('plasmac.torch-on') is False and
           hal.get_value('halui.program.is-paused'), 5, 'top limit paused')
    d.wait_pin('plasmac.state-out', 0, 5, 'top limit cleanup idle')
    time.sleep(0.05)
    d.trace.event('top_limit_pause')
    d.trace.checkpoint('top_limit_pause')
    d.abort_program()
    d.trace.event('t05_done')


def scenario_t06(d):
    """Cornerlock and voidlock thresholds/hysteresis."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 1,
        'plasmac.use-auto-volts': 0,
        'plasmac.pid-p-gain': 0.1,
        'plasmac.pid-i-gain': 0.0,
        'plasmac.pid-d-gain': 0.0,
        'plasmac.thc-threshold': 2.0,
        'plasmac.thc-feed-rate': 120.0,
        'plasmac.cornerlock-enable': 1,
        'plasmac.cornerlock-threshold': 50.0,
        'plasmac.voidlock-enable': 0,
        'plasmac.voidlock-slope': 100,
        'plasmac.voidlock-on-cycles': 1,
        'plasmac.voidlock-off-cycles': 10,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 100.0,
    })
    d.power_on()
    d.home()
    d.start_program('long_line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'cut mode')
    time.sleep(0.05)
    d.set_pin('plasmac.cornerlock-threshold', 101.0)
    d.wait_pin('plasmac.cornerlock-is-locked', True, 5, 'cornerlock locked')
    time.sleep(0.05)
    d.trace.event('cornerlock_locked')
    d.trace.checkpoint('cornerlock_locked')
    d.set_pin('plasmac.cornerlock-threshold', 50.0)
    d.wait_pin('plasmac.cornerlock-is-locked', False, 5, 'cornerlock unlocked')
    time.sleep(0.05)
    d.trace.event('cornerlock_unlocked')
    d.trace.checkpoint('cornerlock_unlocked')

    d.set_pin('plasmac.cornerlock-enable', 0)
    d.set_pin('plasmac.voidlock-enable', 1)
    d.set_pin('plasmac.pid-p-gain', 0.0)
    d.set_pin('sensor-sim.scripted-voltage', 100.0)
    d.set_pin('sensor-sim.voltage-dither', 2.0)
    d.wait_pin('plasmac.voidlock-is-locked', True, 2, 'voidlock locked')
    d.trace.event('voidlock_locked')
    d.trace.checkpoint('voidlock_locked')
    d.set_pin('sensor-sim.voltage-dither', 0.0)
    d.wait_pin('plasmac.voidlock-is-locked', False, 2, 'voidlock unlocked')
    time.sleep(0.05)
    d.trace.event('voidlock_unlocked')
    d.trace.checkpoint('voidlock_unlocked')
    d.wait_program_done()
    d.trace.event('t06_done')


def scenario_t08(d):
    """Pierce motion, pierce-end height, puddle jump, and skip settings."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 0,
        'plasmac.pierce-type': 2,
        'plasmac.pierce-motion-delay': 25.0,
        'plasmac.pierce-end-height': 1.0,
        'plasmac.cut-height-delay': 0.04,
        'plasmac.gouge-speed': 200.0,
        'plasmac.gouge-speed-distance': 0.5,
        'plasmac.creep-speed': 500.0,
        'plasmac.creep-speed-distance': 0.5,
        'plasmac.puddle-jump-delay': 0.04,
        'plasmac.puddle-jump-height': 50.0,
        'plasmac.pierce-delay': 0.12,
    })
    d.power_on()
    d.home()
    d.trace.event('ramp_puddle_begin')
    d.run_program('long_line.ngc')
    d.trace.event('ramp_puddle_done')
    d.trace.checkpoint('ramp_puddle_done')

    d.set_pins({
        'plasmac.pierce-type': 1,
        'plasmac.pierce-end-height': 0.0,
        'plasmac.cut-height-delay': 0.0,
        'plasmac.puddle-jump-delay': 0.0,
        'plasmac.puddle-jump-height': 0.0,
        'plasmac.pierce-delay': 0.05,
    })
    d.trace.event('wiggle_begin')
    d.run_program('line.ngc')
    d.trace.event('wiggle_done')
    d.trace.checkpoint('wiggle_done')

    # Two cuts close enough that the second start skips IHS/probing.
    d.set_pins({
        'plasmac.pierce-type': 0,
        'plasmac.pierce-end-height': 0.0,
        'plasmac.cut-height-delay': 0.0,
        'plasmac.puddle-jump-delay': 0.0,
        'plasmac.puddle-jump-height': 0.0,
        'plasmac.pierce-delay': 0.05,
        'plasmac.skip-ihs-distance': 5.0,
    })
    d.trace.event('skip_ihs_begin')
    d.run_program('skip.ngc')
    d.trace.event('skip_ihs_done')
    d.trace.checkpoint('skip_ihs_done')


def scenario_t10(d):
    """Torch control: pulse timing, hold, abort; arc start retries."""
    d.set_pins({
        'plasmac.torch-enable': 1,
        'plasmac.torch-pulse-time': 0.08,
        'plasmac.torch-pulse-hold': 0,
        'plasmac.torch-pulse-abort': 0,
        'plasmac.torch-pulse-start': 0,
    })
    d.power_on()
    d.home()
    # Normal pulse expires on its own.
    d.set_pin('plasmac.torch-pulse-start', 1)
    d.wait_pin('plasmac.state-out', 18, 5, 'torch pulse state')
    d.set_pin('plasmac.torch-pulse-start', 0)
    d.wait_pin('plasmac.torch-on', True, 5, 'torch pulse on')
    d.trace.event('torch_pulse_on')
    d.wait_pin('plasmac.torch-on', False, 5, 'torch pulse off')
    d.wait_pin('plasmac.state-out', 0, 5, 'torch pulse idle')
    d.trace.event('torch_pulse_expired')
    d.trace.checkpoint('torch_pulse_expired')
    time.sleep(0.05)

    # Hold past the programmed time.
    d.set_pin('plasmac.torch-pulse-hold', 1)
    d.set_pin('plasmac.torch-pulse-start', 1)
    d.wait_pin('plasmac.state-out', 18, 5, 'torch hold state')
    d.set_pin('plasmac.torch-pulse-start', 0)
    time.sleep(0.14)
    d.trace.event('torch_pulse_held')
    d.trace.checkpoint('torch_pulse_held')
    d.set_pin('plasmac.torch-pulse-hold', 0)
    d.wait_pin('plasmac.torch-on', False, 5, 'torch hold release')
    d.wait_pin('plasmac.state-out', 0, 5, 'torch hold idle')
    d.trace.event('torch_pulse_hold_done')
    time.sleep(0.05)

    # Abort an active pulse.
    d.set_pin('plasmac.torch-pulse-hold', 1)
    d.set_pin('plasmac.torch-pulse-start', 1)
    d.wait_pin('plasmac.state-out', 18, 5, 'torch abort state')
    d.set_pin('plasmac.torch-pulse-start', 0)
    d.wait_pin('plasmac.torch-on', True, 5, 'torch abort on')
    d.set_pin('plasmac.torch-pulse-abort', 1)
    d.wait_pin('plasmac.torch-on', False, 5, 'torch abort off')
    d.wait_pin('plasmac.state-out', 0, 5, 'torch abort idle')
    d.set_pin('plasmac.torch-pulse-abort', 0)
    d.set_pin('plasmac.torch-pulse-hold', 0)
    d.trace.event('torch_pulse_abort_done')
    d.trace.checkpoint('torch_pulse_abort_done')
    time.sleep(0.05)

    # Arc start exhaustion: two failed starts, then program pause.
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.arc-fail-delay': 0.05,
        'plasmac.restart-delay': 0.05,
        'plasmac.arc-max-starts': 2,
        'plasmac.ok-sample-counts': 1,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 0.0,
    })
    d.start_program('line.ngc')
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5,
           'arc fail program paused')
    d.wait_pin('plasmac.state-out', 0, 5, 'arc fail cleanup idle')
    time.sleep(0.05)
    d.trace.event('arc_fail_paused')
    d.trace.checkpoint('arc_fail_paused')


def scenario_t12(d):
    """Recovery and consumable change offsets, then paused motion."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 0,
        'plasmac.x-offset': 20000,
        'plasmac.y-offset': 10000,
        'plasmac.xy-feed-rate': 600.0,
        'plasmac.cut-recovery': 0,
        'plasmac.consumable-change': 0,
        'plasmac.paused-motion-speed': 0.0,
        'plasmac.laser-recovery-start': 0,
        'plasmac.laser-x-offset': 0,
        'plasmac.laser-y-offset': 0,
    })
    d.power_on()
    d.home()
    d.start_program('long_line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'cut mode')
    d.c.auto(linuxcnc.AUTO_PAUSE)
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5, 'program paused')
    d.wait_pin('plasmac.state-out', 0, 5, 'paused cleanup idle')
    d.trace.event('paused_at_idle')
    d.trace.checkpoint('paused_at_idle')

    d.set_pin('plasmac.cut-recovery', 1)
    d.wait_pin('plasmac.state-out', 25, 5, 'cut recovery on')
    d.wait_pin('plasmac.cut-recovering', True, 5, 'cut recovering true')
    time.sleep(0.15)
    d.trace.event('cut_recovery_on')
    d.trace.checkpoint('cut_recovery_on')
    # Laser recovery alignment adds the laser X/Y offsets on top of the
    # active cut-recovery offset and reports the alignment state.
    d.set_pins({
        'plasmac.laser-x-offset': 10000,
        'plasmac.laser-y-offset': 5000,
        'plasmac.laser-recovery-start': 1,
    })
    d.wait_pin('plasmac.laser-recovery-state', 3, 5, 'laser recovery aligned')
    time.sleep(0.05)
    d.trace.event('laser_recovery_aligned')
    d.trace.checkpoint('laser_recovery_aligned')
    d.set_pins({
        'plasmac.laser-recovery-start': 0,
        'plasmac.laser-x-offset': 0,
        'plasmac.laser-y-offset': 0,
    })

    d.set_pin('plasmac.cut-recovery', 0)
    d.wait_pin('plasmac.state-out', 0, 5, 'cut recovery off')
    time.sleep(0.1)
    d.trace.event('cut_recovery_off')
    d.trace.checkpoint('cut_recovery_off')

    d.set_pin('plasmac.consumable-change', 1)
    d.wait_pin('plasmac.state-out', 23, 5, 'consumable change on')
    d.wait_pin('plasmac.consumable-changing', True, 5, 'consumable changing true')
    time.sleep(0.15)
    d.trace.event('consumable_on')
    d.trace.checkpoint('consumable_on')
    d.set_pin('plasmac.consumable-change', 0)
    d.wait_pin('plasmac.state-out', 0, 5, 'consumable change off')
    time.sleep(0.1)
    d.trace.event('consumable_off')
    d.trace.checkpoint('consumable_off')

    # Paused motion resumes at the configured adaptive multiplier.
    d.set_pin('plasmac.paused-motion-speed', 0.5)
    d.wait_pin('plasmac.state-out', 19, 5, 'paused motion state')
    d.wait_pin('plasmac.paused-motion', True, 5, 'paused motion active')
    time.sleep(0.05)
    d.trace.event('paused_motion')
    d.trace.checkpoint('paused_motion')
    d.set_pin('plasmac.paused-motion-speed', 0.0)
    d.wait(lambda: hal.get_value('plasmac.state-out') == 0 and
           (hal.get_value('halui.program.is-paused') or
            hal.get_value('halui.program.is-idle')), 8, 'paused motion end')
    time.sleep(0.05)
    d.trace.event('paused_motion_end')
    d.trace.checkpoint('paused_motion_end')
    d.trace.event('t12_done')


def scenario_t07(d):
    """Probing/sensors: ohmic probe, probe test, breakaway, ohmic test."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.ohmic-probe-enable': 1,
        'plasmac.ohmic-probe-offset': 0.5,
        'plasmac.ohmic-max-attempts': 1,
        'plasmac.probe-test': 0,
        'plasmac.ohmic-test': 0,
        'sensor-sim.float-trip-height': 89.0,
        'sensor-sim.ohmic-trip-height': 89.5,
        'sensor-sim.force-breakaway': 0,
    })
    d.power_on()
    d.home()
    d.trace.event('ohmic_probe_begin')
    d.run_program('line.ngc')
    d.trace.event('ohmic_probe_done')
    d.trace.checkpoint('ohmic_probe_done')

    # Offset probing uses an X/Y probe offset then returns before cutting.
    d.set_pins({'plasmac.offset-probe-x': 1.0,
                'plasmac.offset-probe-y': 0.5,
                'plasmac.offset-probe-delay': 0.0})
    d.trace.event('offset_probe_begin')
    d.run_program('line.ngc')
    d.trace.event('offset_probe_done')
    d.trace.checkpoint('offset_probe_done')
    d.set_pins({'plasmac.offset-probe-x': 0.0,
                'plasmac.offset-probe-y': 0.0})

    # Probe test: enter PROBE_TEST, hold until the input is released.
    d.set_pin('plasmac.probe-test', 1)
    d.wait(lambda: hal.get_value('plasmac.probe-test-error') is False and
           hal.get_value('plasmac.state-out') == 21, 8, 'probe test state')
    d.trace.event('probe_test_hold')
    d.trace.checkpoint('probe_test_hold')
    d.set_pin('plasmac.probe-test', 0)
    d.wait_pin('plasmac.state-out', 0, 8, 'probe test end')
    time.sleep(0.05)
    d.trace.event('probe_test_done')
    d.trace.checkpoint('probe_test_done')

    # Breakaway during probe test raises probe-test-error.
    d.set_pin('sensor-sim.force-breakaway', 1)
    d.set_pin('plasmac.probe-test', 1)
    d.wait(lambda: hal.get_value('plasmac.probe-test-error') is True and
           hal.get_value('plasmac.state-out') == 21, 8, 'probe test error')
    d.trace.event('probe_test_breakaway')
    d.trace.checkpoint('probe_test_breakaway')
    d.set_pin('plasmac.probe-test', 0)
    d.set_pin('sensor-sim.force-breakaway', 0)
    d.wait_pin('plasmac.state-out', 0, 8, 'probe test error end')
    time.sleep(0.05)
    d.trace.event('probe_test_error_done')
    d.trace.checkpoint('probe_test_error_done')

    # Ohmic short test while idle.
    d.set_pin('plasmac.ohmic-test', 1)
    d.wait_pin('plasmac.state-out', 20, 5, 'ohmic test state')
    time.sleep(0.05)
    d.trace.event('ohmic_test_hold')
    d.trace.checkpoint('ohmic_test_hold')
    d.set_pin('plasmac.ohmic-test', 0)
    d.wait_pin('plasmac.state-out', 0, 5, 'ohmic test end')
    time.sleep(0.05)
    d.trace.event('ohmic_test_done')
    d.trace.checkpoint('ohmic_test_done')

    # Tube mode asserts probe-out while the float switch is active at idle.
    d.set_pin('plasmac.tube-cut', 1)
    d.set_pin('sensor-sim.force-float', 1)
    d.wait_pin('plasmac.probe-out', True, 5, 'tube probe out')
    time.sleep(0.05)
    d.trace.event('tube_probe_out')
    d.trace.checkpoint('tube_probe_out')
    d.set_pin('sensor-sim.force-float', 0)
    d.wait_pin('plasmac.probe-out', False, 5, 'tube probe in')
    d.set_pin('plasmac.tube-cut', 0)
    d.trace.event('tube_probe_in')
    d.trace.checkpoint('tube_probe_in')

    # Offset setting deploys the probe/scribe while idle.
    d.set_pin('plasmac.offset-set-probe', 1)
    d.wait_pin('plasmac.ohmic-enable', True, 5, 'offset probe deploy')
    d.trace.event('offset_set_probe')
    d.trace.checkpoint('offset_set_probe')

    # Ohmic sense relay debounce on/off.
    d.set_pins({
        'plasmac.ohmic-sense-on-delay': 1,
        'plasmac.ohmic-sense-off-delay': 1,
    })
    d.set_pin('plasmac.ohmic-sense-in', 1)
    d.wait_pin('plasmac.ohmic-sense-out', True, 5, 'ohmic sense on')
    d.trace.event('ohmic_sense_on')
    d.trace.checkpoint('ohmic_sense_on')
    d.set_pin('plasmac.ohmic-sense-in', 0)
    d.wait_pin('plasmac.ohmic-sense-out', False, 5, 'ohmic sense off')
    d.trace.event('ohmic_sense_off')
    d.trace.checkpoint('ohmic_sense_off')
    d.set_pin('plasmac.offset-set-probe', 0)
    d.wait_pin('plasmac.ohmic-enable', False, 5, 'offset probe release')

    d.set_pin('plasmac.offset-set-scribe', 1)
    d.wait_pin('plasmac.scribe-arm', True, 5, 'offset scribe arm')
    d.trace.event('offset_set_scribe')
    d.trace.checkpoint('offset_set_scribe')
    d.set_pin('plasmac.offset-set-scribe', 0)
    d.wait_pin('plasmac.scribe-arm', False, 5, 'offset scribe release')

    # Override jog inhibit while a sensor is active at idle.
    d.set_pin('sensor-sim.force-float', 1)
    d.wait_pin('plasmac.jog-inhibit', True, 5, 'jog inhibit')
    d.trace.event('jog_inhibit')
    d.trace.checkpoint('jog_inhibit')
    d.set_pin('plasmac.override-jog', 1)
    d.wait_pin('plasmac.jog-inhibit', False, 5, 'jog override')
    d.trace.event('jog_override')
    d.trace.checkpoint('jog_override')
    d.set_pins({'plasmac.override-jog': 0, 'sensor-sim.force-float': 0})


def scenario_t13(d):
    """Scribe, spotting, laser, and tube-specific paths."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 0,
        'plasmac.multi-tool': 1,
        'plasmac.scribe-arm-delay': 0.05,
        'plasmac.scribe-on-delay': 0.05,
        'plasmac.spotting-threshold': 80.0,
        'plasmac.spotting-time': 100.0,
        'plasmac.laser-mode': 0,
        'plasmac.tube-cut': 0,
    })
    d.power_on()
    d.home()
    d.trace.event('scribe_begin')
    d.start_program('scribe.ngc')
    d.wait_pin('plasmac.state-out', 22, 5, 'scribe state')
    d.wait_pin('plasmac.scribe-arm', True, 5, 'scribe arm on')
    d.trace.checkpoint('scribe_arm_on')
    d.wait_pin('plasmac.scribe-on', True, 5, 'scribe on')
    d.trace.checkpoint('scribe_on')
    d.wait_program_done()
    d.trace.event('scribe_done')
    d.trace.checkpoint('scribe_done')

    # Laser-mode cut keeps the normal torch height path.
    d.set_pin('plasmac.laser-mode', 1)
    d.set_pin('plasmac.thc-enable', 1)
    d.set_pins({'plasmac.pid-p-gain': 0.1, 'plasmac.pid-i-gain': 0.0,
                'plasmac.pid-d-gain': 0.0, 'plasmac.thc-threshold': 2.0,
                'plasmac.thc-feed-rate': 120.0, 'plasmac.thc-delay': 0.0,
                })
    d.trace.event('laser_begin')
    d.run_program('line.ngc')
    d.trace.event('laser_done')
    d.trace.checkpoint('laser_done')

    # Spotting: torch stays on for spotting-time after crossing the threshold.
    d.set_pin('plasmac.laser-mode', 0)
    d.set_pin('plasmac.thc-enable', 0)
    d.set_pins({
        'plasmac.spotting-threshold': 80.0,
        'plasmac.spotting-time': 50.0,
        'plasmac.arc-fail-delay': 0.5,
        'sensor-sim.scripted-voltage': 100.0,
        'sensor-sim.voltage-override': 1,
    })
    d.trace.event('spot_begin')
    d.run_program('spot.ngc')
    d.trace.event('spot_done')
    d.trace.checkpoint('spot_done')
    d.set_pin('sensor-sim.voltage-override', 0)

    # Tube mode bypasses IHS/probing and cuts without a probe cycle.
    d.set_pin('plasmac.tube-cut', 1)
    d.trace.event('tube_begin')
    d.run_program('tube.ngc')
    d.trace.event('tube_done')
    d.trace.checkpoint('tube_done')
    d.set_pin('plasmac.tube-cut', 0)


def scenario_t14(d):
    """Faults and safety: sensor trip, offset limit, invalid pierce height."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 0,
        'plasmac.pierce-height': 3.0,
        'plasmac.cut-height': 2.0,
        'plasmac.offsets-limited': 0,
        'sensor-sim.force-breakaway': 0,
        'sensor-sim.voltage-override': 0,
    })
    d.power_on()
    d.home()

    # Dry run must not probe, pierce, or fire the torch.
    d.set_pin('plasmac.dry-run', 1)
    d.run_program('line.ngc')
    d.trace.event('dry_run_done')
    d.trace.checkpoint('dry_run_done')
    d.set_pin('plasmac.dry-run', 0)

    # Breakaway during cut.
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'breakaway cut mode')
    time.sleep(0.05)
    d.set_pin('sensor-sim.force-breakaway', 1)
    d.wait_pin('plasmac.state-out', 15, 5, 'breakaway MAX_HEIGHT')
    d.set_pin('sensor-sim.force-breakaway', 0)
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5, 'breakaway paused')
    d.wait_pin('plasmac.state-out', 0, 5, 'breakaway cleanup')
    time.sleep(0.05)
    d.trace.event('breakaway_trip')
    d.trace.checkpoint('breakaway_trip')
    d.abort_program()

    # Offset-limit violation during cut.
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'limit cut mode')
    time.sleep(0.05)
    d.set_pin('plasmac.offsets-limited', 1)
    d.wait_pin('plasmac.state-out', 15, 5, 'offset limit MAX_HEIGHT')
    d.set_pin('plasmac.offsets-limited', 0)
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5, 'offset limit paused')
    d.wait_pin('plasmac.state-out', 0, 5, 'offset limit cleanup')
    time.sleep(0.05)
    d.trace.event('offset_limit_trip')
    d.trace.checkpoint('offset_limit_trip')
    d.abort_program()

    # Low-cut-voltage trip during a THC-enabled cut.
    d.set_pins({
        'plasmac.thc-enable': 1,
        'plasmac.use-auto-volts': 0,
        'plasmac.low-cut-volts': 95,
        'plasmac.pid-p-gain': 0.0,
        'plasmac.pid-i-gain': 0.0,
        'plasmac.pid-d-gain': 0.0,
        'plasmac.height-override': 0.0,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 100.0,
    })
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'low cut cut mode')
    d.wait_pin('plasmac.thc-active', True, 5, 'low cut thc active')
    time.sleep(0.05)
    d.set_pin('sensor-sim.scripted-voltage', 90.0)
    d.wait(lambda: hal.get_value('plasmac.torch-on') is False and
           hal.get_value('halui.program.is-paused'), 5, 'low cut paused')
    d.wait_pin('plasmac.state-out', 0, 5, 'low cut cleanup')
    time.sleep(0.05)
    d.trace.event('low_cut_trip')
    d.trace.checkpoint('low_cut_trip')
    d.abort_program()
    d.set_pins({
        'plasmac.thc-enable': 0,
        'plasmac.low-cut-volts': 0,
        'sensor-sim.voltage-override': 0,
        'sensor-sim.scripted-voltage': 0.0,
    })

    # External torch-off input (motion digital out 3) must stop the torch.
    d.start_program('torch_off.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'torch-off cut mode')
    d.wait_pin('plasmac.torch-on', False, 5, 'external torch off')
    time.sleep(0.05)
    d.trace.event('external_torch_off')
    d.trace.checkpoint('external_torch_off')
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5,
           'torch-off arc lost pause')
    d.wait_pin('plasmac.state-out', 0, 5, 'torch-off cleanup')
    d.abort_program()

    # Invalid zero pierce height must pause rather than start the torch.  End
    # the scenario at the pause so the one-cycle END_JOB transient is not part
    # of the sampled contract.
    d.set_pin('plasmac.pierce-height', 0.0)
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 15, 8, 'invalid height MAX_HEIGHT')
    d.set_pin('plasmac.pierce-height', 3.0)
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 8,
           'invalid height paused')
    d.wait_pin('plasmac.torch-on', False, 5, 'invalid height torch off')
    time.sleep(0.05)
    d.trace.event('invalid_pierce_height')
    d.trace.checkpoint('invalid_pierce_height')
    d.trace.event('t14_done')


def scenario_t15(d):
    """Deterministic randomized soak across three cut configurations."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 0,
        'sensor-sim.voltage-override': 0,
    })
    d.power_on()
    d.home()
    for index in range(3):
        d.set_pins({
            'plasmac.pierce-type': index,
            'plasmac.pierce-delay': 0.04 + 0.01 * index,
            'plasmac.puddle-jump-delay': 0.02 if index == 2 else 0.0,
            'plasmac.puddle-jump-height': 50.0 if index == 2 else 0.0,
            'plasmac.cut-height-delay': 0.02 if index == 2 else 0.0,
        })
        d.trace.event(f'soak_cut_{index}_begin')
        d.run_program('line.ngc')
        d.trace.event(f'soak_cut_{index}_done')
        d.trace.checkpoint(f'soak_cut_{index}')


def scenario_t16(d):
    """Performance: .tmax budget, sampler integrity, and thread order."""
    d.set_pins({'plasmac.mode': 0, 'plasmac.thc-enable': 0})
    d.power_on()
    d.home()
    d.run_program('line.ngc')  # warm-up
    component_names = {
        'plasmac', 'arc', 'program', 'probe', 'torch', 'pierce',
        'thc', 'cut', 'recovery', 'scribe',
    }
    tmax_pins = []
    for pin in hal.get_info_pins():
        name = pin.get('NAME', '')
        if name.endswith('.tmax') and name.split('.', 1)[0] in component_names:
            tmax_pins.append(name)
            try:
                hal.set_p(name, 0.0)
            except Exception:
                pass
    order_text = ''
    try:
        order_text = subprocess.check_output(
            ['halcmd', 'show', 'thread'], text=True, stderr=subprocess.STDOUT)
    except Exception as exc:
        order_text = f'ERROR: {exc}'
    # Measure in short windows during a cut.  On POSIX non-realtime hosts a
    # single scheduler preemption can dominate .tmax, so take the minimum
    # window maximum per component; this still exercises the real thread
    # order and every function on every servo cycle.
    d.start_program('long_line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'timing cut mode')
    tmax_min = {}
    tmax_max = {}
    start = time.time()
    while time.time() - start < 4.0:
        d.poll()
        if hal.get_value('plasmac.state-out') != 11:
            break
        for name in tmax_pins:
            try:
                hal.set_p(name, 0.0)
            except Exception:
                pass
        time.sleep(0.02)
        for name in tmax_pins:
            try:
                value = hal.get_value(name)
            except Exception:
                continue
            if value <= 0.0:
                continue
            if name not in tmax_min or value < tmax_min[name]:
                tmax_min[name] = value
            if name not in tmax_max or value > tmax_max[name]:
                tmax_max[name] = value
    d.wait_program_done()
    d.trace.event('tmax_report', tmax=tmax_min, tmax_max=tmax_max,
                  thread_order=order_text)
    d.trace.checkpoint('performance_done')


def scenario_dropin(d):
    """Load the real QtPlasmaC HAL netlist and run one complete cut."""
    d.set_pins({'plasmac.mode': 0, 'plasmac.thc-enable': 0})
    d.trace.event('power_on_begin')
    d.power_on()
    d.trace.event('power_on_done')
    d.home()
    d.trace.event('program_idle')
    d.trace.checkpoint('program_idle')
    d.trace.event('cut_begin')
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'dropin cut active')
    time.sleep(0.05)
    d.trace.event('cut_active')
    d.trace.checkpoint('cut_active')
    d.wait_program_done()
    d.trace.event('cut_done')
    d.trace.checkpoint('cut_done')


def scenario_t17(d):
    """Auto-voltage target averaging must not leak across sequential cuts."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 0,
        'plasmac.use-auto-volts': 1,
        'plasmac.thc-auto': 0,
        'plasmac.thc-delay': 0.0,
        'plasmac.pid-p-gain': 0.0,
        'plasmac.pid-i-gain': 0.0,
        'plasmac.pid-d-gain': 0.0,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 100.0,
    })
    d.power_on()
    d.home()

    # First cut ends before the very large averaging window completes.
    d.set_pin('plasmac.target-samples', 100000)
    d.trace.event('partial_cut_begin')
    d.run_program('line.ngc')
    d.trace.event('partial_cut_done')
    d.trace.checkpoint('partial_cut_done')

    # An intervening fixed-voltage cut leaves any stale sum untouched in the
    # baseline; the candidate clears its state at the next new cut.
    d.set_pin('plasmac.use-auto-volts', 0)
    d.run_program('line.ngc')
    d.trace.event('fixed_cut_done')
    d.trace.checkpoint('fixed_cut_done')

    # Second auto-voltage cut: candidate target must equal this cut's own
    # voltage, while the untouched baseline includes the stale partial sum.
    d.set_pin('plasmac.use-auto-volts', 1)
    d.set_pin('plasmac.target-samples', 10)
    d.set_pin('sensor-sim.scripted-voltage', 120.0)
    d.trace.event('auto_cut_begin')
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'auto cut mode')
    d.wait(lambda: hal.get_value('plasmac.target-volts') != 0.0, 5,
           'auto target acquired')
    time.sleep(0.05)
    d.trace.event('auto_target')
    d.trace.checkpoint('auto_target')
    d.wait_program_done()
    d.trace.event('auto_cut_done')
    d.trace.checkpoint('auto_cut_done')

    # Invalid sample counts must not silently disable target acquisition.
    d.set_pin('plasmac.target-samples', 0)
    d.set_pin('sensor-sim.scripted-voltage', 80.0)
    d.trace.event('invalid_samples_begin')
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'invalid samples cut mode')
    time.sleep(0.15)
    d.trace.event('invalid_samples_target')
    d.trace.checkpoint('invalid_samples_target')
    d.wait_program_done()
    d.trace.event('invalid_samples_done')
    d.trace.checkpoint('invalid_samples_done')
    d.set_pin('plasmac.target-samples', 6)

    # A tiny nonzero average must stay nonzero (exact zero test, LB-07).
    d.set_pins({
        'plasmac.mode': 1,
        'plasmac.target-samples': 1,
        'plasmac.zero-window': 0.0,
        'sensor-sim.force-arc-ok': 1,
        'sensor-sim.scripted-voltage': 0.001,
    })
    d.trace.event('tiny_target_begin')
    d.start_program('line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'tiny target cut mode')
    time.sleep(0.15)
    d.trace.event('tiny_target')
    d.trace.checkpoint('tiny_target')
    d.wait_program_done()
    d.trace.event('tiny_target_done')
    d.trace.checkpoint('tiny_target_done')
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.target-samples': 6,
        'plasmac.zero-window': 0.1,
        'sensor-sim.force-arc-ok': 0,
        'sensor-sim.scripted-voltage': 100.0,
    })


def scenario_t18(d):
    """Bottom Z soft limit: THC drives down until the limit pauses the cut."""
    d.set_pins({
        'plasmac.mode': 0,
        'plasmac.thc-enable': 1,
        'plasmac.use-auto-volts': 0,
        'plasmac.pid-p-gain': 25.0,
        'plasmac.pid-i-gain': 0.0,
        'plasmac.pid-d-gain': 0.0,
        'plasmac.thc-threshold': 0.0,
        'plasmac.thc-feed-rate': 3000.0,
        'plasmac.thc-delay': 0.0,
        'plasmac.height-override': 0.0,
        'plasmac.cornerlock-enable': 0,
        'plasmac.voidlock-enable': 0,
        'plasmac.resolution': 1,
        'plasmac.cut-feed-rate': 200.0,
        'sensor-sim.voltage-override': 1,
        'sensor-sim.scripted-voltage': 140.0,
    })
    d.power_on()
    d.home()
    d.start_program('long_line.ngc')
    d.wait_pin('plasmac.state-out', 11, 8, 'bottom limit cut mode')
    d.wait_pin('plasmac.torch-on', False, 8, 'bottom limit torch off')
    d.trace.checkpoint('bottom_limit_off')
    d.wait(lambda: hal.get_value('halui.program.is-paused'), 5,
           'bottom limit paused')
    d.wait_pin('plasmac.state-out', 0, 8, 'bottom limit cleanup')
    time.sleep(0.05)
    d.trace.event('bottom_limit_pause')
    d.trace.checkpoint('bottom_limit_pause')
    d.abort_program()


def scenario_t19(d):
    """Run a stock PlasmaC sample and verify the torch height sequence."""
    d.set_pins({'plasmac.mode': 0, 'plasmac.thc-enable': 0})
    d.power_on()
    d.home()
    program = os.path.join(SAMPLES_DIR, 'metric_line.ngc')
    d.trace.event('sample_begin', program=os.path.basename(program))
    d.start_program(program)
    d.wait_pin('plasmac.state-out', 2, 8, 'sample probe down')
    time.sleep(0.03)
    d.trace.checkpoint('probe_down')
    # Track the retract to pierce height and the axis descent until cut mode.
    max_z = None
    min_axis = None
    deadline = time.time() + 15
    while time.time() < deadline:
        d.poll()
        z = hal.get_value('plasmac.z-offset-counts')
        axis_z = hal.get_value('plasmac.axis-z-position')
        max_z = z if max_z is None else max(max_z, z)
        min_axis = axis_z if min_axis is None else min(min_axis, axis_z)
        if hal.get_value('plasmac.state-out') == 11:
            break
        time.sleep(0.005)
    d.trace.event('height_extremes', max_z_offset=max_z, min_axis_z=min_axis)
    d.wait_pin('plasmac.state-out', 11, 8, 'sample cut mode')
    d.wait_pin('plasmac.torch-on', True, 5, 'sample torch on')
    time.sleep(0.15)
    d.trace.checkpoint('cutting')
    d.wait_program_done(timeout=50)
    d.trace.event('sample_done')
    d.trace.checkpoint('sample_done')


SCENARIOS = {
    't01': scenario_t01,
    't15': scenario_t15,
    't16': scenario_t16,
    't14': scenario_t14,
    't13': scenario_t13,
    't07': scenario_t07,
    't12': scenario_t12,
    't10': scenario_t10,
    't08': scenario_t08,
    't06': scenario_t06,
    't05': scenario_t05,
    't04': scenario_t04,
    't02': scenario_t02,
    't03': scenario_t03,
    't09': scenario_t09,
    't11': scenario_t11,
    'dropin': scenario_dropin,
    't17': scenario_t17,
    't18': scenario_t18,
    't19': scenario_t19,
}


def main():
    driver = Driver()
    try:
        driver.run()
    except Exception as exc:
        driver.trace.event('exception', message=str(exc))
        print(f'test-ui: {exc}', file=sys.stderr, flush=True)
        driver.trace.close()
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
