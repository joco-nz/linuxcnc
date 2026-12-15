#!/usr/bin/env python3
"""Deterministic user-space sensor/torch simulator for headless PlasmaC tests.

The simulator models the physical table sensors used by the headless
baseline/candidate LinuxCNC configurations:

* reactive float/ohmic switches based on the Z feedback position,
* breakaway, float, and ohmic fault injection pins,
* a deterministic external arc-ok signal,
* an optional voltage override in front of sim-torch's voltage output.

All values are driven by explicit pins so baseline and candidate runs receive
the same scripted inputs.
"""

import time
import hal


def _bool_in(h, name):
    h.newpin(name, hal.Type.BOOL, hal.Dir.IN)


def main():
    h = hal.component('sensor-sim')
    h.newpin('z-position-in', hal.Type.REAL, hal.Dir.IN)
    h.newpin('torch-on-in', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('torch-voltage-in', hal.Type.REAL, hal.Dir.IN)
    h.newpin('float-trip-height', hal.Type.REAL, hal.Dir.IN)
    h.newpin('ohmic-trip-height', hal.Type.REAL, hal.Dir.IN)
    h.newpin('sensor-hysteresis', hal.Type.REAL, hal.Dir.IN)
    h.newpin('force-float', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('force-ohmic', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('force-breakaway', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('scripted-voltage', hal.Type.REAL, hal.Dir.IN)
    h.newpin('voltage-dither', hal.Type.REAL, hal.Dir.IN)
    h.newpin('voltage-override', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('arc-ok-auto', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('force-arc-ok', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('arc-ok-drop', hal.Type.BOOL, hal.Dir.IN)
    h.newpin('float-out', hal.Type.BOOL, hal.Dir.OUT)
    h.newpin('ohmic-out', hal.Type.BOOL, hal.Dir.OUT)
    h.newpin('breakaway-out', hal.Type.BOOL, hal.Dir.OUT)
    h.newpin('arc-voltage-out', hal.Type.REAL, hal.Dir.OUT)
    h.newpin('arc-ok-out', hal.Type.BOOL, hal.Dir.OUT)

    h['float-trip-height'] = 89.0
    h['ohmic-trip-height'] = 89.0
    h['sensor-hysteresis'] = 0.5
    h['arc-ok-auto'] = True
    h['scripted-voltage'] = 0.0
    h['voltage-dither'] = 0.0
    h['voltage-override'] = False
    h.ready()

    float_on = False
    ohmic_on = False
    dither_sign = 1.0
    try:
        while hal.component_exists('motmod'):
            z = h['z-position-in']
            hyst = h['sensor-hysteresis']

            if h['force-float'] or z <= h['float-trip-height']:
                float_on = True
            elif float_on and z > h['float-trip-height'] + hyst:
                float_on = False

            if h['force-ohmic'] or z <= h['ohmic-trip-height']:
                ohmic_on = True
            elif ohmic_on and z > h['ohmic-trip-height'] + hyst:
                ohmic_on = False

            h['float-out'] = float_on
            h['ohmic-out'] = ohmic_on
            h['breakaway-out'] = bool(h['force-breakaway'])

            dither = h['voltage-dither']
            if dither:
                dither_sign = -dither_sign
            else:
                dither_sign = 1.0
            if h['voltage-override']:
                h['arc-voltage-out'] = h['scripted-voltage'] + dither_sign * dither
            else:
                h['arc-voltage-out'] = h['torch-voltage-in'] + dither_sign * dither

            if h['force-arc-ok']:
                h['arc-ok-out'] = True
            elif h['arc-ok-auto'] and h['torch-on-in'] and not h['arc-ok-drop']:
                h['arc-ok-out'] = True
            else:
                h['arc-ok-out'] = False

            time.sleep(0.001)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as exc:  # pragma: no cover - diagnostic path
        print(f'sensor-sim: {exc}', flush=True)


if __name__ == '__main__':
    main()
