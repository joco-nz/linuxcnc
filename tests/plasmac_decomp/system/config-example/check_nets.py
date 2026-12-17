#!/usr/bin/env python3
"""Compare external plasmac.* net membership between the stock QtPlasmaC
config and the documented C10 config.

Every external plasmac pin that is netted in the baseline must be netted to
the same signal and the same peers in the candidate.  The only allowed
additions are the generated offset-feedback converter taps.
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
CFG = ROOT / 'configs' / 'sim' / 'qtplasmac'

BASELINE = [
    CFG / 'qtplasmac_metric.hal',
    CFG / 'sim_postgui.hal',
    CFG / 'custom_postgui.hal',
]
CANDIDATE = [
    CFG / 'qtplasmac_metric_c10.hal',
    CFG / 'qtplasmac_comp.hal',
    CFG / 'sim_postgui.hal',
    CFG / 'custom_postgui.hal',
    CFG / 'qtplasmac_c10_links.hal',
]

# Generated offset-counts feedback: C10 counts also feed the real->sint
# converters used by the decomposed components.
ALLOWED_ADDITIONS = {
    'plasmac.x-offset-counts': {'x_feedback.in'},
    'plasmac.y-offset-counts': {'y_feedback.in'},
    'plasmac.z-offset-counts': {'z_feedback.in'},
}


def net_members(files):
    members = {}
    for path in files:
        if not path.exists():
            continue
        for line in path.read_text().splitlines():
            line = line.split('#', 1)[0].strip()
            if not line.startswith('net '):
                continue
            fields = line.split()
            signal = fields[1]
            pins = [token for token in fields[2:]
                    if token not in ('=>', '<=') and '.' in token]
            for pin in pins:
                entry = members.setdefault(pin, {signal})
                entry.add(signal)
                entry.update(other for other in pins if other != pin)
    return members


def main():
    baseline = net_members(BASELINE)
    candidate = net_members(CANDIDATE)
    external = {pin for pin in baseline if pin.startswith('plasmac.')}

    errors = []
    for pin in sorted(external):
        if pin not in candidate:
            errors.append(f'{pin} is netted in baseline but not in candidate')
            continue
        allowed = ALLOWED_ADDITIONS.get(pin, set())
        extra = candidate[pin] - baseline[pin]
        missing = baseline[pin] - candidate[pin]
        if missing:
            errors.append(f'{pin} lost net members {sorted(missing)}')
        if extra - allowed:
            errors.append(f'{pin} gained unapproved net members '
                          f'{sorted(extra - allowed)}')
    for pin, additions in ALLOWED_ADDITIONS.items():
        if pin in baseline and not additions <= candidate.get(pin, set()):
            errors.append(f'{pin} is missing the expected converter tap(s) '
                          f'{sorted(additions - candidate.get(pin, set()))}')

    if errors:
        print('FAIL: external plasmac net membership')
        for error in errors:
            print(f'  {error}')
        return 1
    print(f'PASS: {len(external)} external plasmac nets match the baseline '
          f'({len(ALLOWED_ADDITIONS)} approved converter taps)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
