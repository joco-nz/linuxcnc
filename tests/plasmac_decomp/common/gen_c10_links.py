#!/usr/bin/env python3
"""Generate the C10 <-> decomposed-component HAL link file.

The external `plasmac.*` pin contract lives on C10.  For every external pin
that a subcomponent consumes, C10 exposes an additional `<pin>-mirror` output
and this generator wires it to the matching subcomponent input.  It also wires
component status back into C10, C10 command outputs into the components, and
the offset-feedback converters.

The output is deterministic: nets are emitted in the order of the tables below
and `--thread` only changes the `addf` thread name.
"""
from pathlib import Path
import re, sys

ROOT = Path(__file__).resolve().parents[3]
BASELINE = ROOT / 'tests/plasmac_decomp/compat/pins.baseline'
args = [a for a in sys.argv[1:]]
THREAD = 'servo'
if '--thread' in args:
    i = args.index('--thread')
    if i + 1 >= len(args):
        raise SystemExit('--thread requires a thread name')
    THREAD = args[i + 1]
    del args[i:i + 2]
OUT = Path(args[0]) if args else Path(__file__).resolve().parent / 'plasmac_c10_links.hal'

COMPONENTS = {
    'arc': 'plasma_arc', 'program': 'plasma_program', 'probe': 'plasma_probe',
    'torch': 'plasma_torch', 'pierce': 'plasma_pierce', 'thc': 'plasma_thc',
    'cut': 'plasma_cut', 'recovery': 'plasma_recovery', 'scribe': 'plasma_scribe',
}
C10 = 'plasmac'

# Approved external pin type divergences from the unmodified baseline component.
# LA-05: the candidate aligns low-cut-volts with the real-valued volt pins.
EXTERNAL_TYPE_OVERRIDES = {
    'low-cut-volts': 'real',
}

def hal(comp, pin):
    """Return a HAL pin name using the component underscore convention."""
    return f'{comp}.{pin.replace("_", "-")}'

def parse_pins(path):
    """Return ({pin: (dir,type)}, {pin_name: dir}) for a .comp file."""
    text = path.read_text()
    pins = {}
    for m in re.finditer(r'^pin\s+(in|out|io)\s+(bool|sint|real|uint)\s+([A-Za-z0-9_]+)', text, re.M):
        pins[m.group(3)] = (m.group(1), m.group(2))
    return pins

comp_pins = {name: parse_pins(ROOT / 'src/hal/components' / f'{comp}.comp')
             for name, comp in COMPONENTS.items()}
c10_pins = parse_pins(ROOT / 'src/hal/components/plasma_controller.comp')
external = []
for line in BASELINE.read_text().splitlines():
    if not line.strip():
        continue
    fname, typ, direction = line.split()
    pname = fname.split('.', 1)[1]
    typ = EXTERNAL_TYPE_OVERRIDES.get(pname, typ)
    if pname in ('time', 'tmax-increased'):
        continue
    external.append((pname, typ, direction))

# Explicit component-to-component nets: signal -> (source comp.pin, sinks [comp.pin])
# Pin names here use component HAL underscore style converted by hal().
internal_nets = [
    ('arc-voltage-out', 'arc.arc_voltage_out', ['thc.arc_voltage', 'cut.arc_voltage', 'torch.arc_voltage_in']),
    ('arc-ok-out', 'arc.arc_ok_out', ['torch.arc_ok_in', 'cut.arc_ok_in', 'thc.arc_ok_in']),
    ('arc-voltage-average', 'arc.arc_voltage_average', ['cut.arc_voltage_average']),
    ('arc-voltage-average-valid', 'arc.arc_voltage_average_valid', ['cut.arc_voltage_average_valid']),
    ('c3-pierce-target', 'probe.pierce_target', ['pierce.pierce_target']),
    ('c3-pierce-end-target', 'probe.pierce_end_target', ['pierce.pierce_end_target']),
    ('c3-puddle-target', 'probe.puddle_jump_target', ['pierce.puddle_jump_target']),
    ('c3-cut-target', 'probe.cut_target', ['pierce.cut_target', 'cut.cut_target']),
    ('c3-safe-target', 'probe.safe_target', ['cut.safe_target_in']),
    ('c3-offset-min', 'probe.offset_min', ['thc.offset_min', 'cut.offset_min']),
    ('c3-offset-max', 'probe.offset_max', ['thc.offset_max', 'cut.offset_max']),
    ('c3-safe-available', 'probe.safe_available', ['cut.safe_available_in']),
    ('c3-safe-alarm', 'probe.safe_alarm', ['cut.safe_alarm']),
    ('c3-op-x-start', 'probe.op_x_start_out', ['pierce.op_x_start']),
    ('c3-op-y-start', 'probe.op_y_start_out', ['pierce.op_y_start']),
    ('c3-op-x-velocity', 'probe.op_x_velocity_out', ['pierce.op_x_velocity', 'recovery.op_x_velocity']),
    ('c3-op-y-velocity', 'probe.op_y_velocity_out', ['pierce.op_y_velocity', 'recovery.op_y_velocity']),
    ('c4-torch-on', 'torch.torch_on', ['arc.torch_on', 'cut.torch_on', 'program.torch_on']),
    ('c4-pierce-event', 'torch.pierce_event', ['program.pierce_event']),
    ('c4-pulse-done', 'torch.pulse_done', ['recovery.torch_pulse_done']),
    ('c4-ohmic-done', 'torch.ohmic_done', ['recovery.ohmic_test_done']),
    ('c6-cutting', 'cut.cutting', ['program.cutting']),
    ('c6-target-volts', 'cut.target_volts', ['thc.target_volts', 'arc.target_volts']),
    ('c6-thc-active', 'thc.thc_active', ['cut.thc_active']),
    ('c2-limit-paused', 'thc.limit_paused', ['cut.limit_paused']),
    ('c2-low-cut-trip', 'thc.low_cut_trip', ['cut.low_cut_trip']),
    ('c7-cut-recovering', 'recovery.cut_recovering', ['pierce.cut_recovering']),
    ('c8-scribe-arm-fb', 'scribe.scribe_arm', ['scribe.scribe_arm_in']),
    ('c8-scribe-on-fb', 'scribe.scribe_on', ['scribe.scribe_on_in']),
    ('c9-setup-velocity', 'program.setup_velocity', ['probe.setup_velocity', 'recovery.setup_velocity', 'pierce.setup_velocity', 'thc.setup_velocity', 'cut.setup_velocity']),
    ('c9-probe-velocity', 'program.probe_velocity', ['probe.probe_velocity']),
    ('c9-offset-velocity', 'program.offset_velocity', ['probe.offset_velocity']),
    ('c9-velocity-scale', 'program.velocity_scale', ['pierce.velocity_scale', 'recovery.velocity_scale']),
    ('c9-offset-scale', 'program.offset_scale', ['probe.offset_scale', 'pierce.offset_scale', 'thc.offset_scale', 'cut.offset_scale', 'recovery.offset_scale']),
    ('c9-offset-res', 'program.offset_res', ['probe.offset_res', 'pierce.offset_res', 'cut.offset_res', 'recovery.offset_res']),
    ('c9-thc-velocity', 'program.thc_velocity', ['thc.thc_velocity', 'cut.thc_velocity']),
    ('c9-requested-feed-rate', 'program.requested_feed_rate', ['thc.requested_feed_rate', 'cut.requested_feed_rate']),
    ('c9-adaptive-feed', 'program.adaptive_feed', ['cut.adaptive_feed']),
    ('c9-recovery-velocity', 'program.recovery_velocity', ['recovery.recovery_velocity']),
    ('c9-res', 'program.res', ['thc.res']),
]

# c9/probe/torch/pierce/cut/recovery outputs that C10 mirrors externally.
# (A source output is merged with any internal net above that shares it.)
c10_status = [
    ('arc.arc_voltage_out', 'c1_arc_voltage_out'),
    ('arc.arc_ok_out', 'c1_arc_ok_out'),
    ('arc.arc_voltage_average', 'c1_arc_voltage_average'),
    ('arc.arc_voltage_average_valid', 'c1_arc_voltage_average_valid'),
    ('arc.arc_lost_timer_out', 'c1_arc_lost_timer'),
    ('probe.phase', 'c3_phase'), ('probe.done', 'c3_done'), ('probe.failed', 'c3_failed'),
    ('probe.safe_target', 'c3_safe_target'),
    ('probe.feed_hold', 'c3_feed_hold'),
    ('probe.ohmic_enable', 'c3_ohmic_enable'),
    ('probe.probe_out', 'c3_probe_out'),
    ('probe.probe_test_error', 'c3_probe_test_error'),
    ('probe.probe_time', 'c3_probe_time'),
    ('probe.z_height', 'c3_z_height'),
    ('probe.xy_offset_enable', 'c3_xy_offset_enable'),
    ('probe.x_offset_counts', 'c3_x_offset_counts'),
    ('probe.y_offset_counts', 'c3_y_offset_counts'),
    ('probe.z_offset_counts', 'c3_z_offset_counts'), ('probe.z_offset_enable', 'c3_z_offset_enable'),
    ('torch.phase', 'c4_phase'), ('torch.arc_established', 'c4_arc_established'),
    ('torch.torch_on', 'c4_torch_on'), ('torch.ohmic_enable', 'c4_ohmic_enable'),
    ('torch.cutting_stop', 'c4_cutting_stop'), ('torch.pierce_count', 'c4_pierce_count'),
    ('torch.feed_hold', 'c4_feed_hold'), ('torch.done', 'c4_done'),
    ('torch.failed', 'c4_failed'), ('torch.pulse_done', 'c4_pulse_done'),
    ('torch.ohmic_done', 'c4_ohmic_done'),
    ('pierce.phase', 'c5_phase'), ('pierce.done', 'c5_done'),
    ('pierce.at_pierce_height', 'c5_at_pierce_height'),
    ('pierce.feed_hold', 'c5_feed_hold'),
    ('pierce.requested_feed_rate', 'c5_requested_feed_rate'),
    ('pierce.adaptive_feed', 'c5_adaptive_feed'),
    ('pierce.xy_offset_enable', 'c5_xy_offset_enable'),
    ('pierce.x_offset_counts', 'c5_x_offset_counts'),
    ('pierce.y_offset_counts', 'c5_y_offset_counts'),
    ('pierce.failed', 'c5_failed'),
    ('pierce.z_offset_counts', 'c5_z_offset_counts'), ('pierce.z_offset_enable', 'c5_z_offset_enable'),
    ('thc.thc_active', 'c2_thc_active'), ('thc.cornerlock_is_locked', 'c2_cornerlock_is_locked'),
    ('thc.voidlock_is_locked', 'c2_voidlock_is_locked'), ('thc.led_up', 'c2_led_up'),
    ('thc.led_down', 'c2_led_down'), ('thc.limit_paused', 'c2_limit_paused'),
    ('thc.z_offset_counts', 'c2_z_offset_counts'), ('thc.z_offset_enable', 'c2_z_offset_enable'),
    ('cut.phase', 'c6_phase'), ('cut.cutting', 'c6_cutting'), ('cut.feed_hold', 'c6_feed_hold'),
    ('cut.torch_off_request', 'c6_torch_off_request'), ('cut.done', 'c6_done'),
    ('cut.failed', 'c6_failed'), ('cut.target_volts', 'c6_target_volts'),
    ('cut.safe_height_is_limited', 'c6_safe_height_is_limited'),
    ('cut.recovery_request', 'c6_recovery_request'), ('cut.max_height_reached', 'c6_max_height_reached'),
    ('cut.stop_type', 'c6_stop_type'),
    ('cut.led_up', 'c6_led_up'),
    ('cut.led_down', 'c6_led_down'),
    ('cut.xy_offset_enable', 'c6_xy_offset_enable'),
    ('cut.x_offset_counts', 'c6_x_offset_counts'),
    ('cut.y_offset_counts', 'c6_y_offset_counts'),
    ('cut.pause_request', 'c6_pause_request'),
    ('cut.stop_request', 'c6_stop_request'),
    ('cut.run_request', 'c6_run_request'),
    ('cut.resume_request', 'c6_resume_request'),
    ('cut.z_offset_counts', 'c6_z_offset_counts'), ('cut.z_offset_enable', 'c6_z_offset_enable'),
    ('recovery.phase', 'c7_phase'), ('recovery.done', 'c7_done'),
    ('recovery.cut_recovery_complete', 'c7_recovery_complete'),
    ('recovery.consumable_changing', 'c7_consumable_changing'),
    ('recovery.cut_recovering', 'c7_cut_recovering'), ('recovery.paused_motion', 'c7_paused_motion'),
    ('recovery.probe_required_out', 'c7_probe_required_out'),
    ('recovery.probe_inhibit_out', 'c7_probe_inhibit_out'),
    ('recovery.probe_testing_out', 'c7_probe_testing_out'),
    ('recovery.adaptive_feed', 'c7_adaptive_feed'),
    ('recovery.feed_hold', 'c7_feed_hold'),
    ('recovery.x_offset_counts', 'c7_x_offset_counts'),
    ('recovery.y_offset_counts', 'c7_y_offset_counts'),
    ('recovery.xy_offset_enable', 'c7_xy_offset_enable'),
    ('recovery.laser_recovery_state', 'c7_laser_recovery_state'),
    ('recovery.ohmic_enable', 'c7_ohmic_enable'),
    ('recovery.program_pause', 'c7_program_pause'),
    ('recovery.program_resume', 'c7_program_resume'),
    ('recovery.z_offset_counts', 'c7_z_offset_counts'), ('recovery.z_offset_enable', 'c7_z_offset_enable'),
    ('scribe.phase', 'c8_phase'), ('scribe.scribe_arm', 'c8_scribe_arm'),
    ('scribe.scribe_on', 'c8_scribe_on'), ('scribe.feed_hold', 'c8_feed_hold'),
    ('scribe.done', 'c8_done'), ('scribe.failed', 'c8_failed'),
    ('program.program_pause', 'c9_program_pause'), ('program.program_resume', 'c9_program_resume'),
    ('program.program_run', 'c9_program_run'), ('program.program_stop', 'c9_program_stop'),
    ('program.torch_time', 'c9_torch_time'), ('program.pierce_count', 'c9_pierce_count'),
    ('program.cut_time', 'c9_cut_time'), ('program.cut_length', 'c9_cut_length'),
    ('program.adaptive_feed', 'c9_adaptive_feed'),
    ('program.current_feed_rate', 'c9_current_feed_rate'),
    ('program.requested_feed_rate', 'c9_requested_feed_rate'),
    ('program.offset_scale', 'c9_offset_scale'),
    ('program.run_time', 'c9_run_time'),
    ('program.paused_time', 'c9_paused_time'),
    ('program.rapid_time', 'c9_rapid_time'),
]

# C10 control outputs -> component inputs
c10_controls = [
    ('c4_tool', 'torch.tool'), ('c8_tool', 'scribe.tool'),
    ('c9_pause_request', 'program.pause_request'),
    ('c9_resume_request', 'program.resume_request'),
    ('c9_run_request', 'program.run_request'),
    ('c9_stop_request', 'program.stop_request'),
    ('c3_start', 'probe.start'), ('c3_abort', 'probe.abort'),
    ('c3_probe_testing', 'probe.probe_testing'),
    ('c4_start', 'torch.start'), ('c4_abort', 'torch.abort'),
    ('c4_operation', 'torch.operation'), ('c4_torch_off', 'torch.torch_off'),
    ('c5_start', 'pierce.start'), ('c5_abort', 'pierce.abort'),
    ('c5_arc_established', 'pierce.arc_established'),
    ('c6_start', 'cut.start'), ('c6_abort', 'cut.abort'),
    ('c6_force_max_height', 'cut.force_max_height'),
    ('c6_hold_idle', 'cut.hold_idle'),
    ('c6_cut_end', 'cut.cut_end'),
    ('c6_recovery_done', 'cut.recovery_done'),
    ('c7_start', 'recovery.start'), ('c7_abort', 'recovery.abort'),
    ('c7_operation', 'recovery.operation'),
    ('c8_start', 'scribe.start'), ('c8_abort', 'scribe.abort'),
    ('c2_active', 'thc.active'), ('c2_enable', 'thc.enable'),
]

# Track component inputs explicitly driven by internal nets/C10 controls so the
# external-input mirror auto-wiring does not double-drive them.
alias_sinks = {
    'ohmic-probe': ['probe.ohmic_probe'],
    'puddle-jump-height': ['pierce.puddle_jump_percent', 'recovery.puddle_jump_percent'],
}
explicit_sinks = set()
for _sig, _src, sinks in internal_nets:
    explicit_sinks.update(hal(*x.split('.')) for x in sinks)
for _src, sink in c10_controls:
    explicit_sinks.add(hal(*sink.split('.')))

lines = []
lines.append('# C10 PlasmaC controller link file')
lines.append('#')
lines.append('# Generated by gen_c10_links.py; do not hand-edit.')
lines.append('# Regenerate after changing C10 or any plasma_* component.')
lines.append(f'# Thread: {THREAD}')
lines.append('#')
lines.append('# `plasmac` is C10 and owns the external contract.  A')
lines.append('# `plasmac.<pin>-mirror` pin is an internal copy of an external input,')
lines.append('# not part of the original pin surface.')
lines.append('')
lines.append('loadrt conv_real_sint names=z_feedback,x_feedback,y_feedback')
lines.append('')
lines.append('# --- External pin mirrors -> subcomponent inputs ---')

# External input mirrors -> matching component input pins (same pin name).
for ext, typ, direction in external:
    if direction != 'IN':
        continue
    key = ext.replace('-', '_')
    sinks = []
    for comp, pins in comp_pins.items():
        if key in pins and pins[key][0] == 'in' and pins[key][1] == typ:
            sink = hal(comp, key)
            if sink not in explicit_sinks:
                sinks.append(sink)
    for alias in alias_sinks.get(ext, []):
        sink = hal(*alias.split('.'))
        if sink not in sinks and sink not in explicit_sinks:
            sinks.append(sink)
    if sinks:
        sig = f'ext-{ext}'
        src = f'{C10}.{ext}-mirror'
        lines.append(f'net {sig} {src} => ' + ' '.join(sinks))
        explicit_sinks.update(sinks)
lines.append('')

# Merge component-to-component nets and C10 status inputs that share a source.
# A net has exactly one source; status inputs are merged into an existing net
# when they share that source instead of creating a second writer.
lines.append('# --- Component status and component-to-component data ---')
merged = []
for sig, source, sinks in internal_nets:
    src_hal = hal(*source.split('.'))
    merged.append([sig, src_hal, [hal(*x.split('.')) for x in sinks]])
for source, cpin in c10_status:
    if cpin not in c10_pins:
        continue
    src_hal = hal(*source.split('.'))
    dst = hal(C10, cpin)
    for entry in merged:
        if entry[1] == src_hal:
            if dst not in entry[2]:
                entry[2].append(dst)
            break
    else:
        merged.append([cpin.replace('_', '-'), src_hal, [dst]])

last_source = None
for sig, src_hal, sink_hals in merged:
    source_component = src_hal.split('.', 1)[0]
    if source_component != last_source:
        lines.append(f'# {source_component} outputs')
        last_source = source_component
    lines.append(f'net {sig} {src_hal} => ' + ' '.join(sink_hals))
lines.append('')

# C10 control outputs -> component inputs.
lines.append('# --- C10 control -> subcomponents ---')
for cpin, sink in c10_controls:
    src = f'{C10}.{cpin.replace("_", "-")}'
    sink_hal = hal(*sink.split('.'))
    lines.append(f'net {cpin.replace("_", "-")} {src} => {sink_hal}')
lines.append('')

# Offset feedback: C10 real selected counts -> converter -> component sint inputs.
lines.append('# --- Offset feedback converters ---')
for axis in ('z', 'x', 'y'):
    conv = f'{axis}_feedback'
    counts_sinks = [f'{c}.{axis}-offset-counts-in' for c in COMPONENTS
                    if f'{axis}_offset_counts_in' in comp_pins[c]
                    and comp_pins[c][f'{axis}_offset_counts_in'][0] == 'in']
    if counts_sinks:
        lines.append(f'net plasmac:{axis}-offset-counts {C10}.{axis}-offset-counts => {conv}.in')
        lines.append(f'net {axis}-offset-feedback {conv}.out => ' + ' '.join(counts_sinks))
        lines.append(f'addf {conv} {THREAD}')
lines.append('')

# Thread order: components first, C10 last, converters after C10 so the
# feedback is available on the next servo cycle.
order = [('arc', 'arc'), ('program', 'program'), ('probe', 'probe'),
         ('torch', 'torch'), ('pierce', 'pierce'), ('thc', 'thc'),
         ('cut', 'cut'), ('recovery', 'recovery'), ('scribe', 'scribe'),
         ('plasmac', 'plasmac')]
lines.append('# --- Execution order (must match plasmac_decomp/schedule.yaml) ---')
for _, inst in order:
    lines.append(f'addf {inst} {THREAD}')
lines.append('')

OUT.write_text('\n'.join(lines) + '\n')
print(f'Wrote {OUT} ({len(lines)} lines)')
