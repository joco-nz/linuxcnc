#!/usr/bin/env python3
"""Generate connection graphs from the working C10 HAL net.

The generated link file is the source of truth, so the graphs cannot drift
from the tested configuration.  Three levels are produced:

* component - aggregated edges between HAL components (edge label = signals),
* pin       - every HAL net edge between individual pins,
* design    - conceptual C1-C10 flows; every shown flow must match a real
              HAL edge, so the overview cannot drift from the implementation.

Only the DOT files are byte-deterministic and freshness-gated; SVG output
depends on the installed Graphviz version.
"""

import argparse
import re
import subprocess
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
LINKS = ROOT / 'tests' / 'plasmac_decomp' / 'common' / 'plasmac_c10_links.hal'
COMP = ROOT / 'configs' / 'sim' / 'qtplasmac' / 'qtplasmac_comp.hal'
BASELINE_PINS = ROOT / 'tests' / 'plasmac_decomp' / 'compat' / 'pins.baseline'

PLASMA_COMPONENTS = {
    'arc', 'program', 'probe', 'torch', 'pierce', 'thc', 'cut', 'recovery',
    'scribe', 'plasmac', 'z_feedback', 'x_feedback', 'y_feedback',
}
ROLE_COLORS = {
    'probe': '#dbe9f6', 'pierce': '#e8f0d8', 'torch': '#fde9d9',
    'thc': '#eadff5', 'cut': '#d9f0e8', 'recovery': '#f5e6d9',
    'scribe': '#e6e6f7', 'program': '#f7f0d9', 'arc': '#e0f2f2',
    'plasmac': '#f2d9d9', 'z_feedback': '#eeeeee',
    'x_feedback': '#eeeeee', 'y_feedback': '#eeeeee',
}
EXTERNAL_COLOR = '#f7f7f7'

DESIGN_NODES = {
    'external': ('external plasmac.*\n196-pin machine I/O', set(), '#f2f2f2'),
    'c10': ('C10 plasmac\ncontroller / arbiter', {'plasmac'}, '#f2d9d9'),
    'arc': ('C1 arc\nvoltage & arc-ok', {'arc'}, '#e0f2f2'),
    'program': ('C9 program\nstats & scaling', {'program'}, '#f7f0d9'),
    'probe': ('C3 probe\nIHS & targets', {'probe'}, '#dbe9f6'),
    'torch': ('C4 torch\nignition & pulse', {'torch'}, '#fde9d9'),
    'pierce': ('C5 pierce\nheight & delay', {'pierce'}, '#e8f0d8'),
    'thc': ('C2 thc\nPID & locks', {'thc'}, '#eadff5'),
    'cut': ('C6 cut\nmodes & cleanup', {'cut'}, '#d9f0e8'),
    'recovery': ('C7 recovery\nconsumable / recovery', {'recovery'}, '#f5e6d9'),
    'scribe': ('C8 scribe\narm & on', {'scribe'}, '#e6e6f7'),
    'feedback': ('offset feedback\nx/y/z converters',
                 {'x_feedback', 'y_feedback', 'z_feedback'}, '#eeeeee'),
}

# Curated design-level layout (points, y up).  Positions are presentation
# only: grouping puts the external interface and C10 on the left, the
# sequencers in the middle, and the cutting chain on the right.
DESIGN_POS = {
    'external': (100, 400),
    'c10': (350, 400),
    'program': (620, 700),
    'probe': (880, 700),
    'torch': (620, 450),
    'pierce': (880, 450),
    'arc': (1140, 700),
    'cut': (620, 200),
    'thc': (880, 200),
    'recovery': (620, 50),
    'scribe': (880, 50),
    'feedback': (350, 60),
}

# (label, source, sink, signal pattern, style).  Every flow must match at
# least one real HAL edge; omissions are allowed, inventions are not.
DESIGN_FLOWS = [
    ('external inputs', 'external', 'c10', None, 'external'),
    ('external outputs', 'c10', 'external', None, 'external'),

    ('', 'c10', 'torch',
     r'^c4-(tool|start|abort|operation|torch-off)$', 'control'),
    ('', 'c10', 'pierce',
     r'^c5-(start|abort|arc-established)$', 'control'),
    ('', 'c10', 'probe',
     r'^c3-(start|abort|probe-testing)$', 'control'),
    ('', 'c10', 'cut',
     r'^c6-(start|abort|force-max-height|hold-idle|cut-end|recovery-done)$',
     'control'),
    ('', 'c10', 'recovery',
     r'^c7-(start|abort|operation)$', 'control'),
    ('', 'c10', 'scribe',
     r'^c8-(tool|start|abort)$', 'control'),
    ('', 'c10', 'thc', r'^c2-(active|enable)$', 'control'),
    ('', 'c10', 'program',
     r'^c9-.*-request$', 'control'),

    ('V', 'arc', 'thc',
     r'^arc-(voltage-out|ok-out)$', 'data'),
    ('V', 'arc', 'torch',
     r'^arc-(voltage-out|ok-out)$', 'data'),
    ('V avg', 'arc', 'cut',
     r'^arc-(voltage-out|ok-out|voltage-average|voltage-average-valid)$',
     'data'),
    ('target', 'cut', 'thc', r'^c6-target-volts$', 'data'),
    ('target', 'cut', 'arc', r'^c6-target-volts$', 'data'),
    ('THC', 'thc', 'cut',
     r'^c(6-thc-active|2-limit-paused|2-low-cut-trip)$', 'data'),
    ('targets', 'probe', 'pierce',
     r'^c3-(pierce-target|pierce-end-target|puddle-target|cut-target|'
     r'op-x-start|op-y-start|op-x-velocity|op-y-velocity)$', 'data'),
    ('limits', 'probe', 'cut',
     r'^c3-(cut-target|safe-target|offset-min|offset-max|safe-available|'
     r'safe-alarm)$', 'data'),
    ('limits', 'probe', 'thc', r'^c3-offset-(min|max)$', 'data'),
    ('op vel', 'probe', 'recovery',
     r'^c3-op-(x|y)-velocity$', 'data'),
    ('torch', 'torch', 'arc', r'^c4-torch-on$', 'data'),
    ('torch', 'torch', 'cut', r'^c4-torch-on$', 'data'),
    ('pulse', 'torch', 'recovery',
     r'^c4-(pulse-done|ohmic-done)$', 'data'),
    ('pierce', 'torch', 'program',
     r'^c4-(torch-on|pierce-event)$', 'data'),
    ('recover', 'recovery', 'pierce', r'^c7-cut-recovering$', 'data'),
    ('cutting', 'cut', 'program', r'^c6-cutting$', 'status'),

    ('scales', 'program', 'cut', r'^c9-', 'data'),
    ('scales', 'program', 'pierce', r'^c9-', 'data'),
    ('scales', 'program', 'probe', r'^c9-', 'data'),
    ('scales', 'program', 'recovery', r'^c9-', 'data'),
    ('scales', 'program', 'thc', r'^c9-', 'data'),

    ('mux', 'c10', 'feedback',
     r'^plasmac:(x|y|z)-offset-counts$', 'feedback'),
    ('offset', 'feedback', 'probe', r'^[xyz]-offset-feedback$',
     'feedback'),
    ('offset', 'feedback', 'pierce', r'^[xyz]-offset-feedback$',
     'feedback'),
    ('offset', 'feedback', 'cut', r'^[xyz]-offset-feedback$',
     'feedback'),
    ('offset', 'feedback', 'recovery', r'^[xyz]-offset-feedback$',
     'feedback'),
    ('offset', 'feedback', 'thc', r'^z-offset-feedback$',
     'feedback'),

    ('', 'arc', 'c10', r'^c1-', 'status'),
    ('', 'probe', 'c10', r'^c3-', 'status'),
    ('', 'torch', 'c10', r'^c4-', 'status'),
    ('', 'pierce', 'c10', r'^c5-', 'status'),
    ('', 'thc', 'c10', r'^c(6|2)-', 'status'),
    ('', 'cut', 'c10', r'^c6-', 'status'),
    ('', 'recovery', 'c10', r'^c7-', 'status'),
    ('', 'scribe', 'c10', r'^c8-', 'status'),
    ('statistics / program state', 'program', 'c10', r'^c9-', 'status'),
]

DESIGN_STYLES = {
    'control': ('#333333', 'solid', 'normal'),
    'data': ('#1f6fb2', 'solid', 'normal'),
    'status': ('#888888', 'dashed', 'normal'),
    'feedback': ('#7a5aa6', 'dotted', 'normal'),
    'external': ('#999999', 'bold', 'normal'),
}


def parse_hal(path):
    """Yield (signal, source, [sinks]) for every net in a HAL file."""
    for line in path.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if not line.startswith('net '):
            continue
        fields = line.split()
        signal = fields[1]
        tokens = [token for token in fields[2:] if token not in ('=>', '<=')]
        if '=>' in fields:
            index = fields.index('=>')
            source = fields[index - 1]
            sinks = fields[index + 1:]
        elif '<=' in fields:
            index = fields.index('<=')
            source = fields[index + 1]
            sinks = fields[:index - 1]
        else:
            continue
        sinks = [sink for sink in sinks if '.' in sink]
        if '.' in source:
            yield signal, source, sinks


def component(pin):
    """Return the component instance name for a HAL pin."""
    return pin.split('.', 1)[0]


def collect():
    """Parse the link and component HAL files into graph edge multisets."""
    internal = Counter()
    external = Counter()
    pin_edges = Counter()
    components = set()
    pins = set()
    for signal, source, sinks in parse_hal(LINKS):
        src = component(source)
        components.add(src)
        pins.add(source)
        for sink in sinks:
            dst = component(sink)
            components.add(dst)
            pins.add(sink)
            pin_edges[(source, sink)] += 1
            if signal.startswith('ext-'):
                external[(src, dst)] += 1
            elif src != dst:
                internal[(src, dst)] += 1
    for _signal, source, sinks in parse_hal(COMP):
        pins.add(source)
        pins.update(sinks)
    return internal, external, pin_edges, components, pins


def dot_component(internal, external):
    """Render the aggregated component-level Graphviz source."""
    lines = [
        'digraph c10_component_graph {',
        '  graph [rankdir=LR, fontname="Helvetica", pad=0.3, nodesep=0.45, ranksep=0.9,',
        '         label="C10 decomposed PlasmaC controller - component connections",',
        '         labelloc=t, fontsize=18];',
        '  node [shape=box, style="rounded,filled", fontname="Helvetica",'
        ' fontsize=11, margin="0.12,0.06"];',
        '  edge [fontname="Helvetica", fontsize=9, color="#555555"];',
        '',
    ]
    for name in sorted(PLASMA_COMPONENTS):
        label = 'plasmac (C10)\\n196 external pins' if name == 'plasmac' else name
        lines.append(
            f'  "{name}" [label="{label}", fillcolor="{ROLE_COLORS.get(name, "#ffffff")}"];')
    lines.append('')
    pairs = sorted(set(internal) | set(external))
    for src, dst in pairs:
        inside = internal[(src, dst)]
        outside = external[(src, dst)]
        label = []
        if inside:
            label.append(str(inside))
        if outside:
            label.append(f'{outside} ext')
        attrs = [f'label="{" / ".join(label)}"']
        if outside and not inside:
            attrs += ['style=dashed', 'color="#888888"']
        elif outside:
            attrs += ['color="#666666"']
        if inside + outside >= 10:
            attrs.append(f'penwidth={min(4.0, 1.0 + (inside + outside) / 12.0):.1f}')
        lines.append(f'  "{src}" -> "{dst}" [{", ".join(attrs)}];')
    lines.append('}')
    return '\n'.join(lines) + '\n'


def dot_pin(pin_edges, pins):
    """Render the full pin-level Graphviz source."""
    groups = {}
    for pin in pins:
        comp = component(pin)
        group = comp if comp in PLASMA_COMPONENTS else 'machine'
        groups.setdefault(group, []).append(pin)
    lines = [
        'digraph c10_pin_graph {',
        '  graph [fontname="Helvetica", overlap=false, splines=true,',
        '         label="C10 decomposed PlasmaC controller - pin connections",',
        '         labelloc=t, fontsize=18];',
        '  node [shape=box, style="filled", fontname="Helvetica", fontsize=7,'
        ' margin="0.04,0.02"];',
        '  edge [color="#777777", arrowsize=0.5];',
        '',
    ]
    for index, group in enumerate(sorted(groups)):
        lines.append(f'  subgraph cluster_{index} {{')
        lines.append(f'    label="{group}";')
        lines.append('    style="rounded,dashed"; color="#bbbbbb";')
        for pin in sorted(groups[group]):
            color = EXTERNAL_COLOR if group == 'machine' else ROLE_COLORS.get(group, '#ffffff')
            lines.append(f'    "{pin}" [label="{pin}", fillcolor="{color}"];')
        lines.append('  }')
    lines.append('')
    for (source, sink), count in sorted(pin_edges.items()):
        label = f' [label="{count}"]' if count > 1 else ''
        lines.append(f'  "{source}" -> "{sink}"{label};')
    lines.append('}')
    return '\n'.join(lines) + '\n'


def design_matches():
    """Return {flow index: match count} and validate every design flow."""
    edges = []
    for signal, source, sinks in parse_hal(LINKS):
        for sink in sinks:
            edges.append((component(source), component(sink), signal))
    matches = {}
    for index, (_label, src, dst, pattern, _style) in enumerate(DESIGN_FLOWS):
        if src == 'external' or dst == 'external':
            continue
        src_components = DESIGN_NODES[src][1]
        dst_components = DESIGN_NODES[dst][1]
        count = sum(
            1 for a, b, signal in edges
            if a in src_components and b in dst_components and
            re.search(pattern, signal))
        if not count:
            raise RuntimeError(
                f'design flow {DESIGN_FLOWS[index][0]!r} '
                f'({src} -> {dst}) matches no HAL edge')
        matches[index] = count
    return matches


def dot_design(matches):
    """Render the curated design overview with pinned box positions."""
    input_pins = output_pins = 0
    for line in BASELINE_PINS.read_text().splitlines():
        if not line.strip():
            continue
        fields = line.split()
        if fields[2] == 'IN':
            input_pins += 1
        else:
            output_pins += 1
    lines = [
        'digraph c10_design_overview {',
        '  graph [fontname="Helvetica", pad=0.3, nodesep=0.35,'
        ' overlap=prism, sep="+0.25", splines=true,',
        '         label="C10 decomposed PlasmaC controller - design overview'
        ' (validated against the HAL net)\\n'
        'blue = data  ·  black = control  ·  gray dashed = status  ·  '
        'purple dotted = offset feedback  ·  gray bold = external",',
        '         labelloc=t, fontsize=16];',
        '  node [shape=box, style="rounded,filled", fontname="Helvetica",'
        ' fontsize=13, margin="0.22,0.12"];',
        '  edge [fontname="Helvetica", fontsize=10];',
        '',
    ]
    for name in ('external', 'c10', 'probe', 'pierce', 'torch', 'cut',
                 'thc', 'arc', 'program', 'recovery', 'scribe', 'feedback'):
        label, _components, color = DESIGN_NODES[name]
        x, y = DESIGN_POS[name]
        lines.append(
            f'  "{name}" [label="{label}", fillcolor="{color}", '
            f'pos="{x},{y}!", pin=true];')
    lines.append('')
    for index, (label, src, dst, pattern, style) in enumerate(DESIGN_FLOWS):
        color, dash, _arrow = DESIGN_STYLES[style]
        if src == 'external' or dst == 'external':
            count = input_pins if dst == 'c10' else output_pins
            label = f'{label} ({count})'
        else:
            count = matches[index]
        width = min(4.0, 1.0 + count / 5.0)
        label_attr = f'label="{label}", ' if label else ''
        lines.append(
            f'  "{src}" -> "{dst}" [{label_attr}color="{color}", '
            f'style="{dash}", penwidth={width:.1f}];')
    lines.append('}')
    return '\n'.join(lines) + '\n'


def verify(pin_edges, internal, external):
    """Round-trip the parsed nets through the graph data structures."""
    expected_pins = Counter()
    expected_internal = Counter()
    expected_external = Counter()
    for signal, source, sinks in parse_hal(LINKS):
        for sink in sinks:
            expected_pins[(source, sink)] += 1
            if signal.startswith('ext-'):
                expected_external[(component(source), component(sink))] += 1
            elif component(source) != component(sink):
                expected_internal[(component(source), component(sink))] += 1
    if pin_edges != expected_pins:
        raise RuntimeError('pin graph does not round-trip the HAL nets')
    if internal != expected_internal or external != expected_external:
        raise RuntimeError('component graph does not round-trip the HAL nets')


def render(dot_path, engine):
    """Render a DOT file to SVG, returning the SVG path on success."""
    svg_path = dot_path.with_suffix('.svg')
    command = {'neato-n2': ['neato', '-n2']}.get(engine, [engine])
    try:
        subprocess.run(command + ['-Tsvg', str(dot_path), '-o', str(svg_path)],
                       check=True, capture_output=True)
    except (OSError, subprocess.CalledProcessError) as exc:
        print(f'warning: could not render {svg_path.name}: {exc}', file=sys.stderr)
        return None
    return svg_path


def main(argv):
    """Command-line entry point for graph generation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--level', choices=('component', 'pin', 'design',
                                             'both', 'all'),
                        default='both')
    parser.add_argument('--outdir', default=str(HERE))
    parser.add_argument('--dot-only', action='store_true')
    args = parser.parse_args(argv[1:])
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    internal, external, pin_edges, components, pins = collect()
    verify(pin_edges, internal, external)
    design_level = args.level in ('design', 'all')
    matches = design_matches() if design_level else None
    missing = PLASMA_COMPONENTS - components
    if missing:
        raise RuntimeError(f'components missing from the HAL: {sorted(missing)}')

    written = []
    if args.level in ('component', 'both', 'all'):
        path = outdir / 'c10_component_graph.dot'
        path.write_text(dot_component(internal, external))
        written.append((path, 'dot'))
    if args.level in ('pin', 'both', 'all'):
        path = outdir / 'c10_pin_graph.dot'
        path.write_text(dot_pin(pin_edges, pins))
        written.append((path, 'sfdp'))
    if design_level:
        path = outdir / 'c10_design_overview.dot'
        path.write_text(dot_design(matches))
        written.append((path, 'neato-n2'))
    for path, engine in written:
        print(f'Wrote {path}')
        if not args.dot_only:
            svg = render(path, engine)
            if svg:
                print(f'Wrote {svg}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
