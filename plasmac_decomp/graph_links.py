#!/usr/bin/env python3
"""Generate connection graphs from the working C10 HAL net.

The generated link file is the source of truth, so the graphs cannot drift
from the tested configuration.  Two levels are produced:

* component - aggregated edges between HAL components (edge label = signals),
* pin       - every HAL net edge between individual pins.

Only the DOT files are byte-deterministic and freshness-gated; SVG output
depends on the installed Graphviz version.
"""

import argparse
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
    return pin.split('.', 1)[0]


def collect():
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


def verify(pin_edges, internal, external):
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
    svg_path = dot_path.with_suffix('.svg')
    try:
        subprocess.run([engine, '-Tsvg', str(dot_path), '-o', str(svg_path)],
                       check=True, capture_output=True)
    except (OSError, subprocess.CalledProcessError) as exc:
        print(f'warning: could not render {svg_path.name}: {exc}', file=sys.stderr)
        return None
    return svg_path


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--level', choices=('component', 'pin', 'both'),
                        default='both')
    parser.add_argument('--outdir', default=str(HERE))
    parser.add_argument('--dot-only', action='store_true')
    args = parser.parse_args(argv[1:])
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    internal, external, pin_edges, components, pins = collect()
    verify(pin_edges, internal, external)
    missing = PLASMA_COMPONENTS - components
    if missing:
        raise RuntimeError(f'components missing from the HAL: {sorted(missing)}')

    written = []
    if args.level in ('component', 'both'):
        path = outdir / 'c10_component_graph.dot'
        path.write_text(dot_component(internal, external))
        written.append((path, 'dot'))
    if args.level in ('pin', 'both'):
        path = outdir / 'c10_pin_graph.dot'
        path.write_text(dot_pin(pin_edges, pins))
        written.append((path, 'sfdp'))
    for path, engine in written:
        print(f'Wrote {path}')
        if not args.dot_only:
            svg = render(path, engine)
            if svg:
                print(f'Wrote {svg}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
