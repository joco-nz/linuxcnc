# PlasmaC decomposition test harness

This directory contains the Phase 0 test harness for decomposing
`src/hal/components/plasmac.comp` into the `plasma_*` components described in
`plasmac_decomp/plasmac_decomposition.md`.

Phase 0 does not change the production component. It establishes:

- the baseline commit (`plasmac_decomp/baseline.sha`),
- a normalized baseline pin manifest,
- a trace recorder/comparator for `halsampler -t` output,
- a baseline-vs-baseline smoke test that proves the harness is sound,
- baseline captures for the confirmed audit findings where a HAL-only test
  is possible.

## Running

From the LinuxCNC source tree, with the RIP environment built:

```sh
scripts/rip-environment runtests tests/plasmac_decomp
```

Run a single part while developing:

```sh
scripts/rip-environment runtests tests/plasmac_decomp/differential/smoke
scripts/rip-environment runtests tests/plasmac_decomp/compat
scripts/rip-environment runtests tests/plasmac_decomp/differential/audit
```

The tests also work with an installed LinuxCNC tree, but component tests for
newly introduced `plasma_*` components will require the build tree.

## Layout

```text
tests/plasmac_decomp/
├── common/
│   ├── trace.py          # parse halsampler -t output
│   ├── compare.py        # compare two traces within tolerance
│   └── plasma_test_controller.comp # test-only C10-lite facade/arbiter
├── compat/
│   ├── dump.hal          # load the baseline, dump all pins
│   ├── dump_pins.py      # normalize halcmd show-pin output
│   ├── check-pins.py     # verify baseline pins exist with the same type/dir
│   ├── pins.baseline     # generated from the baseline commit
│   ├── test.sh
│   └── checkresult
├── component/
│   ├── arc/              # C1 plasma_arc: voltage, arc-ok, THC average
│   ├── program/          # C9 plasma_program: math and program statistics
│   ├── torch/            # C4 plasma_torch: ignition, retry, pulse, ohmic
│   ├── pierce/           # C5 plasma_pierce: height, pierce, puddle, cut
│   ├── probe/            # C3 plasma_probe: probe sequence and height targets
│   ├── cut/              # C6 plasma_cut: cut modes, target volts, safe height
│   ├── recovery/         # C7 plasma_recovery
│   ├── scribe/           # C8 plasma_scribe
│   ├── controller/       # test-only C10-lite sequencing/mux, graph freshness
│   └── thc/              # C2 plasma_thc: PID, locks, override, limits
├── differential/
│   ├── recovery/         # C7 expected-trace recovery sequence
│   ├── scribe/           # C8 expected-trace scribe sequence
│   ├── smoke/            # baseline-vs-baseline; must always pass
│   ├── mode0/            # C1 arc voltage vs baseline plasmac
│   └── audit/            # baseline captures for LA-01..LA-05
├── subsystem/
│   ├── arc-torch/        # C1 arc-ok -> C4 ignition
│   ├── arc-thc/          # C1 arc voltage -> C2 P term
│   └── cut-cycle/        # full component cycle through test-only C10-lite
├── system/
│   ├── qtplasmac/
│   │   ├── common/       # test-ui.py, sensor_sim.py, shared HAL/INI
│   │   ├── baseline/     # headless baseline LinuxCNC config
│   │   └── candidate/    # headless decomposed-stack LinuxCNC config
│   ├── dropin/           # real QtPlasmaC metric HAL drop-in differential
│   └── matrix/           # T01-T18 closed-loop differential matrix
├── coverage/             # pin/state audit, pin behavior map, gcov measurement
└── system/qtplasmac/README.md
```

Implemented components:

- `src/hal/components/plasma_arc.comp` (C1)
- `src/hal/components/plasma_program.comp` (C9 first slice: program pulses,
  time statistics, scaling, and feed-rate math)
- `src/hal/components/plasma_torch.comp` (C4 command/status torch sequence)
- `src/hal/components/plasma_pierce.comp` (C5 command/status pierce sequence)
- `src/hal/components/plasma_thc.comp` (C2 THC; original non-accumulating PID law preserved)
- `src/hal/components/plasma_probe.comp` (C3 probe sequence and height targets)
- `src/hal/components/plasma_cut.comp` (C6 cut modes, target voltage, safe-height/end-cut)
- `src/hal/components/plasma_recovery.comp` (C7 consumable change, cut recovery, paused motion, probe test)
- `src/hal/components/plasma_scribe.comp` (C8 scribe arm/on sequence)
- `tests/plasmac_decomp/common/plasma_test_controller.comp` (test-only C10-lite facade/arbiter)
- `src/hal/components/plasma_controller.comp` (production C10; full original pin surface)

The execution order and producer/consumer edges are recorded in
`plasmac_decomp/schedule.yaml`.

## Test conventions

- `test.hal` is run by `runtests` as `halrun -f test.hal`.
- `test.sh` is used when a test needs more than one halrun session.
- `checkresult` receives the captured `result` file. It exists mainly to make
  the `runtests` contract explicit; the test script's exit status is still
  authoritative.
- Input replay uses `streamer`/`halstreamer`. Capture uses
  `sampler`/`halsampler -t`.
- Component sources carry a `description` block and an `Implementation
  notes` header. `component/controller/source-docs` checks both, verifies the
  `c10-package/src` copies are identical, and checks the generated link file's
  section banners.
- Generated link files document their thread, mirror-pin convention and
  logical sections; `component/controller/c10-links` gates freshness.
- Keep generated logs out of git. `tests/.gitignore` already ignores `result`
  and `stderr`; the repository `.gitignore` ignores `*.log`.

## Differential smoke test

`differential/smoke` runs the same original `plasmac` component in both
`baseline.hal` and `candidate.hal`, with the same input trace and sampler map.
The comparator must report `PASS` with zero differences. If it does not, fix
the harness before testing a candidate component.

Once a candidate exists, replace the `loadrt plasmac` line in `candidate.hal`
with the candidate component set (or its compatibility facade) and keep the
external pin names identical.

## Audit captures

`differential/audit/README.md` records which confirmed findings from
`plasmac_decomp/plasmac_decomposition.md` section 9 have a baseline test and
which require a full state-machine or full-system scenario.

## System harness

`system/qtplasmac/` contains headless LinuxCNC configurations based on the
metric QtPlasmaC sim layout.  The baseline config loads `plasmac`; the
candidate config loads C1-C9 plus production C10 (`names=plasmac`) and its
generated link file `candidate/candidate_links.hal`.  Both configs use the
same common HAL, INI, generated link schedule, and `common/sensor_sim.py`
userspace sensor simulator.  `common/test-ui.py` is the shared scenario
driver; it records JSONL events/checkpoints and a per-servo-cycle
`sampler`/`halsampler` trace of the external contract.

Approved candidate pin-type divergences are listed in
`tests/plasmac_decomp/compat/divergences.json` and checked by the compatibility
tests; currently this is only LA-05 (`plasmac.low-cut-volts` is `real` on C10
while the untouched baseline component remains `sint`).

The candidate link file is generated with:

```sh
python3 tests/plasmac_decomp/common/gen_c10_links.py \
    --thread servo-thread \
    tests/plasmac_decomp/system/qtplasmac/candidate/candidate_links.hal
```

### T01-T16 matrix

Each directory under `system/matrix/` runs the same scenario against the
baseline and candidate configs, compares the sampler transition sequences
exactly, filters sampler overruns, and applies scenario assertions:

| Test | Scenario coverage |
| --- | --- |
| `t01-power-guard` | Power-up, home, program idle/run/pause/resume, machine off/on guard |
| `t02-arc-mode0` | Mode-0 arc-ok synthesis, start retry, arc-lost delay and pause |
| `t03-arc-mode1` | Mode-1 external arc-ok control and arc-loss path |
| `t04-mode2-thc` | Mode-2 external up/down THC, LEDs, THC-active |
| `t05-thc` | THC PID step, height override, top soft-limit pause |
| `t06-locks` | Cornerlock and voidlock thresholds/hysteresis |
| `t07-probing` | Float/ohmic probe, offset probe, probe test, breakaway error, ohmic test, tube probe-out, offset-set probe/scribe, ohmic sense, jog override |
| `t08-pierce` | Ramp and wiggle pierce, pierce-end height, puddle jump, skip-IHS distance |
| `t09-cut-feed` | Complete cut, pause-at-end, feed-rate outputs, pierce count, cut length/time, safe-height cleanup |
| `t10-torch` | Torch pulse timing/hold/abort, start retries, max starts |
| `t11-program-stats` | Two cuts, statistics reset and accumulation |
| `t12-recovery` | Cut recovery, laser recovery alignment, consumable change, paused motion |
| `t13-scribe-laser` | Scribe arm/on checkpoints, laser-mode cut, spotting, tube cut |
| `t14-faults` | Dry run, breakaway trip, offset-limit violation, invalid pierce height, external torch-off |
| `t15-soak` | Repeated variable-cut soak with per-cut invariant checks |
| `t16-performance` | Component `.tmax` budget, sampler integrity, thread order |
| `t17-auto-volts` | LA-03 per-cut averaging reset, LA-04 invalid target-samples clamp, tiny nonzero target |
| `t18-bottom-limit` | Bottom Z soft-limit trip during a THC-enabled cut |
| `t19-sample` | Stock `nc_files/plasmac/metric_line.ngc` sample: probe down/touch, pierce retract, cut height, full 580 mm cut |

Run just the system matrix with:

```sh
scripts/rip-environment runtests tests/plasmac_decomp/system/matrix
```

The `T16` timing check runs under POSIX non-realtime when realtime scheduling
is unavailable.  To remove scheduler-preemption spikes, it resets `.tmax` in
short windows during a cut and takes the minimum window maximum per component;
this still executes every component function on every servo cycle and checks
the schedule order and the configured period budget.

## Real QtPlasmaC drop-in test

`system/dropin/` runs the real `configs/sim/qtplasmac/qtplasmac_metric.hal`
netlist baseline-vs-candidate.  The baseline HAL is copied verbatim (only the
Tk `hal_manualtoolchange` GUI helper is omitted for the headless run); the
candidate replaces only the controller `loadrt`/`addf` lines with C1-C9, C10
and the generated component links.  A headless I/O HAL supplies `sim-torch`,
`sensor_sim.py`, process parameters, and the sampler.  The scenario homes and
executes a complete cut, comparing the sampler transition sequences and
asserting the cut checkpoint.

`system/config-example/` applies the same harness to the documented
`configs/sim/qtplasmac/qtplasmac_l_metric_c10.ini` example. It also checks
that the example is exactly the stock config plus the documented
controller/component split (`check_structure.py`) and that every external
`plasmac.*` net keeps the same signal and peers as the baseline, allowing only
the three generated offset-feedback converter taps (`check_nets.py`).

## Connection graphs

`plasmac_decomp/graph_links.py` parses the generated link file and writes:

- `plasmac_decomp/c10_component_graph.dot/.svg` - aggregated component edges
  (label = signal count, dashed = external mirror only),
- `plasmac_decomp/c10_pin_graph.dot/.svg` - every pin-level net,
- `plasmac_decomp/c10_design_overview.dot/.svg` - conceptual C1-C10 design
  flows, each validated against the HAL net.

```sh
python3 plasmac_decomp/graph_links.py
```

The generator round-trips every HAL net into the graph before writing, and
`component/controller/graph-links` gates the DOT output for freshness. SVG is
not gated because it depends on the installed Graphviz version.

## Coverage audit

`coverage/audit.py` checks that every baseline `plasmac.*` pin has behavior-map
evidence (except the two halcompile timing pins), and that every baseline state
is observed and asserted from `coverage/observed_states.jsonl` and
`coverage/state_behavior.json` (except the unreachable `DEBUG` state).
Regenerate the observed-state artifact after matrix changes with:

```sh
rm -f tests/plasmac_decomp/coverage/observed_states.jsonl
PLASMAC_COVERAGE_FILE=tests/plasmac_decomp/coverage/observed_states.jsonl \
    scripts/rip-environment runtests -p \
    tests/plasmac_decomp/system/matrix tests/plasmac_decomp/system/dropin
```

## Pin behavior map

`coverage/gen_pin_map.py` generates `coverage/pin_behavior.json` and
`.md`, classifying every baseline pin by its strongest test evidence:
`sampler` (exact transition comparison), `assert` (value asserted by
`checks.py`), `wait`, `checkpoint`, `show`, `stimulus`, `net`, `mirror`,
`manifest`, or curated `noop`. `coverage/pin-map` regenerates and compares the
committed map, and `coverage/audit.py` enforces that every pin is mapped,
output pins have more than manifest-only evidence, and the summary counts are
consistent. Current summary: 196 pins, 41 asserted (40 OUT, 1 IN), 153
covered, 2 exempt (halcompile timing pins).

## State behavior map

`coverage/gen_state_map.py` generates `coverage/state_behavior.json` and
`.md` with, for each baseline state: its owner component, the matrix tests that
observe it on each side, observed inbound/outbound transitions, checkpoints
captured in that state and referenced by `checks.py`, the owner's component
unit tests, and the measured baseline-region/candidate-component line coverage.
A state is `value` when a checkpoint in it is asserted, otherwise `sequence`
when the exact sampler sequence covers it. Current summary: 28 states
(13 value-asserted, 14 sequence-asserted, 1 exempt), 50 of 71 source-declared
transitions observed. The 26 unobserved transitions are listed in the map as
the remaining path-coverage backlog; because the sampler runs at the servo
period, "unobserved" is not proof that a transition is unreachable.

## Coverage measurement

`coverage/measure/` builds gcov-instrumented `plasmac` and C1-C10 modules,
runs the same matrix plus drop-in scenarios for both sides, and aggregates
line/branch data from the generated C sources back to the `.comp` files via
their `#line` directives. It is opt-in (no `test.sh`) because it rebuilds
modules and takes several minutes:

```sh
tests/plasmac_decomp/coverage/measure/build-cov.sh
scripts/rip-environment tests/plasmac_decomp/coverage/measure/run-cov.sh
```

The committed `coverage.json` and `coverage-report.md` record per-file
coverage, baseline-state alignment, scenario marginal coverage, and uncovered
line ranges. `run-cov.sh` also runs every component test under its own
`GCOV_PREFIX` and reports a separate `component` bucket plus a system-vs-component
comparison. Latest full run (T01-T15, T17-T19, drop-in, and all component tests,
every coverage run green under instrumentation):

- baseline `plasmac.comp`: 71.0% lines / 63.2% branches,
- candidate system scenarios: 86.8% lines / 72.4% branches,
- component-test bucket: 73.4% lines / 46.6% branches.

Combined candidate + component line coverage per component: probe 90.9%,
scribe 100.0%, recovery 92.9%, cut 92.3%, pierce 92.3%, program 92.2%,
controller 96.3%, arc 95.5%, torch 91.5%, thc 100.0%.

## Current limitations

- Tests run under POSIX non-realtime when realtime scheduling is unavailable.
  The comparator is sample-based, not wall-clock-based.
- Hardware-in-the-loop validation (real torch voltage/ohmic/breakaway timing,
  real servo dynamics) remains outside the headless Phase 5 acceptance suite.
- `plasmac.external-estop` intentionally aborts C10 immediately, while the
  original `plasmac` component only exposes the pin.  This safety difference is
  covered by the `component/controller/c10-machine-guard` test rather than the
  baseline/candidate system differential.
