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
│   ├── controller/       # test-only C10-lite sequencing/mux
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
└── system/               # added with full QtPlasmaC scenarios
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

## Current limitations

- `plasmac` is one component, so Phase 0 cannot exercise a split stack yet.
- The audit tests cover only what can be driven through HAL pins without
  entering the full cut state machine. LA-02 and LA-03 need the Phase 3
  cut/THC scenarios.
- Tests run under POSIX non-realtime when realtime scheduling is unavailable.
  The comparator is sample-based, not wall-clock-based.
