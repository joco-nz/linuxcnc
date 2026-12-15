# Headless QtPlasmaC baseline/candidate harness

This directory provides two drop-in LinuxCNC configurations that differ only
in the loaded controller stack:

- `baseline/` loads the original monolithic `plasmac` component.
- `candidate/` loads C1-C9 plus production C10 (`plasma_controller`) named
  `plasmac`, using the generated `candidate/candidate_links.hal`.

Both configurations share:

- `common/motion_load.hal`, `common/motion_add.hal`,
  `common/motion_setup.hal`, `common/base.ini` - metric `trivkins`/`motmod`
  simulation, HALUI wiring, servo sampler, and the external `plasmac.*`
  netlist.
- `common/plasmac_config.hal` - deterministic metric process parameters.
- `common/sensor_sim.py` - userspace simulator for Z-reactive float/ohmic
  switches, fault injection, external arc-ok, and scripted/dithered arc
  voltage in front of `sim-torch`.
- `common/test-ui.py` - scenario driver controlled by `PLASMAC_SCENARIO`.
  It powers on, homes, drives G-code/MDI and external HAL pins, records JSONL
  scenario events/checkpoints, and records the external state/actuator
  transition contract through HAL `sampler` + `halsampler -t`.
- `common/compare_system.py` - compares sampled transition sequences exactly
  and rejects sampler overruns.
- `common/checks.py` - scenario-specific assertions for the T01-T16 matrix.
- `common/run_matrix.py` - runs baseline and candidate for one T-scenario and
  combines the differential comparator with the scenario checks.

`../dropin/` uses the real `configs/sim/qtplasmac/qtplasmac_metric.hal` netlist
with the same baseline/candidate split (only controller loadrt/addf lines and
the Tk manual-toolchange GUI helper differ), proving drop-in compatibility.

The candidate link file is generated, not hand maintained:

```sh
python3 tests/plasmac_decomp/common/gen_c10_links.py \
    --thread servo-thread \
    tests/plasmac_decomp/system/qtplasmac/candidate/candidate_links.hal
```

The simulator exposes scriptable pins used by the scenarios, including
`force-float`, `force-ohmic`, `force-breakaway`, `voltage-override`,
`scripted-voltage`, `voltage-dither`, `arc-ok-auto`, and `arc-ok-drop`.
