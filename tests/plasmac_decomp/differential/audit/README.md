# Baseline audit captures

These tests document the current behavior of `plasmac.comp` for the confirmed
findings in `plasmac_decomp/plasmac_decomposition.md` section 9.2.

They are deliberately baseline tests, not candidate tests. Their purpose is to
make a later behavior change visible. If a disposition in section 9.4 changes
the behavior, update the test in the same change and record why.

| Finding | Status | Test |
| --- | --- | --- |
| **LA-01** `z-relative` never written | implemented; preserve approved | `z-relative/test.hal`; candidate: `component/controller/c10-z-relative` |
| **LA-02** `pid-i-gain` has no accumulator | implemented; preserve approved | `component/thc/pid-i`, `component/thc/pid-p` |
| **LA-03** `target-total` leaks across cuts | baseline capture + candidate divergence approved | `system/matrix/t17-auto-volts` (baseline leak vs candidate reset); candidate component: `component/cut/auto-volts-reset`, `component/cut/auto-volts-recovery` |
| **LA-04** `target-samples` not validated | implemented (baseline); candidate divergence approved | `target-samples/test.hal`; candidate: `component/cut/target-samples-invalid`, `system/matrix/t17-auto-volts` |
| **LA-05** `low-cut-volts` is `sint` | implemented (baseline); candidate divergence approved | `low-cut-volts/test.sh`; candidate: `component/controller/c10-low-cut-volts`, `component/thc/low-cut` |

## LA-05 observed behavior

The source declares `low-cut-volts` as `sint`. During Phase 0 the observed HAL
behavior is:

- `setp plasmac.low-cut-volts 75.9` fails with `invalid argument`;
- `setp plasmac.low-cut-volts 75` succeeds and stores 75.

So the baseline interface does not silently truncate a fractional value; it
rejects it. The baseline component is intentionally unchanged. The candidate
C10/C2 stack implements the approved LA-05 divergence: its `low-cut-volts` is
`real`, fractional values are accepted, and the real threshold is consumed by
C2's low-cut trip. See `component/controller/c10-low-cut-volts` and
`component/thc/low-cut`.

## Running

```sh
scripts/rip-environment runtests tests/plasmac_decomp/differential/audit
```

## LB dispositions

The ten suspected/risk findings LB-01–LB-10 are preserved for compatibility;
their dispositions and covering tests (including `component/thc/velocity-zero`
and `component/thc/limit-bottom`) are recorded in
`plasmac_decomp/plasmac_decomposition.md` §9.3.1. Approved behavior
divergences are recorded in `tests/plasmac_decomp/compat/behavior-divergences.json`.
