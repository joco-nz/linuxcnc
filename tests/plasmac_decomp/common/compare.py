#!/usr/bin/env python3
"""Compare two traces captured with ``sampler``/``halsampler -t``.

This is intentionally strict by default: the original ``plasmac`` computes
its outputs in one FUNCTION call, so a split implementation that introduces a
cycle of delay should be reported, not silently tolerated.

Usage:
    compare.py baseline.log candidate.log [options]

Exit status: 0 on success, 1 on mismatch, 2 on malformed input.
"""

from __future__ import annotations

import argparse
import math
import sys

from trace import read_trace, sample_gaps


def parse_ignore(value: str) -> set[int]:
    if not value:
        return set()
    return {int(part) for part in value.split(",") if part.strip()}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline")
    parser.add_argument("candidate")
    parser.add_argument(
        "--abs-tol",
        type=float,
        default=1e-6,
        help="absolute tolerance for real values (default: 1e-6)",
    )
    parser.add_argument(
        "--rel-tol",
        type=float,
        default=1e-9,
        help="relative tolerance for real values (default: 1e-9)",
    )
    parser.add_argument(
        "--ignore-columns",
        default="",
        help="comma-separated zero-based column indexes to ignore",
    )
    parser.add_argument(
        "--max-report",
        type=int,
        default=5,
        help="stop after this many mismatches (default: 5)",
    )
    args = parser.parse_args()

    try:
        baseline = read_trace(args.baseline)
        candidate = read_trace(args.candidate)
    except (OSError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    if not baseline.samples:
        print(f"ERROR: no samples found in {args.baseline}", file=sys.stderr)
        return 2
    if not candidate.samples:
        print(f"ERROR: no samples found in {args.candidate}", file=sys.stderr)
        return 2
    if baseline.width != candidate.width:
        print(
            f"ERROR: column count differs: {baseline.width} != {candidate.width}",
            file=sys.stderr,
        )
        return 2
    if len(baseline.samples) != len(candidate.samples):
        print(
            f"FAIL: sample count differs: "
            f"{len(baseline.samples)} != {len(candidate.samples)}",
            file=sys.stderr,
        )
        return 1

    for label, trace in (("baseline", baseline), ("candidate", candidate)):
        gaps = sample_gaps(trace)
        if gaps:
            previous, current = gaps[0]
            print(
                f"FAIL: {label} trace has a sample gap: "
                f"{previous} -> {current}",
                file=sys.stderr,
            )
            return 1
        if trace.overruns:
            print(
                f"FAIL: {label} trace reports {trace.overruns} sampler overrun(s)",
                file=sys.stderr,
            )
            return 1

    ignored = parse_ignore(args.ignore_columns)
    mismatches = 0

    for index, ((base_sample, base), (cand_sample, cand)) in enumerate(
        zip(baseline.samples, candidate.samples)
    ):
        if base_sample != cand_sample:
            print(
                f"FAIL: sample number differs at row {index}: "
                f"{base_sample} != {cand_sample}",
                file=sys.stderr,
            )
            return 1

        for column, (base_value, cand_value) in enumerate(zip(base, cand)):
            if column in ignored:
                continue
            equal = (
                math.isnan(base_value) and math.isnan(cand_value)
            ) or math.isclose(
                base_value,
                cand_value,
                rel_tol=args.rel_tol,
                abs_tol=args.abs_tol,
            )
            if equal:
                continue

            mismatches += 1
            print(
                f"FAIL: sample {base_sample} column {column}: "
                f"baseline={base_value:.9g} candidate={cand_value:.9g}",
                file=sys.stderr,
            )

            if index:
                first = max(0, index - 3)
                for previous in range(first, index):
                    print(
                        f"  previous sample {baseline.samples[previous][0]}: "
                        f"{baseline.samples[previous][1]} vs "
                        f"{candidate.samples[previous][1]}",
                        file=sys.stderr,
                    )

            if mismatches >= args.max_report:
                print(
                    f"FAIL: stopping after {mismatches} mismatch(es)",
                    file=sys.stderr,
                )
                return 1

    if mismatches:
        print(f"FAIL: {mismatches} mismatch(es)", file=sys.stderr)
        return 1

    print(
        f"PASS: {len(baseline.samples)} samples, "
        f"{baseline.width} columns"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
