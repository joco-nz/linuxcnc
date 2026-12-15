#!/usr/bin/env python3
"""Check that a candidate keeps the original plasmac pin surface.

The baseline manifest is the compatibility contract. Extra pins from internal
decomposed components are allowed by default; a missing pin, or a changed
type/direction, is a failure.

Usage:
    check-pins.py pins.baseline pins.actual [--strict] [--divergences FILE]
"""

from __future__ import annotations

import argparse
import json
import sys


def read_manifest(path: str) -> dict[str, tuple[str, str]]:
    pins = {}
    with open(path, "r", encoding="utf-8") as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            if len(fields) != 3:
                raise ValueError(f"{path}: malformed line: {line.rstrip()}")
            name, pin_type, direction = fields
            pins[name] = (pin_type, direction)
    return pins


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline")
    parser.add_argument("actual")
    parser.add_argument(
        "--strict",
        action="store_true",
        help="also fail when the candidate has extra pins",
    )
    parser.add_argument(
        "--divergences",
        help="JSON file of approved baseline-to-candidate pin divergences",
    )
    args = parser.parse_args()

    try:
        expected = read_manifest(args.baseline)
        actual = read_manifest(args.actual)
    except (OSError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2

    approved = {}
    if args.divergences:
        try:
            with open(args.divergences, "r", encoding="utf-8") as stream:
                approved = json.load(stream)
        except (OSError, ValueError) as error:
            print(f"ERROR: {error}", file=sys.stderr)
            return 2

    failures = 0

    for name in sorted(expected):
        wanted = expected[name]
        if name not in actual:
            print(f"FAIL: missing pin {name} ({wanted[0]} {wanted[1]})")
            failures += 1
            continue
        if actual[name] != wanted:
            divergence = approved.get(name)
            if (divergence and
                    [wanted[0], wanted[1]] == divergence.get("baseline") and
                    [actual[name][0], actual[name][1]] ==
                    divergence.get("candidate")):
                print(f"note: approved divergence {divergence.get('finding', '?')}: "
                      f"{name} {divergence['baseline'][0]} -> "
                      f"{divergence['candidate'][0]}")
                continue
            print(
                f"FAIL: pin {name} changed from {wanted[0]} {wanted[1]} "
                f"to {actual[name][0]} {actual[name][1]}"
            )
            failures += 1

    extra = sorted(set(actual) - set(expected))
    if extra:
        if args.strict:
            for name in extra:
                print(f"FAIL: unexpected pin {name}")
            failures += len(extra)
        else:
            print(f"note: {len(extra)} extra pin(s) ignored")

    if failures:
        print(f"FAIL: {failures} pin contract failure(s)")
        return 1

    print(f"PASS: {len(expected)} baseline pins present and unchanged")
    return 0


if __name__ == "__main__":
    sys.exit(main())
