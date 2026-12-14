#!/usr/bin/env python3
"""Normalize ``halcmd show pin`` output into ``name type dir`` lines.

Only pins belonging to the selected component prefix are kept. Extra pins
from internal decomposed components are deliberately ignored here; the
compatibility requirement is that every original ``plasmac.*`` pin still
exists with the same type and direction.

Usage:
    dump_pins.py [raw-log] [--prefix plasmac.]
"""

from __future__ import annotations

import argparse
import sys


PIN_TYPES = {"bit", "bool", "sint", "uint", "real"}
PIN_DIRS = {"IN", "OUT", "IO"}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", nargs="?", default="-")
    parser.add_argument("--prefix", default="plasmac.")
    args = parser.parse_args()

    if args.path == "-":
        stream = sys.stdin
        close = False
    else:
        stream = open(args.path, "r", encoding="utf-8", errors="replace")
        close = True

    pins = {}
    try:
        for line in stream:
            fields = line.split()
            if len(fields) < 5:
                continue
            if fields[1] not in PIN_TYPES or fields[2] not in PIN_DIRS:
                continue

            name = fields[-1]
            if not name.startswith(args.prefix):
                continue
            pins[name] = (fields[1], fields[2])
    finally:
        if close:
            stream.close()

    for name in sorted(pins):
        pin_type, direction = pins[name]
        print(f"{name} {pin_type} {direction}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
