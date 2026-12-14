"""Read and inspect ``halsampler -t`` output.

The sampler prints one line per servo period::

    42 0.123000 0 0 1 0.000000

The first column is the sample number. Everything after it is the sampled
pin values, in the order the sampler ``cfg=`` string declares them. This
module deliberately ignores non-sample output (halrun notes, ``show pin``
tables, overrun markers) so a test can redirect the whole halrun log into it.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Trace:
    samples: list[tuple[int, list[float]]] = field(default_factory=list)
    overruns: int = 0

    @property
    def width(self) -> int:
        return len(self.samples[0][1]) if self.samples else 0


def read_trace(path: str) -> Trace:
    """Parse a halrun/halsampler log into sample rows.

    Raises ValueError if sample rows have inconsistent widths.
    """
    trace = Trace()
    expected_width = None

    with open(path, "r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "overrun":
                trace.overruns += 1
                continue
            if len(fields) < 2:
                continue
            try:
                sample = int(fields[0])
                values = [float(value) for value in fields[1:]]
            except ValueError:
                continue

            if expected_width is None:
                expected_width = len(values)
            elif len(values) != expected_width:
                raise ValueError(
                    f"{path}: sample {sample} has {len(values)} values, "
                    f"expected {expected_width}"
                )
            trace.samples.append((sample, values))

    return trace


def sample_gaps(trace: Trace) -> list[tuple[int, int]]:
    """Return (previous, current) pairs where sample numbers are not adjacent."""
    gaps = []
    for (previous, _), (current, _) in zip(trace.samples, trace.samples[1:]):
        if current != previous + 1:
            gaps.append((previous, current))
    return gaps
