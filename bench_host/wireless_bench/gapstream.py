"""Parsing the PRX's ASCII output.

The receiver prints one number per received packet: the microseconds since the
previous packet it received, measured on its own 1 MHz counter. That is the
whole wire format, which is what makes it readable in the RTT viewer.

The parser is deliberately forgiving. Zephyr's boot banner and log lines share
the same RTT channel, and attaching to a running target lands mid-line, so
anything that is not a number is counted and skipped rather than treated as an
error.

If the firmware is ever changed to prefix the pipe, this also accepts
"<pipe> <gap>", "<pipe>,<gap>" and "<pipe>:<gap>", which restores per-foot
attribution without any other change here.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional

# Per-transmitter polling interval. Each foot sends once per interval.
TX_INTERVAL_US = 500

# Pipes the per-foot statistics track. The receiver configures eight address
# prefixes, so a line may legitimately name a higher pipe; those are parsed and
# counted for the link but have no per-foot slot.
NUM_PIPES = 2
MAX_PIPES = 8

# Zephyr colours its log lines; strip that before looking for digits.
_ANSI = re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")

# A bare count of microseconds, or a pipe id and a count. The width allows for
# the receiver's very first line, which is its whole counter rather than a gap.
_BARE = re.compile(rb"^(\d{1,15})$")
_WITH_PIPE = re.compile(rb"^(\d{1,2})\s*[,: \t]\s*(\d{1,15})$")

# A line longer than this is not a number; drop it rather than buffer forever.
_MAX_LINE = 512


@dataclass(frozen=True)
class GapSample:
    """One inter-arrival gap reported by the receiver."""

    gap_us: int
    pipe: int = -1  # -1 when the firmware does not report which pipe


class GapParser:
    def __init__(self) -> None:
        self._buf = bytearray()
        self._started = False
        self.lines_total = 0
        self.lines_skipped = 0
        self.parse_errors = 0
        self.saw_pipe_ids = False

    def feed(self, data: bytes) -> List[GapSample]:
        if data:
            self._buf.extend(data)

        out: List[GapSample] = []
        while True:
            newline = self._buf.find(b"\n")
            if newline < 0:
                if len(self._buf) > _MAX_LINE:
                    # No newline in sight, so this is not our format.
                    self.lines_skipped += 1
                    del self._buf[:-_MAX_LINE]
                break
            line = bytes(self._buf[:newline])
            del self._buf[: newline + 1]

            sample = self._parse_line(line)
            if sample is not None:
                out.append(sample)
        return out

    def _parse_line(self, raw: bytes) -> Optional[GapSample]:
        line = _ANSI.sub(b"", raw).strip().strip(b"\r")
        if not line:
            return None

        self.lines_total += 1

        match = _BARE.match(line)
        if match:
            if not self._started:
                # Attaching mid-line can truncate the first number, and the
                # receiver's first gap is measured from a counter that started
                # at zero. Neither is a real measurement.
                self._started = True
                self.lines_skipped += 1
                return None
            return GapSample(int(match.group(1)))

        match = _WITH_PIPE.match(line)
        if match:
            pipe = int(match.group(1))
            if pipe >= MAX_PIPES:
                self.parse_errors += 1
                return None
            self.saw_pipe_ids = True
            if not self._started:
                self._started = True
                self.lines_skipped += 1
                return None
            return GapSample(int(match.group(2)), pipe)

        self.lines_skipped += 1
        return None


def format_gap_line(sample: GapSample) -> bytes:
    """Render a sample the way the firmware prints it. Used by the simulator."""
    if sample.pipe >= 0:
        return b"%d %d\n" % (sample.pipe, sample.gap_us)
    return b"%d\n" % sample.gap_us
