"""Mapping one free-running clock onto another from one-sided delay samples.

Two mappings are needed, and both have the same shape. A sample is an observed
difference that equals the true clock offset plus a delay that is never
negative: the host reads an RTT record some time after the PRX wrote it, and
the PRX receives a payload some time after the PTX stamped it. The true offset
is therefore the lower envelope of the samples, and because the two crystals
differ by tens of parts per million that envelope is a sloped line rather than
a constant.

The tracker keeps the minimum sample per time bucket over a sliding window and
fits a line to those minima, discarding the upper half once so a burst of
delayed samples cannot lift the fit.
"""

from __future__ import annotations

from collections import OrderedDict
from typing import Optional, Tuple


class MinEnvelopeClock:
    def __init__(self, bucket_s: float = 0.1, window_s: float = 10.0) -> None:
        self._bucket_us = max(1, int(bucket_s * 1e6))
        self._max_buckets = max(3, int(round(window_s / bucket_s)))
        self._buckets: "OrderedDict[int, Tuple[float, float]]" = OrderedDict()
        self._slope = 0.0
        self._intercept: Optional[float] = None
        self._x0: Optional[float] = None
        self._dirty = False
        self.samples = 0

    @property
    def ready(self) -> bool:
        return self._intercept is not None

    @property
    def drift_ppm(self) -> float:
        """Slope of the fit, as parts per million of the reference clock."""
        return self._slope * 1e6

    def add(self, x_us: float, delta_us: float) -> None:
        """Record that at reference time x the observed difference was delta."""
        self.samples += 1
        if self._x0 is None:
            self._x0 = float(x_us)

        key = int(x_us // self._bucket_us)
        existing = self._buckets.get(key)
        if existing is None or delta_us < existing[1]:
            self._buckets[key] = (float(x_us), float(delta_us))
            self._dirty = True

        # Keep insertion order keyed by time so the oldest bucket is first.
        self._buckets.move_to_end(key)
        while len(self._buckets) > self._max_buckets:
            self._buckets.popitem(last=False)
            self._dirty = True

    def offset_at(self, x_us: float) -> float:
        """Best estimate of the clock offset at reference time x."""
        if self._intercept is None:
            self._refit()
        if self._intercept is None:
            return 0.0
        return self._intercept + self._slope * (float(x_us) - self._x0)

    def update(self) -> None:
        if self._dirty:
            self._refit()

    def _refit(self) -> None:
        points = sorted(self._buckets.values())
        if not points:
            return

        self._dirty = False
        if len(points) < 3:
            self._slope = 0.0
            self._intercept = min(p[1] for p in points)
            return

        fit = self._least_squares(points)
        if fit is None:
            self._slope = 0.0
            self._intercept = min(p[1] for p in points)
            return

        # One refinement pass: keep the points on or below the first fit, which
        # are the ones closest to the true zero-delay envelope.
        slope, intercept = fit
        lower = [
            p for p in points
            if p[1] - (intercept + slope * (p[0] - self._x0)) <= 0.0
        ]
        if len(lower) >= 3:
            refined = self._least_squares(lower)
            if refined is not None:
                slope, intercept = refined

        self._slope = slope
        self._intercept = intercept

    def _least_squares(self, points):
        n = len(points)
        sx = sy = sxx = sxy = 0.0
        for x_us, delta in points:
            x = x_us - self._x0
            sx += x
            sy += delta
            sxx += x * x
            sxy += x * delta
        denom = n * sxx - sx * sx
        if denom <= 0.0:
            return None
        slope = (n * sxy - sx * sy) / denom
        intercept = (sy - slope * sx) / n
        return slope, intercept


def unwrap_u32(previous: Optional[int], raw: int) -> int:
    """Extend a wrapping 32-bit microsecond counter to a monotonic 64-bit one."""
    if previous is None:
        return raw
    delta = (raw - (previous & 0xFFFFFFFF)) & 0xFFFFFFFF
    return previous + delta


def signed32(value: int) -> int:
    value &= 0xFFFFFFFF
    return value - 0x100000000 if value >= 0x80000000 else value
