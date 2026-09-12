"""Turning the receiver's output into missed-poll statistics.

The receiver prints one line per received packet:

    <pipe> <gap>

where gap is the microseconds since the previous packet it received on *any*
pipe. Two things are counted from that, and they answer different questions.

Per foot, which is what the experiment is about. Each transmitter is measured
against its own previous packet and the full polling interval:

    intervals = round(pipe_gap / tx_interval)
    missed    = intervals - 1

For the link as a whole, the same arithmetic against the slot, which is the
spacing between consecutive receptions from any transmitter:

    slot   = tx_interval / transmitters
    slots  = round(gap / slot)
    missed = slots - 1

The aggregate view is what remains if the firmware ever stops printing the
pipe, so it is kept either way. A gap that is not near a whole number of slots
is counted as ambiguous rather than folded into the loss number, so a broken
assumption shows up as a number instead of corrupting the result.
"""

from __future__ import annotations

import collections
from dataclasses import dataclass, field
from statistics import median
from typing import List, Optional

from .clocksync import MinEnvelopeClock
from .gapstream import MAX_PIPES, NUM_PIPES, TX_INTERVAL_US, GapSample

BURST_BUCKETS = 8  # runs of 1..7 and 8-or-more missed polls

# Gaps at least this long are reported as dropouts as well as being counted.
DEFAULT_OUTAGE_US = 10_000

# Samples used to work out the slot before locking it in.
_SLOT_SAMPLES = 400

# Where in the sorted gaps the nominal spacing is read off. Low, because loss
# pushes gaps longer and never shorter, so the short end is the reliable end.
_SLOT_PERCENTILE = 0.2

# The receiver's RTT buffer holds a backlog that drains far faster than real
# time when the host first attaches. Those gaps are receiver-time with no
# matching host-time, so counting them would push coverage above 1.0 and could
# mask a later shortfall. Cumulative coverage starts after this much host time.
DEFAULT_COVERAGE_WARMUP_S = 2.0

# Attaching to a receiver that has been running drains whatever its RTT buffer
# held, far faster than real time. Measured on the robot: a 10 s capture
# delivered 59.7 s of receiver time, so five sixths of it predated the run. That
# is not experiment data, and counting it buries the part that is. Lines are
# discarded until the arrival pace comes back to real time.
DEFAULT_DRAIN_RATIO = 1.5     # receiver-seconds per host-second before it counts
DEFAULT_DRAIN_WINDOW_S = 0.25
DEFAULT_DRAIN_MAX_S = 20.0

# Polling interval detection. Each sensor's interval is read off its own gaps
# rather than assumed: the firmware has run at 500 us with two transmitters and
# at 250 us with one, and loss only means something against the right one.
_INTERVAL_SAMPLES = 200        # gaps held per sensor before deciding
_INTERVAL_FALLBACK_US = TX_INTERVAL_US


def estimate_interval(gaps: List[float]) -> Optional[float]:
    """The polling interval implied by one sensor's printed gaps.

    Gaps are whole multiples of the interval and loss only ever makes one
    longer, so the most common gap is the interval itself even under heavy
    loss: a lost poll turns one line into a longer line, it does not multiply
    the long ones. Duplicates are shorter but rare and do not move the mode.
    The mode is taken at 10 us resolution, then refined with the median of the
    gaps near it so the printed +-1 us jitter does not bias the result.
    """
    usable = [g for g in gaps if 50 <= g <= 20_000]
    if not usable:
        return None
    bins = collections.Counter(int(g / 10 + 0.5) * 10 for g in usable)
    mode = max(bins.items(), key=lambda kv: (kv[1], -kv[0]))[0]
    near = sorted(g for g in usable if abs(g - mode) <= 0.15 * mode)
    return float(round(near[len(near) // 2])) if near else float(mode)

# Largest number of interleaved transmitters the slot search will consider.
_MAX_TRANSMITTERS = 4


def _percentile(ordered: List[float], fraction: float) -> float:
    if not ordered:
        return 0.0
    idx = int(round(fraction * (len(ordered) - 1)))
    return ordered[max(0, min(idx, len(ordered) - 1))]


def _missed_from(gap: float, period: float) -> tuple:
    """How many polls a gap spans, and how far it sits from a whole number."""
    count = int(gap / period + 0.5)  # round half up, not Python's half-even
    return count, abs(gap - count * period)


class SlotEstimator:
    """Works out the spacing between consecutive receptions.

    Measured from the gaps themselves, using a low percentile rather than the
    median: loss only ever makes a gap longer, so the short end of the
    distribution is where the nominal spacing lives, and that stays true even
    when most polls are being lost.

    Counting distinct pipes would be a tempting shortcut and it is wrong. It
    assumes the transmitters interleave, and on this robot they do not: with
    both pipes reporting, the arrivals were spaced 500 us apart rather than the
    250 us that two interleaved feet would give, and assuming two turned every
    nominal gap into a missed slot and the link into 82% loss that did not
    exist. The pipe count is still tracked, but only to report the disagreement,
    which is itself the useful signal.
    """

    def __init__(self, tx_interval_us: int, transmitters: int = 0) -> None:
        self.tx_interval_us = tx_interval_us
        self._samples: List[int] = []
        self._pipes_seen = set()
        self.locked = False
        self.from_pipe_ids = False
        self.observed_spacing = 0.0
        # Incremented when a transmitter turns up after the slot was already
        # decided, which invalidates every link-level count taken before it.
        self.relock_count = 0
        self.transmitters = 0
        self.slot_us = float(tx_interval_us)

        if transmitters > 0:
            self.transmitters = transmitters
            self.slot_us = tx_interval_us / transmitters
            self.locked = True
            self._forced = True
        else:
            self._forced = False

    def add(self, gap_us: int, pipe: int = -1) -> None:
        if pipe >= 0 and pipe not in self._pipes_seen:
            self._pipes_seen.add(pipe)
            # A foot that starts transmitting after the slot was fixed would
            # otherwise leave the slot too wide forever: every interleaved
            # arrival then reads as a fractional slot and the link-level loss
            # becomes nonsense, while still reporting the pipes it has seen.
            # Observed on hardware, where the second foot came up late and the
            # link was reported at 55% loss against a 500 us slot that should
            # have been 250.
            if self.locked and not self._forced:
                # Start the measurement over: the samples collected so far
                # describe the spacing before this transmitter existed.
                self._samples = []
                self.locked = False
                self.relock_count += 1
        if self.locked:
            return
        self._samples.append(gap_us)
        if len(self._samples) >= _SLOT_SAMPLES:
            self._lock()

    def finish(self) -> None:
        """Lock in whatever has been seen, for very short runs."""
        if not self.locked and self._samples:
            self._lock()

    def _lock(self) -> None:
        ordered = sorted(self._samples)
        idx = int(_SLOT_PERCENTILE * (len(ordered) - 1))
        self.observed_spacing = float(ordered[max(0, idx)])
        self.transmitters = min(
            range(1, _MAX_TRANSMITTERS + 1),
            key=lambda n: abs(self.observed_spacing - self.tx_interval_us / n),
        )
        self.slot_us = self.tx_interval_us / self.transmitters
        self.locked = True

    @property
    def interleaved(self) -> bool:
        """Do the pipes on the air match the spacing actually observed?

        False means more transmitters are reporting than the arrival spacing
        accounts for, i.e. they are sharing slots instead of taking turns.
        """
        return len(self._pipes_seen) <= max(1, self.transmitters)

    @property
    def observed_median(self) -> float:
        return median(self._samples) if self._samples else 0.0

    @property
    def pipes_seen(self) -> list:
        return sorted(self._pipes_seen)


@dataclass
class _Window:
    received: int = 0
    missed: int = 0
    ambiguous: int = 0
    outages: int = 0
    max_burst: int = 0
    gap_sum: float = 0.0
    gaps: List[float] = field(default_factory=list)

    def reset(self) -> None:
        self.received = 0
        self.missed = 0
        self.ambiguous = 0
        self.outages = 0
        self.max_burst = 0
        self.gap_sum = 0.0
        self.gaps = []


@dataclass
class PipeSnapshot:
    """One transmitter, measured against its own previous packet."""

    up: bool = False
    interval_us: float = 0.0   # fixed, or detected from its gaps
    age_us: float = 0.0
    received: int = 0
    missed: int = 0
    expected: int = 0
    loss_rate: float = 0.0
    max_burst: int = 0
    ambiguous_gaps: int = 0
    gap_mean_us: float = 0.0
    gap_min_us: float = 0.0
    gap_max_us: float = 0.0
    gap_p99_us: float = 0.0
    cum_received: int = 0
    cum_missed: int = 0
    cum_expected: int = 0
    cum_loss_rate: float = 0.0
    cum_ambiguous_gaps: int = 0
    longest_gap_us: int = 0
    # Loss with a dropout counted once rather than once per poll inside it. A
    # single 42 s outage is 84,800 missed polls and swamps every ordinary drop;
    # this view answers "how often did the link break" instead of "how many
    # polls did we lose", and the two numbers say different things.
    cum_missed_events: int = 0
    cum_loss_rate_events: float = 0.0
    cum_outages: int = 0
    # Gaps shorter than one poll. A sensor cannot beat its own cadence, so these
    # are the same packet delivered twice.
    cum_duplicates: int = 0
    elapsed_s: float = 0.0
    rate_hz: float = 0.0
    # Polls missed in the gap that is still open, i.e. since this transmitter's
    # last packet. Counted here and not in cum_missed, which only ever sees gaps
    # that closed. Without it a foot that goes off the air freezes its loss rate
    # at whatever it was instead of climbing toward 100%, which is how a dead
    # foot came to sit at a steady 75% on the robot.
    open_missed: int = 0
    burst_hist: List[int] = field(default_factory=lambda: [0] * BURST_BUCKETS)


@dataclass
class Snapshot:
    link_up: bool = False
    age_us: float = 0.0
    slot_us: float = 0.0
    transmitters: int = 0
    slot_locked: bool = False
    slot_from_pipe_ids: bool = False
    slot_changes: int = 0
    draining: bool = False
    drained_s: float = 0.0
    drain_seconds: float = 0.0
    pipes_seen: int = 0
    interleaved: bool = True

    received: int = 0
    missed: int = 0
    expected: int = 0
    loss_rate: float = 0.0
    max_burst: int = 0
    ambiguous_gaps: int = 0
    outages: int = 0
    coverage: float = 0.0

    gap_mean_us: float = 0.0
    gap_min_us: float = 0.0
    gap_max_us: float = 0.0
    gap_p99_us: float = 0.0

    cum_received: int = 0
    cum_missed: int = 0
    cum_expected: int = 0
    cum_loss_rate: float = 0.0
    cum_ambiguous_gaps: int = 0
    cum_outages: int = 0
    cum_coverage: float = 0.0
    longest_gap_us: int = 0
    burst_hist: List[int] = field(default_factory=lambda: [0] * BURST_BUCKETS)

    have_pipe_ids: bool = False
    other_pipe_received: int = 0
    pipes: List[PipeSnapshot] = field(
        default_factory=lambda: [PipeSnapshot() for _ in range(NUM_PIPES)])


@dataclass
class GapEvent:
    """One parsed line, annotated and ready to publish."""

    gap_us: int
    missed_before: int
    t_prx_us: int
    t_host_us: int
    pipe: int
    pipe_gap_us: float
    pipe_missed_before: int


class _PipeState:
    def __init__(self) -> None:
        self.window = _Window()
        self.last_t: Optional[int] = None
        self.last_host_us: Optional[float] = None
        self.cum_received = 0
        self.cum_missed = 0        # every missed poll counted
        self.cum_missed_events = 0 # an outage counts once, not once per poll
        self.cum_outages = 0
        self.cum_duplicates = 0
        self.cum_ambiguous = 0
        self.longest_gap_us = 0
        self.elapsed_us = 0        # this sensor's own timeline, from its gaps
        self.burst_hist = [0] * BURST_BUCKETS
        # This sensor's polling interval, fixed by the caller or detected from
        # its own gaps. Gaps are held in `pending` until it is known.
        self.interval_us: Optional[float] = None
        self.pending: List[tuple] = []


class GapAggregator:
    def __init__(
        self,
        tx_interval_us: int = TX_INTERVAL_US,
        transmitters: int = 0,
        tolerance_fraction: float = 0.3,
        outage_us: int = DEFAULT_OUTAGE_US,
        link_timeout_s: float = 0.05,
        coverage_warmup_s: float = DEFAULT_COVERAGE_WARMUP_S,
        drain_enabled: bool = False,   # the caller decides; see prx_lcm_bridge
    ) -> None:
        # 0 means detect the interval per sensor from its own gaps.
        self.tx_interval_us = tx_interval_us
        self.tolerance_fraction = tolerance_fraction
        self.outage_us = outage_us
        self.link_timeout_us = link_timeout_s * 1e6

        self.slot = SlotEstimator(tx_interval_us or TX_INTERVAL_US, transmitters)
        self.window = _Window()
        self.pipes = [_PipeState() for _ in range(NUM_PIPES)]
        # Used only when the firmware prints a bare gap with no pipe id. Then
        # there is one stream and the gap is its interval, so the same
        # accounting applies; the totals are reported as the link's.
        self._nopipe = _PipeState()
        self.have_pipe_ids = False
        self.other_pipe_received = 0

        # The receiver's clock, rebuilt by accumulating the gaps. Exact as long
        # as coverage holds at 1.0.
        self.t_prx_us = 0
        self.host_clock = MinEnvelopeClock(bucket_s=0.1, window_s=10.0)

        self.cum_received = 0
        self.cum_gap_sum = 0.0

        self._last_t_prx = 0
        # Each pipe carries its own clock now, so "how far has the run got" is
        # the furthest any of them has reached.
        self._newest_elapsed_us = 0
        self._slot_relocks = 0
        self.slot_changes = 0
        self._pending: List[GapSample] = []
        self._last_host_us: Optional[float] = None
        self._first_host_us: Optional[float] = None
        self._window_start_us: Optional[float] = None
        self._coverage_warmup_us = coverage_warmup_s * 1e6
        self._coverage_start_host_us: Optional[float] = None
        self._coverage_start_gap_sum = 0.0

        self._draining = drain_enabled
        self.drained_us = 0.0
        self.drain_seconds = 0.0
        self._drain_start: Optional[float] = None
        self._drain_window_start: Optional[float] = None
        self._drain_gap_sum = 0.0

    # -- ingest ---------------------------------------------------------
    def _Drain(self, sample: GapSample, host_mono_us: float) -> bool:
        """Swallow the RTT backlog. True while the line should be discarded.

        The backlog is real receiver data, but it is from before the operator
        started the run, and it arrives compressed into a fraction of a second.
        Draining until the pace is back to real time is what makes coverage, the
        packet timeline and the scenario windows mean anything.
        """
        if self._drain_start is None:
            self._drain_start = host_mono_us
            self._drain_window_start = host_mono_us
            self._drain_per_pipe = {}

        # Per pipe, because with a last_time per pipe every sensor's gaps cover
        # the whole run on their own: N sensors make the combined sum N times
        # elapsed, and a combined threshold would never be reached.
        key = sample.pipe if sample.pipe >= 0 else -1
        self._drain_per_pipe[key] = self._drain_per_pipe.get(key, 0.0) + sample.gap_us
        self.drained_us = max(self.drained_us, self._drain_per_pipe[key])

        elapsed = host_mono_us - self._drain_window_start
        if elapsed < DEFAULT_DRAIN_WINDOW_S * 1e6:
            return True

        pace = max(self._drain_per_pipe.values()) / elapsed
        self._drain_window_start = host_mono_us
        self._drain_per_pipe = {}

        gave_up = (host_mono_us - self._drain_start) > DEFAULT_DRAIN_MAX_S * 1e6
        if pace <= DEFAULT_DRAIN_RATIO or gave_up:
            self._draining = False
            self.drain_seconds = (host_mono_us - self._drain_start) / 1e6
        return True

    def on_gap(self, sample: GapSample, host_mono_us: float) -> Optional[GapEvent]:
        """Account for one printed line.

        Nothing is buffered: a printed gap is already the interval this
        measures, so there is no slot to work out first and no reason to wait.
        """
        if self._draining:
            self._Drain(sample, host_mono_us)
            return None

        if self._first_host_us is None:
            self._first_host_us = host_mono_us
            self._window_start_us = host_mono_us
        self._last_host_us = host_mono_us

        if (self._coverage_start_host_us is None
                and host_mono_us - self._first_host_us >= self._coverage_warmup_us):
            self._coverage_start_host_us = host_mono_us
            self._coverage_start_gap_sum = max(
                [st.elapsed_us for st in self.pipes] + [self._nopipe.elapsed_us])

        self.slot.add(sample.gap_us, sample.pipe)
        return self._account(sample, host_mono_us)

    def _ResetLinkTotals(self) -> None:
        """Drop the link-level history after the slot changed under it.

        Those counts were taken against a slot that has turned out to be wrong,
        so they cannot be added to the ones that follow. The per-pipe totals are
        untouched: each transmitter is measured against the full polling
        interval, which does not depend on how many others are on the air.
        """
        self.slot_changes += 1
        self.window.reset()
        self.cum_received = 0
        self.cum_missed = 0
        self.cum_ambiguous = 0
        self.cum_outages = 0
        self.longest_gap_us = 0
        self.burst_hist = [0] * BURST_BUCKETS

    def _account(self, sample: GapSample, host_mono_us: float) -> GapEvent:
        """Account for one printed line.

        There is nothing to compute at the link level. The receiver keeps a
        last_time per pipe, so a printed gap belongs to one sensor and says
        nothing about the others; the arrival order of the combined stream is
        not recoverable from these numbers and any "link loss" built from them
        is an artifact. Everything meaningful is per pipe.
        """
        gap = sample.gap_us

        self.window.received += 1
        self.cum_received += 1
        self.window.gap_sum += gap
        self.cum_gap_sum += gap
        self.window.gaps.append(float(gap))

        pipe_gap = 0.0
        pipe_missed = 0
        if 0 <= sample.pipe < NUM_PIPES:
            pipe_gap, pipe_missed = self._account_pipe(sample.pipe, gap,
                                                       host_mono_us)
        elif sample.pipe >= NUM_PIPES:
            self.have_pipe_ids = True
            self.other_pipe_received += 1
        else:
            # No pipe id: one stream, and the gap is its interval.
            pipe_gap, pipe_missed = self._account_state(self._nopipe, gap,
                                                        host_mono_us)

        self.host_clock.add(self._newest_elapsed_us,
                            host_mono_us - self._newest_elapsed_us)
        t_host = int(round(self._newest_elapsed_us +
                           self.host_clock.offset_at(self._newest_elapsed_us)))

        return GapEvent(gap_us=gap, missed_before=pipe_missed,
                        t_prx_us=self._newest_elapsed_us, t_host_us=t_host,
                        pipe=sample.pipe, pipe_gap_us=pipe_gap,
                        pipe_missed_before=pipe_missed)

    def _account_pipe(self, pipe: int, gap_us: int, host_mono_us: float) -> tuple:
        self.have_pipe_ids = True
        return self._account_state(self.pipes[pipe], gap_us, host_mono_us)

    def _account_state(self, state: "_PipeState", gap_us: int,
                       host_mono_us: float) -> tuple:
        """Route one gap to the accounting once the sensor's interval is known."""
        if state.interval_us is None and self.tx_interval_us > 0:
            state.interval_us = float(self.tx_interval_us)
        if state.interval_us is not None:
            return self._apply(state, gap_us, host_mono_us)

        # Interval not yet known: hold the gap, then replay everything held once
        # there are enough to decide, so the opening packets still count.
        state.pending.append((gap_us, host_mono_us))
        state.last_host_us = host_mono_us
        if len(state.pending) < _INTERVAL_SAMPLES:
            return float(gap_us), 0
        return self._lock_interval(state)

    def _lock_interval(self, state: "_PipeState") -> tuple:
        found = estimate_interval([g for g, _ in state.pending])
        state.interval_us = found if found else float(_INTERVAL_FALLBACK_US)
        pending, state.pending = state.pending, []
        result = (0.0, 0)
        for gap, host in pending:
            result = self._apply(state, gap, host)
        return result

    def finish(self) -> None:
        """Decide the interval for any sensor still collecting, for short runs."""
        for state in self.pipes + [self._nopipe]:
            if state.interval_us is None and state.pending:
                self._lock_interval(state)

    def _apply(self, state: "_PipeState", gap_us: int,
               host_mono_us: float) -> tuple:
        """Account for one sensor's own inter-packet interval.

        The receiver keeps a last_time PER PIPE, so the number it prints on a
        pipe-N line is the time since pipe N's own previous packet. It is
        already the quantity this measures; nothing is reconstructed, and the
        gaps on one pipe are independent of what any other pipe is doing.

        The earlier version of this accumulated every gap into one timeline and
        then differenced it per pipe. With per-pipe gaps that double-counts
        time, which is what turned a 24.7% loss into a reported 59.5%.
        """
        state.window.received += 1
        state.cum_received += 1
        state.last_host_us = host_mono_us

        missed = 0
        if state.last_t is not None:
            intervals, residual = _missed_from(gap_us, state.interval_us)
            missed = max(0, intervals - 1)

            if intervals < 1:
                # Shorter than one poll: this sensor cannot beat its own
                # cadence, so the packet is a duplicate delivery.
                state.cum_duplicates += 1
            elif residual > state.interval_us * self.tolerance_fraction:
                state.window.ambiguous += 1
                state.cum_ambiguous += 1

            if missed > 0:
                state.window.missed += missed
                state.cum_missed += missed
                state.window.max_burst = max(state.window.max_burst, missed)
                state.burst_hist[min(missed, BURST_BUCKETS) - 1] += 1
                if gap_us >= self.outage_us:
                    state.cum_outages += 1
                    state.cum_missed_events += 1   # the whole dropout, once
                else:
                    state.cum_missed_events += missed

            state.window.gaps.append(float(gap_us))
            state.longest_gap_us = max(state.longest_gap_us, gap_us)

        state.elapsed_us += gap_us
        state.last_t = state.elapsed_us
        self._newest_elapsed_us = max(self._newest_elapsed_us, state.elapsed_us)
        return float(gap_us), missed

    # -- publish --------------------------------------------------------
    def snapshot(self, host_mono_us: float) -> Snapshot:
        self.host_clock.update()
        snap = Snapshot()
        win = self.window

        known = [st.interval_us for st in self.pipes + [self._nopipe]
                 if st.interval_us]
        snap.slot_us = float(known[0]) if known else float(self.tx_interval_us)
        snap.transmitters = max(1, len(self.slot.pipes_seen))
        snap.slot_locked = True
        snap.slot_from_pipe_ids = self.slot.from_pipe_ids
        snap.slot_changes = self.slot_changes
        snap.draining = self._draining
        snap.drained_s = self.drained_us / 1e6
        snap.drain_seconds = self.drain_seconds
        snap.pipes_seen = len(self.slot.pipes_seen)
        snap.interleaved = self.slot.interleaved

        snap.received = win.received
        snap.missed = win.missed
        snap.expected = win.received + win.missed
        snap.loss_rate = win.missed / snap.expected if snap.expected else 0.0
        snap.max_burst = win.max_burst
        snap.ambiguous_gaps = win.ambiguous
        snap.outages = win.outages

        if self._window_start_us is not None:
            elapsed = host_mono_us - self._window_start_us
            snap.coverage = win.gap_sum / elapsed if elapsed > 0 else 0.0
        self._window_start_us = host_mono_us

        if win.gaps:
            ordered = sorted(win.gaps)
            snap.gap_mean_us = sum(ordered) / len(ordered)
            snap.gap_min_us = ordered[0]
            snap.gap_max_us = ordered[-1]
            snap.gap_p99_us = _percentile(ordered, 0.99)

        if self.have_pipe_ids:
            # Received is a line count. There is deliberately no link-level
            # loss when the pipes are known: see _account.
            snap.cum_received = self.cum_received
            snap.cum_missed = 0
            snap.cum_expected = self.cum_received
        else:
            snap.cum_received = self._nopipe.cum_received
            snap.cum_missed = self._nopipe.cum_missed
            snap.cum_expected = snap.cum_received + snap.cum_missed
            snap.cum_outages = self._nopipe.cum_outages
            snap.longest_gap_us = self._nopipe.longest_gap_us
            snap.cum_ambiguous_gaps = self._nopipe.cum_ambiguous
        snap.cum_loss_rate = (snap.cum_missed / snap.cum_expected
                              if snap.cum_expected else 0.0)
        snap.burst_hist = list(self._nopipe.burst_hist) if not self.have_pipe_ids \
            else [0] * BURST_BUCKETS
        snap.cum_ambiguous_gaps = self.cum_ambiguous
        snap.cum_outages = self.cum_outages
        snap.longest_gap_us = self.longest_gap_us
        snap.burst_hist = list(self.burst_hist)

        if self._coverage_start_host_us is not None:
            total = host_mono_us - self._coverage_start_host_us
            # The busiest sensor's own timeline against the wall clock. Summing
            # every pipe would read N when nothing is wrong.
            observed = max(
                [st.elapsed_us for st in self.pipes] + [self._nopipe.elapsed_us]
            ) - self._coverage_start_gap_sum
            # Below half a second the ratio is dominated by where the window
            # boundaries happen to fall, so it is not yet a measurement.
            snap.cum_coverage = observed / total if total > 500_000 else -1.0
        else:
            # Still inside the warmup. Negative means not yet measurable, which
            # readers already understand; the windowed value would swing
            # between 0 and 1 here and is not worth reporting as coverage.
            snap.cum_coverage = -1.0

        if self._last_host_us is not None:
            snap.age_us = max(0.0, host_mono_us - self._last_host_us)
            snap.link_up = snap.age_us < self.link_timeout_us

        snap.have_pipe_ids = self.have_pipe_ids
        snap.other_pipe_received = self.other_pipe_received
        snap.pipes = [self._pipe_snapshot(p, host_mono_us) for p in self.pipes]

        win.reset()
        return snap

    def _pipe_snapshot(self, state: _PipeState, host_mono_us: float) -> PipeSnapshot:
        out = PipeSnapshot()
        win = state.window

        out.received = win.received
        out.missed = win.missed
        out.expected = win.received + win.missed
        out.loss_rate = win.missed / out.expected if out.expected else 0.0
        out.max_burst = win.max_burst
        out.ambiguous_gaps = win.ambiguous

        if win.gaps:
            ordered = sorted(win.gaps)
            out.gap_mean_us = sum(ordered) / len(ordered)
            out.gap_min_us = ordered[0]
            out.gap_max_us = ordered[-1]
            out.gap_p99_us = _percentile(ordered, 0.99)

        # The gap that has not closed yet counts too: a transmitter that has
        # been silent for a second has missed those polls whether or not it ever
        # sends again. When it does send, the closed gap lands in cum_missed and
        # this term returns to zero, so nothing is counted twice.
        out.interval_us = state.interval_us or 0.0
        if (state.last_t is not None and state.interval_us
                and self._newest_elapsed_us > state.elapsed_us):
            open_gap = self._newest_elapsed_us - state.elapsed_us
            out.open_missed = max(0, int(open_gap / state.interval_us + 0.5) - 1)

        out.cum_outages = state.cum_outages
        out.cum_duplicates = state.cum_duplicates
        out.elapsed_s = state.elapsed_us / 1e6
        out.rate_hz = (state.cum_received / out.elapsed_s) if out.elapsed_s else 0.0
        out.cum_missed_events = state.cum_missed_events + out.open_missed
        denom_events = state.cum_received + out.cum_missed_events
        out.cum_loss_rate_events = (out.cum_missed_events / denom_events
                                    if denom_events else 0.0)

        out.cum_received = state.cum_received
        out.cum_missed = state.cum_missed + out.open_missed
        out.cum_expected = out.cum_received + out.cum_missed
        out.cum_loss_rate = (out.cum_missed / out.cum_expected
                             if out.cum_expected else 0.0)
        out.cum_ambiguous_gaps = state.cum_ambiguous
        out.longest_gap_us = state.longest_gap_us
        out.burst_hist = list(state.burst_hist)

        if state.last_host_us is not None:
            out.age_us = max(0.0, host_mono_us - state.last_host_us)
            out.up = out.age_us < self.link_timeout_us

        win.reset()
        return out

    @property
    def cum_missed(self) -> int:
        """Missed polls on the single stream, when there are no pipe ids."""
        return self._nopipe.cum_missed

    @property
    def cum_ambiguous(self) -> int:
        return self._nopipe.cum_ambiguous

    @property
    def cum_outages(self) -> int:
        return self._nopipe.cum_outages

    @property
    def longest_gap_us(self) -> int:
        return self._nopipe.longest_gap_us

    @property
    def burst_hist(self) -> List[int]:
        return self._nopipe.burst_hist

    def host_offset_us(self) -> float:
        return self.host_clock.offset_at(self.t_prx_us)
