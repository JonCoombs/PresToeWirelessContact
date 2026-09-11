"""Turning PRX records into missed-polling-interval and latency statistics.

Each PTX transmits once per polling interval, so the gap between consecutive
receptions on the same pipe says how many polls went missing:

    intervals = round(gap / tx_interval)
    missed    = intervals - 1

A gap that is not close to a whole number of intervals means the assumption
broke down, so it is counted separately as an ambiguous gap rather than being
folded into the loss number. The sequence numbers in the payload give an
independent count of the same loss, reported alongside as a cross-check.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

from .clocksync import MinEnvelopeClock, unwrap_u32
from .records import NUM_PIPES, PacketRecord, SummaryRecord, TX_INTERVAL_US

# A sequence jump beyond this is a transmitter restart, not a run of losses.
MAX_SEQ_DELTA = 1000

BURST_BUCKETS = 5  # runs of 1, 2, 3, 4 and 5-or-more missed polls


def _percentile(sorted_values: List[float], fraction: float) -> float:
    if not sorted_values:
        return 0.0
    idx = int(round(fraction * (len(sorted_values) - 1)))
    return sorted_values[max(0, min(idx, len(sorted_values) - 1))]


@dataclass
class _WindowAccumulator:
    received: int = 0
    missed: int = 0
    ambiguous: int = 0
    max_burst: int = 0
    intervals: List[float] = field(default_factory=list)
    latencies: List[float] = field(default_factory=list)

    def reset(self) -> None:
        self.received = 0
        self.missed = 0
        self.ambiguous = 0
        self.max_burst = 0
        self.intervals = []
        self.latencies = []


@dataclass
class LinkSnapshot:
    link_up: bool = False
    seq: int = 0
    contact: int = 0
    age_us: float = 0.0
    received: int = 0
    missed: int = 0
    expected: int = 0
    loss_rate: float = 0.0
    max_burst: int = 0
    ambiguous_gaps: int = 0
    interval_mean_us: float = 0.0
    interval_min_us: float = 0.0
    interval_max_us: float = 0.0
    interval_p99_us: float = 0.0
    latency_mean_us: float = 0.0
    latency_min_us: float = 0.0
    latency_max_us: float = 0.0
    latency_p99_us: float = 0.0
    cum_received: int = 0
    cum_missed: int = 0
    cum_loss_rate: float = 0.0
    cum_missed_seq: int = 0
    cum_ambiguous_gaps: int = 0
    burst_hist: List[int] = field(default_factory=lambda: [0] * BURST_BUCKETS)


@dataclass
class PacketSample:
    """One packet, annotated and ready to publish."""

    pipe: int
    seq: int
    t_rx_us: int
    t_host_us: int
    interval_us: float
    latency_us: float
    missed_before: int
    contact: int


class _Link:
    def __init__(self, tx_interval_us: int, gap_tolerance_us: float) -> None:
        self.tx_interval_us = tx_interval_us
        self.gap_tolerance_us = gap_tolerance_us
        self.window = _WindowAccumulator()

        self.last_t_rx: Optional[int] = None
        self.last_seq: Optional[int] = None
        self.last_contact = 0
        self.last_host_us = 0.0

        self.cum_received = 0
        self.cum_missed = 0
        self.cum_missed_seq = 0
        self.cum_ambiguous = 0
        self.burst_hist = [0] * BURST_BUCKETS

        # PTX transmit clock against the PRX receive clock. Both are free
        # running, so only the shape above the floor is meaningful.
        self.tx_clock = MinEnvelopeClock(bucket_s=0.2, window_s=20.0)
        self._tx_delta0: Optional[int] = None


class BenchAggregator:
    """Accumulates every record and produces one snapshot per publish tick."""

    def __init__(
        self,
        tx_interval_us: int = TX_INTERVAL_US,
        gap_tolerance_us: float = 150.0,
        link_timeout_s: float = 0.05,
    ) -> None:
        self.tx_interval_us = tx_interval_us
        self.link_timeout_us = link_timeout_s * 1e6
        self.links = [_Link(tx_interval_us, gap_tolerance_us) for _ in range(NUM_PIPES)]

        # PRX clock against the robot's monotonic clock.
        self.host_clock = MinEnvelopeClock(bucket_s=0.1, window_s=10.0)
        self._t_rx_unwrapped: Optional[int] = None

        self.prx_dropped_records = 0
        self.prx_rx_count = [0] * NUM_PIPES
        self.prx_missed_count = [0] * NUM_PIPES
        self.prx_resync_count = 0
        self.seq_resyncs = 0
        self.last_summary: Optional[SummaryRecord] = None

    # -- ingest ---------------------------------------------------------
    def on_packet(self, rec: PacketRecord, host_mono_us: float) -> PacketSample:
        t_rx = unwrap_u32(self._t_rx_unwrapped, rec.t_rx_us)
        self._t_rx_unwrapped = t_rx

        # The host always reads a record after the PRX wrote it, so the minimum
        # of this difference is the true offset between the two clocks.
        self.host_clock.add(t_rx, host_mono_us - t_rx)

        link = self.links[rec.pipe]
        self.prx_dropped_records += rec.dropped

        interval_us = 0.0
        missed = 0
        if link.last_t_rx is not None:
            gap = t_rx - link.last_t_rx
            interval_us = float(gap)
            intervals = int((gap + self.tx_interval_us // 2) // self.tx_interval_us)
            residual = abs(gap - intervals * self.tx_interval_us)

            if intervals < 1 or residual > link.gap_tolerance_us:
                link.window.ambiguous += 1
                link.cum_ambiguous += 1
            if intervals > 1:
                missed = intervals - 1
                link.window.missed += missed
                link.cum_missed += missed
                link.window.max_burst = max(link.window.max_burst, missed)
                link.burst_hist[min(missed, BURST_BUCKETS) - 1] += 1

            link.window.intervals.append(interval_us)

        if link.last_seq is not None:
            seq_delta = (rec.seq - link.last_seq) & 0xFFFF
            if seq_delta == 0 or seq_delta > MAX_SEQ_DELTA:
                self.seq_resyncs += 1
            else:
                link.cum_missed_seq += seq_delta - 1

        latency_us = self._update_latency(link, rec, t_rx)

        link.last_t_rx = t_rx
        link.last_seq = rec.seq
        link.last_contact = rec.contact
        link.last_host_us = host_mono_us
        link.window.received += 1
        link.cum_received += 1

        t_host_us = int(round(t_rx + self.host_clock.offset_at(t_rx)))
        return PacketSample(
            pipe=rec.pipe,
            seq=rec.seq,
            t_rx_us=t_rx,
            t_host_us=t_host_us,
            interval_us=interval_us,
            latency_us=latency_us,
            missed_before=missed,
            contact=rec.contact,
        )

    def _update_latency(self, link: _Link, rec: PacketRecord, t_rx: int) -> float:
        """Send-to-receive delay with the constant clock offset removed.

        The PTX and PRX counters are unrelated, so only the excess above the
        floor of this difference is meaningful. That floor is the fixed radio
        turnaround, and what is reported is the jitter above it.
        """
        if rec.t_tx_us == 0:
            return 0.0

        delta = (rec.t_rx_us - rec.t_tx_us) & 0xFFFFFFFF
        if link._tx_delta0 is None:
            link._tx_delta0 = delta
        rel = delta - link._tx_delta0
        if rel > 0x7FFFFFFF:
            rel -= 0x100000000
        elif rel < -0x7FFFFFFF:
            rel += 0x100000000

        link.tx_clock.add(t_rx, rel)
        latency = float(rel) - link.tx_clock.offset_at(t_rx)
        link.window.latencies.append(latency)
        return latency

    def on_summary(self, rec: SummaryRecord) -> None:
        self.last_summary = rec
        self.prx_rx_count = list(rec.rx_count)
        self.prx_missed_count = list(rec.missed_gap)
        self.prx_resync_count = rec.resync_count
        # The device counter is authoritative: it includes records that never
        # reached the host because the RTT buffer was full.
        self.prx_dropped_records = max(self.prx_dropped_records, rec.dropped_records)

    # -- publish --------------------------------------------------------
    def snapshot(self, host_mono_us: float) -> List[LinkSnapshot]:
        self.host_clock.update()
        out = []
        for link in self.links:
            link.tx_clock.update()
            out.append(self._link_snapshot(link, host_mono_us))
            link.window.reset()
        return out

    def _link_snapshot(self, link: _Link, host_mono_us: float) -> LinkSnapshot:
        snap = LinkSnapshot()
        win = link.window

        snap.received = win.received
        snap.missed = win.missed
        snap.expected = win.received + win.missed
        snap.loss_rate = win.missed / snap.expected if snap.expected else 0.0
        snap.max_burst = win.max_burst
        snap.ambiguous_gaps = win.ambiguous

        if win.intervals:
            ordered = sorted(win.intervals)
            snap.interval_mean_us = sum(ordered) / len(ordered)
            snap.interval_min_us = ordered[0]
            snap.interval_max_us = ordered[-1]
            snap.interval_p99_us = _percentile(ordered, 0.99)

        if win.latencies:
            ordered = sorted(win.latencies)
            snap.latency_mean_us = sum(ordered) / len(ordered)
            snap.latency_min_us = ordered[0]
            snap.latency_max_us = ordered[-1]
            snap.latency_p99_us = _percentile(ordered, 0.99)

        snap.cum_received = link.cum_received
        snap.cum_missed = link.cum_missed
        cum_expected = link.cum_received + link.cum_missed
        snap.cum_loss_rate = link.cum_missed / cum_expected if cum_expected else 0.0
        snap.cum_missed_seq = link.cum_missed_seq
        snap.cum_ambiguous_gaps = link.cum_ambiguous
        snap.burst_hist = list(link.burst_hist)

        snap.seq = link.last_seq if link.last_seq is not None else 0
        snap.contact = link.last_contact
        if link.last_t_rx is not None:
            t_host = link.last_t_rx + self.host_clock.offset_at(link.last_t_rx)
            snap.age_us = max(0.0, host_mono_us - t_host)
            snap.link_up = (host_mono_us - link.last_host_us) < self.link_timeout_us
        return snap

    @property
    def prx_utime(self) -> int:
        """PRX clock at the moment of the newest record, unwrapped."""
        return self._t_rx_unwrapped or 0

    def host_offset_us(self) -> float:
        if self._t_rx_unwrapped is None:
            return 0.0
        return self.host_clock.offset_at(self._t_rx_unwrapped)
