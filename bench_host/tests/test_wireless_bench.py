#!/usr/bin/env python3
"""Unit tests for the ASCII gap parser and the missed-slot inference.

Run from bench_host/:   python3 -m unittest discover -s tests -v
"""

import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from wireless_bench.clocksync import MinEnvelopeClock, unwrap_u32
from wireless_bench.gapstream import TX_INTERVAL_US, GapParser, GapSample
from wireless_bench.linkstats import GapAggregator, SlotEstimator


def feed_gaps(aggregator, gaps, pipes=None, start_host_us=1_000_000.0,
              host_gaps=None):
    """Drive the aggregator, advancing the host clock with the stream."""
    host = start_host_us
    for i, gap in enumerate(gaps):
        host += (host_gaps[i] if host_gaps is not None else gap)
        pipe = pipes[i] if pipes is not None else -1
        aggregator.on_gap(GapSample(gap, pipe), host)
    return host


class TestParser(unittest.TestCase):
    def test_bare_numbers(self):
        parser = GapParser()
        parser.feed(b"999999\n")  # first line after attach is discarded
        self.assertEqual(parser.feed(b"250\n251\n249\n"),
                         [GapSample(250), GapSample(251), GapSample(249)])

    def test_boot_text_is_skipped_not_counted_as_error(self):
        parser = GapParser()
        stream = (b"*** Booting nRF Connect SDK v3.0.2 ***\r\n"
                  b"*** Using Zephyr OS v4.0.99 ***\r\n"
                  b"\x1b[0m<inf> esb_prx: Enhanced ShockBurst prx sample\x1b[0m\r\n"
                  b"111111\n250\n250\n")
        self.assertEqual(parser.feed(stream), [GapSample(250), GapSample(250)])
        self.assertEqual(parser.parse_errors, 0)
        self.assertGreater(parser.lines_skipped, 0)

    def test_first_value_is_discarded(self):
        """The receiver's first gap is measured from a counter that began at 0."""
        parser = GapParser()
        out = parser.feed(b"3529834112\n250\n")
        self.assertEqual(out, [GapSample(250)])

    def test_split_reads_are_reassembled(self):
        parser = GapParser()
        parser.feed(b"999\n")
        got = []
        for byte in b"250\n2":
            got += parser.feed(bytes([byte]))
        got += parser.feed(b"51\n")
        self.assertEqual(got, [GapSample(250), GapSample(251)])

    def test_optional_pipe_prefix(self):
        parser = GapParser()
        parser.feed(b"0 999\n")
        self.assertEqual(parser.feed(b"0 250\n1,251\n0:249\n"),
                         [GapSample(250, 0), GapSample(251, 1),
                          GapSample(249, 0)])
        self.assertTrue(parser.saw_pipe_ids)

    def test_pipe_above_the_tracked_two_is_still_parsed(self):
        """Eight prefixes are configured, so a higher pipe is not malformed."""
        parser = GapParser()
        parser.feed(b"0 999\n")
        self.assertEqual(parser.feed(b"3 250\n"), [GapSample(250, 3)])
        self.assertEqual(parser.parse_errors, 0)

    def test_impossible_pipe_is_an_error(self):
        parser = GapParser()
        parser.feed(b"0 999\n")
        self.assertEqual(parser.feed(b"9 250\n"), [])
        self.assertEqual(parser.parse_errors, 1)

    def test_binary_noise_does_not_grow_the_buffer(self):
        parser = GapParser()
        parser.feed(b"\xa5\x5a\x00\xff" * 400)  # no newline anywhere
        self.assertLessEqual(len(parser._buf), 512)


class TestSlotEstimator(unittest.TestCase):
    def test_two_interleaved_transmitters(self):
        est = SlotEstimator(TX_INTERVAL_US)
        for _ in range(500):
            est.add(250)
        self.assertTrue(est.locked)
        self.assertEqual(est.transmitters, 2)
        self.assertEqual(est.slot_us, 250)

    def test_single_transmitter(self):
        est = SlotEstimator(TX_INTERVAL_US)
        for _ in range(500):
            est.add(500)
        self.assertEqual(est.transmitters, 1)
        self.assertEqual(est.slot_us, 500)

    def test_loss_does_not_move_the_estimate(self):
        """Loss only lengthens gaps, so the median stays on the slot."""
        rng = random.Random(0)
        est = SlotEstimator(TX_INTERVAL_US)
        for _ in range(500):
            est.add(500 if rng.random() < 0.2 else 250)
        self.assertEqual(est.slot_us, 250)

    def test_explicit_override_is_respected(self):
        est = SlotEstimator(TX_INTERVAL_US, transmitters=2)
        self.assertTrue(est.locked)
        self.assertEqual(est.slot_us, 250)
        for _ in range(500):
            est.add(500)  # contradicted by the data, but the operator wins
        self.assertEqual(est.slot_us, 250)


class TestLossInference(unittest.TestCase):
    """The headline metric: missed polls inferred from each sensor's gaps.

    The receiver keeps a last_time per pipe, so a printed gap is the interval
    between one sensor's own consecutive packets. A bare gap with no pipe id is
    read the same way, as the single stream's interval.
    """

    def test_clean_stream_has_no_loss(self):
        agg = GapAggregator()
        feed_gaps(agg, [500] * 1000)
        self.assertEqual(agg.cum_missed, 0)
        self.assertEqual(agg.cum_received, 1000)
        self.assertEqual(agg.cum_ambiguous, 0)

    def test_double_interval_is_one_missed_poll(self):
        agg = GapAggregator()
        feed_gaps(agg, [500] * 10 + [1000] + [500] * 10)
        self.assertEqual(agg.cum_missed, 1)
        self.assertEqual(agg.burst_hist[0], 1)

    def test_burst_lengths_land_in_the_right_bucket(self):
        agg = GapAggregator()
        # 2, 3 and 9 intervals: 1, 2 and 8 missed polls.
        feed_gaps(agg, [500] * 5 + [1000, 1500, 4500] + [500] * 5)
        self.assertEqual(agg.cum_missed, 1 + 2 + 8)
        self.assertEqual(agg.burst_hist[0], 1)
        self.assertEqual(agg.burst_hist[1], 1)
        self.assertEqual(agg.burst_hist[7], 1)

    def test_loss_rate_matches_an_injected_rate(self):
        rng = random.Random(11)
        gaps, missed_truth, pending = [], 0, 0
        for _ in range(40000):
            if rng.random() < 0.03:
                pending += 1
                missed_truth += 1
                continue
            gaps.append(500 * (pending + 1))
            pending = 0
        agg = GapAggregator()
        feed_gaps(agg, gaps)
        self.assertEqual(agg.cum_missed, missed_truth)
        self.assertAlmostEqual(
            agg.cum_missed / (agg.cum_missed + agg.cum_received), 0.03,
            delta=0.003)

    def test_jitter_within_tolerance_is_not_counted_as_loss(self):
        rng = random.Random(5)
        agg = GapAggregator()
        feed_gaps(agg, [500 + rng.randint(-120, 120) for _ in range(5000)])
        self.assertEqual(agg.cum_missed, 0)
        self.assertEqual(agg.cum_ambiguous, 0)

    def test_gap_far_from_a_whole_interval_is_flagged(self):
        agg = GapAggregator()
        feed_gaps(agg, [500] * 5 + [760] + [500] * 5)
        self.assertEqual(agg.cum_ambiguous, 1)

    def test_a_gap_shorter_than_one_poll_is_a_duplicate(self):
        """A sensor cannot beat its own cadence; 132 us repeats were seen."""
        agg = GapAggregator()
        feed_gaps(agg, [500] * 5 + [132] + [500] * 5, pipes=[0] * 11)
        self.assertEqual(agg.pipes[0].cum_duplicates, 1)
        self.assertEqual(agg.pipes[0].cum_missed, 0)

    def test_outage_counted_once_or_per_poll(self):
        """Both views of the same dropout, which differ by a lot."""
        agg = GapAggregator(outage_us=10_000)
        feed_gaps(agg, [500] * 10 + [40_000] + [500] * 10, pipes=[0] * 21)
        state = agg.pipes[0]
        self.assertEqual(state.cum_missed, 79)        # every poll in the gap
        self.assertEqual(state.cum_missed_events, 1)  # one dropout
        self.assertEqual(state.cum_outages, 1)

    def test_per_pipe_counts_use_each_transmitter_own_gap(self):
        agg = GapAggregator()
        # Each line is that sensor's own interval, so pipe 0 missing one poll
        # shows as a 1000 on pipe 0 and changes nothing on pipe 1.
        feed_gaps(agg, [500, 500, 500, 500, 1000, 500, 500],
                  [0, 1, 0, 1, 0, 1, 0])
        self.assertEqual([p.cum_missed for p in agg.pipes], [1, 0])
        self.assertEqual([p.cum_received for p in agg.pipes], [4, 3])

    def test_counters_survive_a_long_run(self):
        agg = GapAggregator()
        feed_gaps(agg, [500] * 20000, pipes=[0] * 20000)
        self.assertEqual(agg.pipes[0].cum_received, 20000)
        self.assertEqual(agg.pipes[0].cum_missed, 0)
        self.assertAlmostEqual(agg.pipes[0].elapsed_us / 1e6, 10.0, delta=0.01)


class TestPerFoot(unittest.TestCase):
    """With the pipe printed, each transmitter gets its own timeline."""

    def _interleaved(self, n_slots, drop=()):
        """Two sensors taking turns, each printing its OWN interval.

        The receiver keeps a last_time per pipe, so a pipe-N line carries the
        time since pipe N's previous packet. A healthy pair therefore prints
        500 on every line regardless of which pipe it is; a sensor that drops a
        poll prints 1000 on its next line, and the other pipe is unaffected.
        """
        gaps, pipes = [], []
        pending = {0: 0, 1: 0}
        for slot in range(n_slots):
            pipe = slot % 2
            if slot in drop:
                pending[pipe] += 1
                continue
            gaps.append(500 * (pending[pipe] + 1))
            pipes.append(pipe)
            pending[pipe] = 0
        return gaps, pipes

    def test_clean_interleaved_stream(self):
        agg = GapAggregator()
        gaps, pipes = self._interleaved(2000)
        feed_gaps(agg, gaps, pipes)
        self.assertEqual(agg.cum_missed, 0)
        for pipe in agg.pipes:
            self.assertEqual(pipe.cum_missed, 0)
            self.assertEqual(pipe.cum_received, 1000)

    def test_one_foot_losing_packets_is_isolated(self):
        agg = GapAggregator()
        # Drop three of pipe 1's slots; pipe 0 is untouched throughout.
        gaps, pipes = self._interleaved(1000, drop={101, 303, 505})
        feed_gaps(agg, gaps, pipes)
        self.assertEqual([p.cum_missed for p in agg.pipes], [0, 3])

    def test_per_pipe_gaps_sit_on_the_polling_interval(self):
        agg = GapAggregator()
        gaps, pipes = self._interleaved(1000)
        host = feed_gaps(agg, gaps, pipes)
        snap = agg.snapshot(host)
        for pipe in snap.pipes:
            self.assertAlmostEqual(pipe.gap_mean_us, 500.0, delta=1.0)
            # Each sensor's own timeline covers the whole run, not half of it.
            self.assertAlmostEqual(pipe.elapsed_s, 0.25, delta=0.01)
            self.assertAlmostEqual(pipe.rate_hz, 2000.0, delta=20.0)

    def test_one_transmitter_silent_from_the_start(self):
        """Only pipe 0 ever transmits, so the slot is the full interval."""
        agg = GapAggregator()
        feed_gaps(agg, [500] * 1000, [0] * 1000)
        self.assertEqual(agg.slot.transmitters, 1)
        self.assertEqual(agg.slot.slot_us, 500)
        self.assertEqual(agg.cum_missed, 0)
        self.assertEqual(agg.pipes[0].cum_received, 1000)
        self.assertEqual(agg.pipes[1].cum_received, 0)

    def test_pipe_above_one_counts_for_the_link_only(self):
        """Its gap is real elapsed time, so it must not be thrown away."""
        agg = GapAggregator(transmitters=2)
        gaps = [250] * 300
        pipes = [(0, 1, 3)[i % 3] for i in range(300)]
        host = feed_gaps(agg, gaps, pipes)
        snap = agg.snapshot(host)
        self.assertEqual(snap.other_pipe_received, 100)
        self.assertEqual(snap.cum_received, 300)
        self.assertEqual([p.cum_received for p in snap.pipes], [100, 100])

    def test_windowed_per_pipe_counters_reset_each_snapshot(self):
        agg = GapAggregator()
        gaps, pipes = self._interleaved(1000)
        host = feed_gaps(agg, gaps, pipes)
        first = agg.snapshot(host)
        second = agg.snapshot(host)
        self.assertEqual(first.pipes[0].received, 500)
        self.assertEqual(second.pipes[0].received, 0)
        self.assertEqual(second.pipes[0].cum_received, 500)


class TestSilentTransmitter(unittest.TestCase):
    def test_a_foot_going_silent_climbs_toward_total_loss(self):
        """It used to freeze: loss is only booked when a gap CLOSES.

        On the robot a dead foot sat at a steady 75% for minutes, which reads
        like a bad link rather than no link.
        """
        agg = GapAggregator(transmitters=1)
        host = 1_000_000.0
        for i in range(100):
            host += 500
            agg.on_gap(GapSample(500, 1 if i % 2 else 0), host)
        self.assertAlmostEqual(agg.snapshot(host).pipes[1].cum_loss_rate, 0.0,
                               delta=0.02)

        for _ in range(8000):      # 4 s with pipe 1 off the air
            host += 500
            agg.on_gap(GapSample(500, 0), host)
        snap = agg.snapshot(host)
        self.assertGreater(snap.pipes[1].cum_loss_rate, 0.98)
        self.assertFalse(snap.pipes[1].up)
        self.assertGreater(snap.pipes[1].open_missed, 7000)

    def test_the_open_gap_is_not_counted_twice(self):
        agg = GapAggregator(transmitters=1)
        host = 1_000_000.0
        for i in range(100):
            host += 500
            agg.on_gap(GapSample(500, 1 if i % 2 else 0), host)
        for _ in range(2000):
            host += 500
            agg.on_gap(GapSample(500, 0), host)
        during = agg.snapshot(host).pipes[1].cum_missed

        host += 500                       # pipe 1 finally speaks again
        agg.on_gap(GapSample(500, 1), host)
        after = agg.snapshot(host).pipes[1].cum_missed
        self.assertAlmostEqual(after, during, delta=2)


class TestBacklogDrain(unittest.TestCase):
    """Attaching to a running receiver delivers its RTT buffer all at once."""

    def test_backlog_is_discarded_and_live_data_is_not(self):
        agg = GapAggregator(transmitters=2, drain_enabled=True,
                            coverage_warmup_s=0.0)
        # 20 s of receiver time arriving in 20 ms: the buffer emptying.
        host = feed_gaps(agg, [250] * 80000, host_gaps=[0.25] * 80000)
        self.assertTrue(agg.drained_us > 15e6)
        self.assertEqual(agg.cum_received, 0)   # none of it counted

        # Then the live stream, at the pace the receiver actually runs. The
        # detector needs a window or two at the live pace to notice, so roughly
        # half a second of live data goes with the backlog. That is paid once at
        # bridge startup, long before any scenario begins.
        host = feed_gaps(agg, [250] * 8000, start_host_us=host)
        self.assertGreater(agg.cum_received, 5000)
        snap = agg.snapshot(host)
        self.assertFalse(snap.draining)
        self.assertAlmostEqual(snap.cum_coverage, 1.0, delta=0.05)

    def test_drain_off_counts_everything(self):
        agg = GapAggregator(transmitters=2, drain_enabled=False)
        feed_gaps(agg, [250] * 1000, host_gaps=[0.25] * 1000)
        self.assertEqual(agg.cum_received, 1000)


class TestStreamIntegrity(unittest.TestCase):
    def test_coverage_is_not_reported_before_it_means_anything(self):
        """A fraction of a second of data is not a coverage measurement."""
        agg = GapAggregator(transmitters=2, coverage_warmup_s=0.0)
        host = feed_gaps(agg, [250] * 400)   # 0.1 s
        self.assertEqual(agg.snapshot(host).cum_coverage, -1.0)

    def test_coverage_is_one_when_every_line_arrives(self):
        # Long enough to clear the minimum span below which the ratio is just
        # where the window boundaries fell.
        agg = GapAggregator(transmitters=2, coverage_warmup_s=0.0)
        host = feed_gaps(agg, [250] * 12000)
        snap = agg.snapshot(host)
        self.assertAlmostEqual(snap.cum_coverage, 1.0, delta=0.01)

    def test_backlog_drain_at_startup_does_not_inflate_coverage(self):
        """Attaching to a running receiver drains a buffered backlog first.

        Those gaps are receiver-time with no matching host-time. Counting them
        would push coverage above 1.0 and could mask a later shortfall.
        """
        agg = GapAggregator(transmitters=2, coverage_warmup_s=2.0)
        # Two seconds of buffered gaps arriving in 10 ms, then real-time data.
        backlog = [250] * 8000
        feed_gaps(agg, backlog, host_gaps=[1.25] * 8000)
        host = feed_gaps(agg, [250] * 40000, start_host_us=1_010_000.0)
        snap = agg.snapshot(host)
        self.assertAlmostEqual(snap.cum_coverage, 1.0, delta=0.05)

    def test_coverage_falls_when_lines_are_dropped(self):
        """Dropped RTT output removes gaps, so they stop covering the timeline."""
        agg = GapAggregator(transmitters=2, coverage_warmup_s=0.0)
        gaps = [250] * 8000
        # The host clock advances by twice each gap: half the lines never made
        # it out of the receiver.
        host = feed_gaps(agg, gaps, host_gaps=[500] * 8000)
        snap = agg.snapshot(host)
        self.assertAlmostEqual(snap.cum_coverage, 0.5, delta=0.02)
        self.assertEqual(agg.cum_missed, 0)  # the surviving gaps look nominal


class TestClockHandling(unittest.TestCase):
    def test_envelope_recovers_offset_and_drift(self):
        rng = random.Random(1)
        clock = MinEnvelopeClock(bucket_s=0.1, window_s=10.0)
        true = lambda x: 5000.0 + 30e-6 * x  # noqa: E731
        for i in range(20000):
            x = i * 500.0
            clock.add(x, true(x) + rng.expovariate(1 / 400.0))
        clock.update()
        self.assertAlmostEqual(clock.offset_at(5e6), true(5e6), delta=25.0)
        self.assertAlmostEqual(clock.drift_ppm, 30.0, delta=3.0)

    def test_unwrap_across_the_32_bit_boundary(self):
        value = unwrap_u32(None, 0xFFFFFF00)
        value = unwrap_u32(value, 0x00000100)
        self.assertEqual(value, 0xFFFFFF00 + 0x200)


class TestIntervalDetection(unittest.TestCase):
    """Each sensor's polling interval is read off its own gaps.

    The firmware has run at 500 us with two transmitters and at 250 us with
    one. Against the wrong interval a nominal 250 us gap reads as half a poll
    and a missed poll at 250 reads as nominal, so loss is badly undercounted.
    """

    @staticmethod
    def _stream(interval, n, loss=0.0, seed=0, dupes=0):
        rng = random.Random(seed)
        gaps, pending, truth = [], 0, 0
        for _ in range(n):
            if rng.random() < loss:
                pending += 1
                truth += 1
                continue
            gaps.append(interval * (pending + 1) + rng.randint(-1, 1))
            pending = 0
        for k in range(dupes):
            gaps.insert(50 + 97 * k, 132)
        return gaps, truth

    def test_estimate_250_despite_loss_and_duplicates(self):
        from wireless_bench.linkstats import estimate_interval
        gaps, _ = self._stream(250, 400, loss=0.05, seed=1, dupes=3)
        self.assertEqual(estimate_interval(gaps), 250.0)

    def test_estimate_500(self):
        from wireless_bench.linkstats import estimate_interval
        gaps, _ = self._stream(500, 400, loss=0.05, seed=2)
        self.assertEqual(estimate_interval(gaps), 500.0)

    def test_auto_detects_250_and_counts_loss_exactly(self):
        gaps, truth = self._stream(250, 4000, loss=0.03, seed=3)
        agg = GapAggregator(tx_interval_us=0)
        feed_gaps(agg, gaps, pipes=[0] * len(gaps))
        agg.finish()
        state = agg.pipes[0]
        self.assertEqual(state.interval_us, 250.0)
        self.assertEqual(state.cum_received, len(gaps))
        self.assertEqual(state.cum_missed, truth)
        self.assertEqual(state.cum_ambiguous, 0)

    def test_packets_held_while_detecting_are_counted(self):
        agg = GapAggregator(tx_interval_us=0)
        feed_gaps(agg, [250] * 50, pipes=[0] * 50)
        self.assertEqual(agg.pipes[0].cum_received, 0)   # still deciding
        agg.finish()
        self.assertEqual(agg.pipes[0].cum_received, 50)
        self.assertEqual(agg.pipes[0].interval_us, 250.0)

    def test_forced_interval_is_honoured(self):
        agg = GapAggregator(tx_interval_us=500)
        feed_gaps(agg, [250] * 300, pipes=[0] * 300)
        self.assertEqual(agg.pipes[0].interval_us, 500.0)
        # Why detection is the default: forced to 500, every 250 gap is off-grid.
        self.assertGreater(agg.pipes[0].cum_ambiguous, 250)

    def test_sensors_with_different_intervals(self):
        agg = GapAggregator(tx_interval_us=0)
        gaps = [250, 500] * 400
        pipes = [0, 1] * 400
        feed_gaps(agg, gaps, pipes)
        agg.finish()
        self.assertEqual(agg.pipes[0].interval_us, 250.0)
        self.assertEqual(agg.pipes[1].interval_us, 500.0)
        self.assertEqual(agg.pipes[0].cum_missed, 0)
        self.assertEqual(agg.pipes[1].cum_missed, 0)

    def test_library_default_is_still_a_fixed_500(self):
        agg = GapAggregator()
        feed_gaps(agg, [500] * 10, pipes=[0] * 10)
        self.assertEqual(agg.pipes[0].interval_us, 500.0)
        self.assertEqual(agg.pipes[0].cum_received, 10)


if __name__ == "__main__":
    unittest.main()
