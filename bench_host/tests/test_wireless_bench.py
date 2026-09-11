#!/usr/bin/env python3
"""Unit tests for the host-side record framing and loss inference.

Run from bench_host/:   python3 -m unittest discover -s tests -v
"""

import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from wireless_bench.clocksync import MinEnvelopeClock, unwrap_u32
from wireless_bench.linkstats import BenchAggregator
from wireless_bench.records import (
    PacketRecord,
    RecordFramer,
    SummaryRecord,
    TX_INTERVAL_US,
    encode_packet_record,
    encode_summary_record,
    xor8,
)


def make_packet(pipe=0, seq=0, t_rx=1000, t_tx=500, dropped=0, contact=0):
    return PacketRecord(pipe, seq, t_rx & 0xFFFFFFFF, t_tx & 0xFFFFFFFF,
                        dropped, contact)


class TestFraming(unittest.TestCase):
    def test_packet_round_trip(self):
        rec = make_packet(pipe=1, seq=4242, t_rx=0xDEADBEEF, t_tx=0x12345678,
                          dropped=3, contact=0x05)
        out = RecordFramer().feed(encode_packet_record(rec))
        self.assertEqual(out, [rec])

    def test_summary_round_trip(self):
        rec = SummaryRecord(summary_seq=9, t_us=123456, rx_count=(10, 20),
                            missed_gap=(1, 2), missed_seq=(1, 2),
                            dropped_records=7, resync_count=1)
        out = RecordFramer().feed(encode_summary_record(rec))
        self.assertEqual(out, [rec])

    def test_recovers_after_console_text(self):
        """Zephyr's console shares the RTT channel; text must not cost records."""
        framer = RecordFramer()
        stream = bytearray(b"*** Booting Zephyr OS build v3.7.0 ***\r\n")
        expected = []
        t = 1000
        for i in range(50):
            rec = make_packet(pipe=i % 2, seq=i, t_rx=t, t_tx=t - 70)
            expected.append(rec)
            stream += encode_packet_record(rec)
            if i == 20:
                stream += b"\r\n[00:00:01.234] <inf> esb_prx: something\r\n"
            t += TX_INTERVAL_US // 2

        got = framer.feed(bytes(stream))
        self.assertEqual(got, expected)
        self.assertGreater(framer.skipped_bytes, 0)

    def test_starts_mid_record(self):
        """Attaching to a running target lands in the middle of a record."""
        records = [make_packet(seq=i, t_rx=1000 + i * 500, t_tx=930 + i * 500)
                   for i in range(10)]
        stream = b"".join(encode_packet_record(r) for r in records)
        got = RecordFramer().feed(stream[7:])  # start part way through record 0
        self.assertEqual(got, records[1:])

    def test_split_reads_are_reassembled(self):
        records = [make_packet(seq=i, t_rx=1000 + i * 500, t_tx=930 + i * 500)
                   for i in range(20)]
        stream = b"".join(encode_packet_record(r) for r in records)
        framer = RecordFramer()
        got = []
        for byte in stream:
            got += framer.feed(bytes([byte]))
        self.assertEqual(got, records)

    def test_corrupt_record_is_rejected(self):
        rec = make_packet(seq=5, t_rx=2000, t_tx=1930)
        blob = bytearray(encode_packet_record(rec))
        blob[6] ^= 0xFF  # flip a timestamp bit, checksum no longer matches
        framer = RecordFramer()
        self.assertEqual(framer.feed(bytes(blob)), [])
        self.assertEqual(framer.parse_errors, 1)

    def test_impossible_pipe_is_rejected(self):
        """A well-formed record naming a pipe that cannot exist is noise."""
        blob = bytearray(encode_packet_record(make_packet()))
        blob[1] = 7
        blob[-1] = xor8(blob[:-1])  # checksum the corrupted record correctly
        self.assertEqual(RecordFramer().feed(bytes(blob)), [])


class TestClockHandling(unittest.TestCase):
    def test_unwrap_across_the_32_bit_boundary(self):
        value = unwrap_u32(None, 0xFFFFFF00)
        value = unwrap_u32(value, 0x00000100)
        self.assertEqual(value, 0xFFFFFF00 + 0x200)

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


class TestLossInference(unittest.TestCase):
    """The headline metric: missed polling intervals inferred from gaps."""

    def _feed(self, aggregator, pipe, kept_slots, start_us=1_000_000):
        seq = 0
        host = float(start_us)
        for slot in range(max(kept_slots) + 1):
            t_rx = start_us + slot * TX_INTERVAL_US
            if slot in kept_slots:
                aggregator.on_packet(
                    make_packet(pipe=pipe, seq=seq & 0xFFFF, t_rx=t_rx,
                                t_tx=t_rx - 70),
                    host + slot * TX_INTERVAL_US)
            seq += 1

    def test_single_gap_counts_one_missed_poll(self):
        agg = BenchAggregator()
        self._feed(agg, 0, kept_slots={0, 1, 3, 4})
        link = agg.links[0]
        self.assertEqual(link.cum_missed, 1)
        self.assertEqual(link.cum_missed_seq, 1)
        self.assertEqual(link.burst_hist[0], 1)
        self.assertEqual(link.cum_ambiguous, 0)

    def test_burst_lengths_land_in_the_right_bucket(self):
        agg = BenchAggregator()
        # Gaps of 2, 3 and 6 intervals: 1, 2 and 5 missed polls.
        self._feed(agg, 0, kept_slots={0, 2, 5, 11})
        link = agg.links[0]
        self.assertEqual(link.cum_missed, 1 + 2 + 5)
        self.assertEqual(link.burst_hist, [1, 1, 0, 0, 1])

    def test_gap_and_sequence_counts_agree_under_random_loss(self):
        rng = random.Random(4)
        agg = BenchAggregator()
        t = 1_000_000
        host = float(t)
        seq = 0
        for _ in range(20000):
            if rng.random() > 0.03:
                agg.on_packet(make_packet(pipe=0, seq=seq & 0xFFFF, t_rx=t,
                                          t_tx=t - 70), host)
            seq += 1
            t += TX_INTERVAL_US
            host += TX_INTERVAL_US
        link = agg.links[0]
        self.assertEqual(link.cum_missed, link.cum_missed_seq)
        self.assertEqual(link.cum_ambiguous, 0)
        self.assertAlmostEqual(
            link.cum_missed / (link.cum_missed + link.cum_received), 0.03,
            delta=0.005)

    def test_jitter_within_tolerance_is_not_counted_as_loss(self):
        rng = random.Random(5)
        agg = BenchAggregator()
        t = 1_000_000
        host = float(t)
        for seq in range(5000):
            jittered = t + rng.randint(-70, 70)  # gap error stays under 150 us
            agg.on_packet(make_packet(pipe=0, seq=seq & 0xFFFF, t_rx=jittered,
                                      t_tx=jittered - 70), host)
            t += TX_INTERVAL_US
            host += TX_INTERVAL_US
        self.assertEqual(agg.links[0].cum_missed, 0)
        self.assertEqual(agg.links[0].cum_ambiguous, 0)

    def test_gap_far_from_a_whole_interval_is_flagged_not_counted(self):
        agg = BenchAggregator()
        base = 1_000_000
        # Gaps of 250 us and 700 us: neither is near a whole interval.
        for seq, t_rx in enumerate([base, base + 250, base + 950]):
            agg.on_packet(make_packet(pipe=0, seq=seq, t_rx=t_rx,
                                      t_tx=t_rx - 70), float(t_rx))
        self.assertEqual(agg.links[0].cum_ambiguous, 2)
        self.assertEqual(agg.links[0].cum_missed, 0)

    def test_pipes_are_counted_independently(self):
        agg = BenchAggregator()
        # Pipe 1 runs half an interval out of phase and loses one poll.
        self._feed(agg, 0, kept_slots={0, 1, 2, 3})
        self._feed(agg, 1, kept_slots={0, 2, 3}, start_us=1_000_250)
        self.assertEqual(agg.links[0].cum_missed, 0)
        self.assertEqual(agg.links[1].cum_missed, 1)
        self.assertEqual(agg.links[0].cum_received, 4)
        self.assertEqual(agg.links[1].cum_received, 3)

    def test_transmitter_restart_is_not_counted_as_loss(self):
        agg = BenchAggregator()
        t = 1_000_000
        for seq in range(10):
            agg.on_packet(make_packet(pipe=0, seq=40000 + seq, t_rx=t,
                                      t_tx=t - 70), float(t))
            t += TX_INTERVAL_US
        # The transmitter reboots: sequence restarts, and the gap is long.
        t += 3_000_000
        for seq in range(10):
            agg.on_packet(make_packet(pipe=0, seq=seq, t_rx=t, t_tx=t - 70),
                          float(t))
            t += TX_INTERVAL_US
        self.assertEqual(agg.seq_resyncs, 1)
        self.assertEqual(agg.links[0].cum_missed_seq, 0)

    def test_counters_survive_the_prx_clock_wrapping(self):
        agg = BenchAggregator()
        start = 0xFFFFFFFF - 4 * TX_INTERVAL_US
        for seq in range(20):
            t = (start + seq * TX_INTERVAL_US) & 0xFFFFFFFF
            agg.on_packet(make_packet(pipe=0, seq=seq, t_rx=t, t_tx=t - 70),
                          float(start + seq * TX_INTERVAL_US))
        self.assertEqual(agg.links[0].cum_received, 20)
        self.assertEqual(agg.links[0].cum_missed, 0)
        self.assertEqual(agg.links[0].cum_ambiguous, 0)


if __name__ == "__main__":
    unittest.main()
