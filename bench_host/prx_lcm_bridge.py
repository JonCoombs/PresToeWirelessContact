#!/usr/bin/env python3
"""Publish ESB wireless-contact link health on LCM, from the robot computer.

Run this next to the controller, not inside it. It reads the binary record
stream the PRX board pushes over SEGGER RTT, counts missed polling intervals
and latency per foot, and publishes the result on the same LCM multicast group
the controller uses. Anything already logging that group, logexp included,
picks the data up with no further setup.

Typical use on the robot:

    ./prx_lcm_bridge.py

Dry run with no hardware attached, to check the pipeline end to end:

    ./prx_lcm_bridge.py --source sim --sim-loss 0.02

See README.md for how the two data streams line up in time.
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "lcm_py"))

import lcm  # noqa: E402

from wireless_bench import sources  # noqa: E402
from wireless_bench.linkstats import BenchAggregator  # noqa: E402
from wireless_bench.records import (  # noqa: E402
    NUM_PIPES,
    PacketRecord,
    RecordFramer,
    SummaryRecord,
    TX_INTERVAL_US,
)
from wireless_contact_packets_lcmt import wireless_contact_packets_lcmt  # noqa: E402
from wireless_contact_stats_lcmt import wireless_contact_stats_lcmt  # noqa: E402

DEFAULT_LCM_URL = "udpm://239.255.76.67:7667?ttl=255"


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )

    src = p.add_argument_group("input")
    src.add_argument(
        "--source", default="rtt",
        help="rtt (default), sim, file:PATH to replay a raw capture, or "
             "serial:/dev/ttyACM0")
    src.add_argument(
        "--rtt-backend", default="auto",
        choices=["auto", "pylink", "telnet", "rttlogger"],
        help="how to reach RTT; auto tries pylink, then telnet, then rttlogger")
    src.add_argument("--rtt-channel", type=int, default=0,
                     help="RTT up-buffer the firmware writes records to")
    src.add_argument("--jlink-device", default=sources.DEFAULT_DEVICE)
    src.add_argument("--jlink-speed", type=int, default=sources.DEFAULT_SPEED_KHZ,
                     help="SWD speed in kHz")
    src.add_argument("--jlink-serial", default=None,
                     help="J-Link serial number, when more than one is attached")
    src.add_argument("--telnet-port", type=int, default=sources.DEFAULT_TELNET_PORT)
    src.add_argument("--baud", type=int, default=1000000,
                     help="baud rate for the serial source")
    src.add_argument("--replay-realtime", action="store_true",
                     help="pace a file replay instead of reading it at full speed")
    src.add_argument("--sim-loss", type=float, default=0.01,
                     help="per-packet loss probability for the simulated source")
    src.add_argument("--sim-seed", type=int, default=None)

    out = p.add_argument_group("output")
    out.add_argument("--lcm-url", default=DEFAULT_LCM_URL)
    out.add_argument("--stats-channel", default="wireless_contact_stats")
    out.add_argument("--packets-channel", default="wireless_contact_packets")
    out.add_argument("--rate", type=float, default=100.0,
                     help="stats publish rate in Hz")
    out.add_argument("--no-publish-packets", dest="publish_packets",
                     action="store_false",
                     help="publish only the aggregated stats, not per-packet detail")
    out.add_argument("--max-packets-per-message", type=int, default=256)
    out.add_argument("--raw-capture", default=None,
                     help="also write the raw record stream to this file")

    cfg = p.add_argument_group("measurement")
    cfg.add_argument("--tx-interval-us", type=int, default=TX_INTERVAL_US,
                     help="nominal PTX polling interval; loss is counted in "
                          "multiples of this")
    cfg.add_argument("--gap-tolerance-us", type=float, default=150.0,
                     help="how far a gap may sit from a whole number of "
                          "intervals before it is called ambiguous")
    cfg.add_argument("--sync-channel", default="prestoebiped_state",
                     help="controller channel to timestamp for alignment; "
                          "empty string disables it")
    cfg.add_argument("--duration", type=float, default=0.0,
                     help="stop after this many seconds, 0 means run until "
                          "interrupted")
    cfg.add_argument("--quiet", action="store_true",
                     help="suppress the one-second status line")
    return p


class ControllerClock:
    """Timestamps a controller channel on the bridge's own monotonic clock.

    The bridge does not decode the message. It only needs to know when the
    controller last published, which pins the controller's sample stream to the
    same time base as the radio data without changing anything in the
    controller itself.
    """

    def __init__(self, url: str, channel: str) -> None:
        self.last_mono_us = 0
        self.count = 0
        self._stop = threading.Event()
        self._lc = lcm.LCM(url)
        self._lc.subscribe(channel, self._on_message)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _on_message(self, channel, data):  # noqa: ARG002 - LCM callback shape
        self.last_mono_us = int(time.monotonic() * 1e6)
        self.count += 1

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._lc.handle_timeout(200)
            except Exception:  # noqa: BLE001 - never take down the bridge
                time.sleep(0.1)

    def stop(self) -> None:
        self._stop.set()


class Bridge:
    def __init__(self, args) -> None:
        self.args = args
        self.framer = RecordFramer()
        self.agg = BenchAggregator(
            tx_interval_us=args.tx_interval_us,
            gap_tolerance_us=args.gap_tolerance_us,
        )
        self.lc = lcm.LCM(args.lcm_url)
        self.source = sources.open_source(args)
        self.raw = open(args.raw_capture, "wb") if args.raw_capture else None

        self.ctrl = None
        if args.sync_channel:
            self.ctrl = ControllerClock(args.lcm_url, args.sync_channel)

        self.pending_packets = []
        self.messages_published = 0
        self.bytes_read = 0
        self.running = True
        self._t_start = time.monotonic()

    # -- main loop ------------------------------------------------------
    def run(self) -> int:
        args = self.args
        period = 1.0 / max(args.rate, 1e-3)
        next_publish = time.monotonic() + period
        next_status = time.monotonic() + 1.0
        deadline = self._t_start + args.duration if args.duration > 0 else None

        self._banner()

        while self.running:
            try:
                data = self.source.read(timeout=0.002)
            except sources.SourceError as exc:
                print(f"[prx-bridge] source failed: {exc}", file=sys.stderr)
                return 1

            now_mono = time.monotonic()
            now_us = now_mono * 1e6

            if data:
                self.bytes_read += len(data)
                if self.raw is not None:
                    self.raw.write(data)
                for record in self.framer.feed(data):
                    self._on_record(record, now_us)

            if now_mono >= next_publish:
                self._publish(now_us)
                # Absolute schedule, so a slow tick does not shift every later
                # one; skip ahead if we fell more than a whole period behind.
                next_publish += period
                if next_publish < now_mono:
                    next_publish = now_mono + period

            if not args.quiet and now_mono >= next_status:
                self._status()
                next_status = now_mono + 1.0

            if deadline is not None and now_mono >= deadline:
                self.running = False
            if getattr(self.source, "exhausted", False):
                self._publish(now_us)
                self.running = False

        return 0

    def _on_record(self, record, now_us: float) -> None:
        if isinstance(record, PacketRecord):
            sample = self.agg.on_packet(record, now_us)
            if self.args.publish_packets:
                self.pending_packets.append(sample)
        elif isinstance(record, SummaryRecord):
            self.agg.on_summary(record)

    # -- publishing -----------------------------------------------------
    def _publish(self, now_us: float) -> None:
        snaps = self.agg.snapshot(now_us)
        msg = wireless_contact_stats_lcmt()

        msg.host_utime = int(time.time() * 1e6)
        msg.host_mono_utime = int(now_us)
        msg.prx_utime = self.agg.prx_utime
        msg.prx_host_offset_us = int(round(self.agg.host_offset_us()))
        msg.prx_host_drift_ppm = self.agg.host_clock.drift_ppm
        msg.window_s = 1.0 / max(self.args.rate, 1e-3)
        msg.tx_interval_us = self.args.tx_interval_us

        msg.link_up = [1 if s.link_up else 0 for s in snaps]
        msg.seq = [s.seq for s in snaps]
        msg.contact = [s.contact for s in snaps]
        msg.age_us = [s.age_us for s in snaps]
        msg.received = [s.received for s in snaps]
        msg.missed = [s.missed for s in snaps]
        msg.expected = [s.expected for s in snaps]
        msg.loss_rate = [s.loss_rate for s in snaps]
        msg.max_burst = [s.max_burst for s in snaps]
        msg.ambiguous_gaps = [s.ambiguous_gaps for s in snaps]
        msg.interval_mean_us = [s.interval_mean_us for s in snaps]
        msg.interval_min_us = [s.interval_min_us for s in snaps]
        msg.interval_max_us = [s.interval_max_us for s in snaps]
        msg.interval_p99_us = [s.interval_p99_us for s in snaps]
        msg.latency_mean_us = [s.latency_mean_us for s in snaps]
        msg.latency_min_us = [s.latency_min_us for s in snaps]
        msg.latency_max_us = [s.latency_max_us for s in snaps]
        msg.latency_p99_us = [s.latency_p99_us for s in snaps]
        msg.cum_received = [s.cum_received for s in snaps]
        msg.cum_missed = [s.cum_missed for s in snaps]
        msg.cum_loss_rate = [s.cum_loss_rate for s in snaps]
        msg.burst_hist = [list(s.burst_hist) for s in snaps]
        msg.cum_missed_seq = [s.cum_missed_seq for s in snaps]
        msg.cum_ambiguous_gaps = [s.cum_ambiguous_gaps for s in snaps]

        msg.prx_rx_count = list(self.agg.prx_rx_count)
        msg.prx_missed_count = list(self.agg.prx_missed_count)
        msg.prx_dropped_records = self.agg.prx_dropped_records
        msg.prx_resync_count = self.agg.prx_resync_count
        msg.host_parse_errors = self.framer.parse_errors
        msg.host_resyncs = self.framer.resyncs

        msg.ctrl_last_mono_utime = self.ctrl.last_mono_us if self.ctrl else 0
        msg.ctrl_msg_count = self.ctrl.count if self.ctrl else 0

        self.lc.publish(self.args.stats_channel, msg.encode())
        self.messages_published += 1

        if self.args.publish_packets and self.pending_packets:
            self._publish_packets(now_us)

    def _publish_packets(self, now_us: float) -> None:
        batch_limit = max(1, self.args.max_packets_per_message)
        samples = self.pending_packets
        self.pending_packets = []

        for start in range(0, len(samples), batch_limit):
            chunk = samples[start : start + batch_limit]
            msg = wireless_contact_packets_lcmt()
            msg.host_utime = int(time.time() * 1e6)
            msg.host_mono_utime = int(now_us)
            msg.n = len(chunk)
            msg.pipe = [s.pipe for s in chunk]
            msg.seq = [s.seq for s in chunk]
            msg.t_rx_us = [s.t_rx_us for s in chunk]
            msg.t_host_us = [s.t_host_us for s in chunk]
            msg.interval_us = [s.interval_us for s in chunk]
            msg.latency_us = [s.latency_us for s in chunk]
            msg.missed_before = [min(s.missed_before, 32767) for s in chunk]
            msg.contact = [s.contact for s in chunk]
            self.lc.publish(self.args.packets_channel, msg.encode())

    # -- console --------------------------------------------------------
    def _banner(self) -> None:
        print(f"[prx-bridge] source:  {self.source.describe()}")
        print(f"[prx-bridge] LCM:     {self.args.lcm_url}")
        print(f"[prx-bridge] channel: {self.args.stats_channel} at "
              f"{self.args.rate:g} Hz"
              + (f" + {self.args.packets_channel}" if self.args.publish_packets
                 else ""))
        print(f"[prx-bridge] polling interval: {self.args.tx_interval_us} us")
        if self.ctrl:
            print(f"[prx-bridge] aligning against controller channel "
                  f"'{self.args.sync_channel}'")
        print("[prx-bridge] Ctrl+C to stop.")

    def _status(self) -> None:
        elapsed = max(1e-6, time.monotonic() - self._t_start)
        parts = []
        for pipe, link in enumerate(self.agg.links):
            total = link.cum_received + link.cum_missed
            loss = 100.0 * link.cum_missed / total if total else 0.0
            parts.append(
                f"pipe{pipe}: {link.cum_received / elapsed:7.1f} pkt/s "
                f"loss {loss:6.3f}% ({link.cum_missed} missed)")
        drops = self.agg.prx_dropped_records
        suffix = f"  prx-dropped {drops}" if drops else ""
        print(f"[{elapsed:7.1f}s] " + " | ".join(parts) + suffix, file=sys.stderr)

    def summary(self) -> None:
        elapsed = max(1e-6, time.monotonic() - self._t_start)
        print("")
        print(f"[prx-bridge] ran for {elapsed:.1f} s, "
              f"{self.messages_published} stats messages published")
        print(f"[prx-bridge] read {self.bytes_read / 1024.0:.1f} kB of records, "
              f"{self.framer.parse_errors} parse errors, "
              f"{self.framer.resyncs} resyncs")
        for pipe in range(NUM_PIPES):
            link = self.agg.links[pipe]
            total = link.cum_received + link.cum_missed
            loss = 100.0 * link.cum_missed / total if total else 0.0
            print(f"  pipe {pipe}: received {link.cum_received}, "
                  f"missed {link.cum_missed} polls ({loss:.4f}%), "
                  f"seq cross-check {link.cum_missed_seq}, "
                  f"ambiguous gaps {link.cum_ambiguous}")
            print(f"           loss runs 1/2/3/4/5+: "
                  + "/".join(str(v) for v in link.burst_hist))
        if self.agg.last_summary is not None:
            print(f"  PRX counters: received {list(self.agg.prx_rx_count)}, "
                  f"missed {list(self.agg.prx_missed_count)}, "
                  f"records dropped {self.agg.prx_dropped_records}")
        if self.agg.prx_dropped_records:
            print("  note: the PRX dropped records because the RTT buffer "
                  "filled. Per-packet detail has holes; the PRX counters above "
                  "remain exact.")

    def close(self) -> None:
        if self.ctrl:
            self.ctrl.stop()
        if self.raw is not None:
            self.raw.close()
        self.source.close()


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)

    try:
        bridge = Bridge(args)
    except sources.SourceError as exc:
        print(f"[prx-bridge] {exc}", file=sys.stderr)
        return 1

    def stop(signum, frame):  # noqa: ARG001 - signal handler shape
        bridge.running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    try:
        status = bridge.run()
    finally:
        bridge.summary()
        bridge.close()
    return status


if __name__ == "__main__":
    sys.exit(main())
