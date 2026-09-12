#!/usr/bin/env python3
"""Publish ESB wireless-contact link health on LCM, from the robot computer.

Run this next to the controller, not inside it. It reads the numbers the PRX
board prints over SEGGER RTT, one per received packet, counts missed polling
slots, and publishes the result on the same LCM multicast group the controller
uses. Anything already logging that group, logexp included, picks the data up
with no further setup.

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
from wireless_bench.gapstream import TX_INTERVAL_US, GapParser  # noqa: E402
from wireless_bench.linkstats import DEFAULT_OUTAGE_US, GapAggregator  # noqa: E402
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
    src.add_argument("--rtt-attach-retries", type=int, default=3,
                     help="attaching over SWD fails intermittently; retry each "
                          "backend this many times before giving up")
    src.add_argument("--baud", type=int, default=1000000,
                     help="baud rate for the serial source")
    src.add_argument("--replay-realtime", action="store_true",
                     help="pace a file replay instead of reading it at full speed")
    src.add_argument("--sim-loss", type=float, default=0.01,
                     help="per-packet loss probability for the simulated source")
    src.add_argument("--sim-seed", type=int, default=None)
    src.add_argument("--sim-transmitters", type=int, default=2,
                     help="how many transmitters the simulated source runs")
    src.add_argument("--sim-interval-us", type=int, default=TX_INTERVAL_US,
                     help="polling interval of each simulated transmitter")
    src.add_argument("--sim-no-pipe-ids", dest="sim_pipe_ids",
                     action="store_false",
                     help="have the simulated source omit the pipe id, to "
                          "exercise the aggregate-only path")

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
    cfg.add_argument("--tx-interval-us", type=int, default=0,
                     help="force every sensor's polling interval; 0, the "
                          "default, detects it per sensor from its own gaps")
    cfg.add_argument("--transmitters", type=int, default=0,
                     help="how many transmitters are on the air; 0 works it "
                          "out from the data, which is the default")
    cfg.add_argument("--tolerance", type=float, default=0.3,
                     help="how far a gap may sit from a whole number of slots, "
                          "as a fraction of the slot, before it is called "
                          "ambiguous")
    cfg.add_argument("--no-drain", dest="drain", action="store_false",
                     help="count the RTT backlog that drains at startup instead "
                          "of discarding it; it predates the run")
    cfg.add_argument("--coverage-warmup", type=float, default=2.0,
                     help="host seconds to skip before measuring cumulative "
                          "coverage, so the initial RTT backlog drain does not "
                          "count")
    cfg.add_argument("--outage-us", type=int, default=DEFAULT_OUTAGE_US,
                     help="gaps at least this long are also reported as "
                          "dropouts; they are still counted as missed slots")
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
        self.parser = GapParser()
        self.agg = GapAggregator(
            tx_interval_us=args.tx_interval_us,
            transmitters=args.transmitters,
            tolerance_fraction=args.tolerance,
            outage_us=args.outage_us,
            coverage_warmup_s=args.coverage_warmup,
            # A faster-than-real-time replay never settles to real time, so the
            # drain would never end. It has no backlog to drain either.
            drain_enabled=args.drain and sources.source_is_realtime(args),
        )
        self.lc = lcm.LCM(args.lcm_url)
        self.source = sources.open_source(args)
        self.raw = open(args.raw_capture, "wb") if args.raw_capture else None

        self.ctrl = None
        if args.sync_channel:
            self.ctrl = ControllerClock(args.lcm_url, args.sync_channel)

        self.pending_events = []
        self.messages_published = 0
        self.last_snapshot = None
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
                for sample in self.parser.feed(data):
                    event = self.agg.on_gap(sample, now_us)
                    if event is not None and self.args.publish_packets:
                        self.pending_events.append(event)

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

    # -- publishing -----------------------------------------------------
    def _publish(self, now_us: float) -> None:
        snap = self.agg.snapshot(now_us)
        msg = wireless_contact_stats_lcmt()

        msg.host_utime = int(time.time() * 1e6)
        msg.host_mono_utime = int(now_us)
        msg.prx_utime = self.agg.t_prx_us
        msg.prx_host_offset_us = int(round(self.agg.host_offset_us()))
        msg.prx_host_drift_ppm = self.agg.host_clock.drift_ppm
        msg.window_s = 1.0 / max(self.args.rate, 1e-3)

        msg.tx_interval_us = self.args.tx_interval_us
        msg.slot_us = snap.slot_us
        msg.transmitters = snap.transmitters
        msg.slot_locked = 1 if snap.slot_locked else 0
        msg.slot_from_pipe_ids = 1 if snap.slot_from_pipe_ids else 0

        msg.link_up = 1 if snap.link_up else 0
        msg.age_us = snap.age_us

        msg.received = snap.received
        msg.missed = snap.missed
        msg.expected = snap.expected
        msg.loss_rate = snap.loss_rate
        msg.max_burst = snap.max_burst
        msg.ambiguous_gaps = snap.ambiguous_gaps
        msg.outages = snap.outages
        msg.gap_mean_us = snap.gap_mean_us
        msg.gap_min_us = snap.gap_min_us
        msg.gap_max_us = snap.gap_max_us
        msg.gap_p99_us = snap.gap_p99_us

        msg.cum_received = snap.cum_received
        msg.cum_missed = snap.cum_missed
        msg.cum_expected = snap.cum_expected
        msg.cum_loss_rate = snap.cum_loss_rate
        msg.cum_ambiguous_gaps = snap.cum_ambiguous_gaps
        msg.cum_outages = snap.cum_outages
        msg.longest_gap_us = snap.longest_gap_us
        msg.burst_hist = list(snap.burst_hist)

        if self.source.realtime:
            msg.coverage = snap.coverage
            msg.cum_coverage = snap.cum_coverage
        else:
            # A faster-than-real-time replay has no meaningful coverage.
            msg.coverage = -1.0
            msg.cum_coverage = -1.0
        msg.host_parse_errors = self.parser.parse_errors
        msg.lines_skipped = self.parser.lines_skipped

        pipes = snap.pipes
        msg.have_pipe_ids = 1 if snap.have_pipe_ids else 0
        msg.other_pipe_received = snap.other_pipe_received
        msg.pipe_up = [1 if p.up else 0 for p in pipes]
        msg.pipe_age_us = [p.age_us for p in pipes]
        msg.pipe_received = [p.received for p in pipes]
        msg.pipe_missed = [p.missed for p in pipes]
        msg.pipe_expected = [p.expected for p in pipes]
        msg.pipe_loss_rate = [p.loss_rate for p in pipes]
        msg.pipe_max_burst = [p.max_burst for p in pipes]
        msg.pipe_ambiguous_gaps = [p.ambiguous_gaps for p in pipes]
        msg.pipe_gap_mean_us = [p.gap_mean_us for p in pipes]
        msg.pipe_gap_min_us = [p.gap_min_us for p in pipes]
        msg.pipe_gap_max_us = [p.gap_max_us for p in pipes]
        msg.pipe_gap_p99_us = [p.gap_p99_us for p in pipes]
        msg.pipe_cum_received = [p.cum_received for p in pipes]
        msg.pipe_cum_missed = [p.cum_missed for p in pipes]
        msg.pipe_cum_expected = [p.cum_expected for p in pipes]
        msg.pipe_cum_loss_rate = [p.cum_loss_rate for p in pipes]
        msg.pipe_cum_ambiguous_gaps = [p.cum_ambiguous_gaps for p in pipes]
        msg.pipe_longest_gap_us = [p.longest_gap_us for p in pipes]
        msg.pipe_open_missed = [p.open_missed for p in pipes]
        msg.pipe_cum_loss_rate_events = [p.cum_loss_rate_events for p in pipes]
        msg.pipe_cum_outages = [p.cum_outages for p in pipes]
        msg.pipe_cum_duplicates = [p.cum_duplicates for p in pipes]
        msg.pipe_rate_hz = [p.rate_hz for p in pipes]
        msg.pipe_interval_us = [p.interval_us for p in pipes]
        msg.pipe_burst_hist = [list(p.burst_hist) for p in pipes]

        msg.ctrl_last_mono_utime = self.ctrl.last_mono_us if self.ctrl else 0
        msg.ctrl_msg_count = self.ctrl.count if self.ctrl else 0

        self.lc.publish(self.args.stats_channel, msg.encode())
        self.messages_published += 1
        self.last_snapshot = snap

        if self.args.publish_packets and self.pending_events:
            self._publish_packets(now_us)

    def _publish_packets(self, now_us: float) -> None:
        batch_limit = max(1, self.args.max_packets_per_message)
        events = self.pending_events
        self.pending_events = []

        for start in range(0, len(events), batch_limit):
            chunk = events[start : start + batch_limit]
            msg = wireless_contact_packets_lcmt()
            msg.host_utime = int(time.time() * 1e6)
            msg.host_mono_utime = int(now_us)
            msg.n = len(chunk)
            msg.t_prx_us = [e.t_prx_us for e in chunk]
            msg.t_host_us = [e.t_host_us for e in chunk]
            msg.pipe = [e.pipe for e in chunk]
            msg.gap_us = [float(e.gap_us) for e in chunk]
            msg.missed_before = [min(e.missed_before, 32767) for e in chunk]
            msg.pipe_gap_us = [e.pipe_gap_us for e in chunk]
            msg.pipe_missed_before = [min(e.pipe_missed_before, 32767)
                                      for e in chunk]
            self.lc.publish(self.args.packets_channel, msg.encode())

    # -- console --------------------------------------------------------
    def _banner(self) -> None:
        print(f"[prx-bridge] source:  {self.source.describe()}")
        print(f"[prx-bridge] LCM:     {self.args.lcm_url}")
        print(f"[prx-bridge] channel: {self.args.stats_channel} at "
              f"{self.args.rate:g} Hz"
              + (f" + {self.args.packets_channel}" if self.args.publish_packets
                 else ""))
        if self.args.tx_interval_us > 0:
            print(f"[prx-bridge] polling interval: {self.args.tx_interval_us} us "
                  "per sensor, forced")
        else:
            print("[prx-bridge] polling interval: detected per sensor from "
                  "its first few hundred gaps")
        print(f"[prx-bridge] a gap longer than {self.args.outage_us} us counts "
              "as one dropout, not one loss per poll")
        if self.ctrl:
            print(f"[prx-bridge] aligning against controller channel "
                  f"'{self.args.sync_channel}'")
        print("[prx-bridge] Ctrl+C to stop.")

    def _status(self) -> None:
        elapsed = max(1e-6, time.monotonic() - self._t_start)
        agg = self.agg
        total = agg.cum_received + agg.cum_missed
        loss = 100.0 * agg.cum_missed / total if total else 0.0
        snap = self.last_snapshot

        if agg.have_pipe_ids:
            parts = []
            for i, pipe in enumerate(snap.pipes if snap else []):
                if not pipe.cum_received:
                    continue
                tag = "" if pipe.up else " SILENT"
                parts.append(f"pipe{i} @{pipe.interval_us:.0f}us "
                             f"{pipe.rate_hz:4.0f}/s "
                             f"loss {pipe.cum_loss_rate * 100:5.2f}% "
                             f"(outage-collapsed {pipe.cum_loss_rate_events * 100:5.2f}%)"
                             f"{tag}")
            per_pipe = "  ".join(parts)
            # The combined number only means anything if the feet take turns.
            line = f"[{elapsed:7.1f}s] {per_pipe}"
        else:
            line = (f"[{elapsed:7.1f}s] {agg.cum_received / elapsed:7.1f} pkt/s  "
                    f"loss {loss:6.3f}% ({agg.cum_missed} missed polls)")
        if (snap is not None and self.source.realtime
                and 0 <= snap.cum_coverage < 0.99):
            line += f"  COVERAGE {snap.cum_coverage * 100:.1f}%"
        print(line, file=sys.stderr)

    def summary(self) -> None:
        elapsed = max(1e-6, time.monotonic() - self._t_start)
        agg = self.agg
        agg.slot.finish()
        agg.finish()
        snap = self.agg.snapshot(time.monotonic() * 1e6)

        print("")
        print(f"[prx-bridge] ran for {elapsed:.1f} s, "
              f"{self.messages_published} stats messages published")
        print(f"[prx-bridge] read {self.bytes_read / 1024.0:.1f} kB, "
              f"{self.parser.lines_total} numeric lines, "
              f"{self.parser.lines_skipped} skipped, "
              f"{self.parser.parse_errors} malformed")

        if not agg.cum_received:
            self._diagnose()
            return

        pipes = [p for p in snap.pipes if p.cum_received]
        if not pipes and not snap.have_pipe_ids:
            print(f"  one stream, no pipe ids: received {snap.cum_received}, "
                  f"missed {snap.cum_missed} polls "
                  f"({snap.cum_loss_rate * 100:.4f}%)")
        else:
            how = "forced" if self.args.tx_interval_us > 0 else "detected"
            print("  polling interval: "
                  + ", ".join(f"pipe {i} {p.interval_us:.0f} us"
                              for i, p in enumerate(snap.pipes) if p.interval_us)
                  + f" ({how})")
            print("")
            print(f"  {'':7}{'received':>10}{'rate':>8}{'loss':>9}"
                  f"{'loss, outage':>14}{'outages':>9}{'dupes':>8}{'worst gap':>13}")
            print(f"  {'':7}{'':>10}{'pkt/s':>8}{'':>9}{'= 1 event':>14}"
                  f"{'':>9}{'':>8}{'':>13}")
            for idx, pipe in enumerate(snap.pipes):
                if not pipe.cum_received:
                    continue
                mark = "" if pipe.up else "  SILENT"
                print(f"  pipe {idx}{pipe.cum_received:>10}{pipe.rate_hz:>8.0f}"
                      f"{pipe.cum_loss_rate * 100:>8.2f}%"
                      f"{pipe.cum_loss_rate_events * 100:>13.2f}%"
                      f"{pipe.cum_outages:>9}{pipe.cum_duplicates:>8}"
                      f"{pipe.longest_gap_us / 1000.0:>10.1f} ms{mark}")
                print(f"  {'':7}loss runs 1/2/3/4/5/6/7/8+: "
                      + "/".join(str(v) for v in pipe.burst_hist))
            if snap.other_pipe_received:
                print(f"  {snap.other_pipe_received} packets on a pipe above 1")
        print("")
        print(f"  loss counts every poll inside a gap. loss-outage counts a gap"
              f" longer than {self.args.outage_us} us as one dropout instead,"
              f" so a single long break does not swamp the number.")
        print(f"  dupes are gaps shorter than one poll: the same packet"
              f" delivered twice, which no sensor can produce on its own.")

        if self.source.realtime and 0 <= snap.cum_coverage < 0.99:
            print("")
            print("  Coverage below 100% means the receiver is printing lines "
                  "the host never sees, because the RTT buffer is overflowing. "
                  "The loss rate above is measured over only the part of the "
                  "run that got through. Raise CONFIG_SEGGER_RTT_BUFFER_SIZE_UP "
                  "in the receiver's prj.conf.")
        if snap.cum_ambiguous_gaps > snap.cum_received * 0.02:
            print("")
            print("  Many gaps are not near a whole number of slots. Either "
                  "the polling interval is not what --tx-interval-us says, or "
                  "the number of transmitters changed during the run.")

    def _diagnose(self) -> None:
        print("")
        if self.parser.lines_total == 0:
            print("  Nothing arrived at all. Check the J-Link connection and "
                  "that the receiver is running and printing.")
        else:
            print(f"  {self.parser.lines_total} lines arrived but none parsed "
                  "as a gap. The receiver should print \"<pipe> <gap>\" per "
                  "received packet. Run with --raw-capture and look at the "
                  "file to see what it is actually sending.")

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
