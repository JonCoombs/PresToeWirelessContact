#!/usr/bin/env python3
"""Analyze a logexp LCM log: wireless link health against controller motion.

Both streams are recorded by the same lcm-logger, so every event already
carries a timestamp from one clock. This script puts the radio data on that
axis at microsecond resolution rather than at the resolution of the logger:
each stats message carries the robot's monotonic clock, the logger stamps its
arrival, and the difference is a transport delay that is never negative. The
lower envelope of that difference is the true offset between the two clocks, so
every packet can be placed on the log timeline exactly.

Loss is counted in missed polling slots. See wireless_contact_stats_lcmt.lcm
for what a slot is and why the counts are for the link rather than per foot.

    ./analyze_wireless_log.py experiment_12/experiment_12.log

Writes a summary to the terminal, a PDF beside the log, and optionally a CSV of
every packet.
"""

from __future__ import annotations

import argparse
import glob
import os
import struct
import subprocess
import sys
import tempfile
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "lcm_py"))

import lcm  # noqa: E402

from wireless_bench.clocksync import MinEnvelopeClock  # noqa: E402
from wireless_contact_packets_lcmt import wireless_contact_packets_lcmt  # noqa: E402
from wireless_contact_stats_lcmt import wireless_contact_stats_lcmt  # noqa: E402

# Slot 1 of the reference palette carries the link. Slot 2 joins it only when
# the firmware prints pipe ids and a real per-foot split exists. The controller
# trace is context rather than a peer series, so it wears a muted ink.
LINK_COLOR = "#2a78d6"
PIPE_COLORS = ["#2a78d6", "#eb6834"]
INK_PRIMARY = "#0b0b0b"
INK_SECONDARY = "#52514e"
INK_MUTED = "#8a8985"
GRID = "#e6e5e1"
# Scenario bands sit behind the data, so they are tints of the surface rather
# than palette hues: they mark where a window is without competing with the marks.
BAND_COLORS = ["#f2f1ec", "#e9e8e1"]
SURFACE = "#fcfcfb"

# Scenario ids published by the WirelessExpMode control mode. Zero means the
# robot is idle, moving between postures, or finished, so those stretches are not
# part of any measurement.
SCENARIO_NAMES = {
    1: "CrouchPassive",
    2: "StraightPassive",
    3: "CrouchHold",
    4: "CycleSlow",
    5: "CycleFast",
}


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", help="LCM log written by logexp")
    p.add_argument("-o", "--output", default=None,
                   help="PDF path (default: <log>_wireless.pdf)")
    p.add_argument("--csv", default=None,
                   help="also write every packet to this CSV")
    p.add_argument("--stats-channel", default="wireless_contact_stats")
    p.add_argument("--packets-channel", default="wireless_contact_packets")
    p.add_argument("--tx-interval-us", type=int, default=0,
                   help="force every sensor's polling interval; 0, the default, "
                        "detects it per sensor from its own gaps")
    p.add_argument("--outage-us", type=int, default=10000,
                   help="a gap at least this long counts as one dropout rather "
                        "than one loss per poll inside it")
    p.add_argument("--scenario-channel", default="WIRELESS_EXP_SCENARIO",
                   help="channel the WirelessExpMode control mode publishes the "
                        "live scenario id on; empty to skip the per-scenario "
                        "breakdown")
    p.add_argument("--controller-channel", default="prestoebiped_state",
                   help="controller channel to plot alongside; empty to skip")
    p.add_argument("--controller-field", default="jpos",
                   help="array field of the controller message to plot")
    p.add_argument("--controller-traces", type=int, default=4,
                   help="how many elements of that field to draw")
    p.add_argument("--daros-core", default=None,
                   help="DARoS-Core checkout used to find the controller LCM "
                        "type (default: $DAROS_CORE or $DAROS_CORE_PATH). It is "
                        "only read, never modified.")
    p.add_argument("--coverage-warmup", type=float, default=2.5,
                   help="seconds of coverage to leave off the plot, covering "
                        "the bridge's own warmup and the RTT backlog drain")
    p.add_argument("--loss-window", type=float, default=1.0,
                   help="averaging window for the loss-rate trace, in seconds")
    p.add_argument("--show", action="store_true", help="open the figure")
    return p


# ---------------------------------------------------------------------------
def load_controller_type(daros_core, type_name):
    """Generate and import the controller's LCM binding, read-only.

    The type lives in DARoS-Core. Nothing is written there: lcm-gen emits the
    Python binding into a temporary directory that is discarded on exit.
    """
    if not daros_core:
        return None, "no DARoS-Core path given"
    matches = glob.glob(os.path.join(daros_core, "Systems", "*", "LCM-Types",
                                     f"{type_name}.lcm"))
    if not matches:
        return None, f"{type_name}.lcm not found under {daros_core}"

    tmpdir = tempfile.mkdtemp(prefix="wireless_lcm_")
    try:
        subprocess.run(["lcm-gen", "-p", "--ppath", tmpdir, matches[0]],
                       check=True, capture_output=True)
    except (OSError, subprocess.CalledProcessError) as exc:
        return None, f"lcm-gen failed: {exc}"

    sys.path.insert(0, tmpdir)
    try:
        module = __import__(type_name)
        return getattr(module, type_name), None
    except (ImportError, AttributeError) as exc:
        return None, f"could not import the generated binding: {exc}"


def read_log(args):
    """Pull every channel of interest out of the log in one pass."""
    stats, packets, controller, scenarios = [], [], [], []
    other = defaultdict(int)
    stale_stats, stale_packets = [0], [0]

    ctrl_type = None
    ctrl_note = None
    if args.controller_channel:
        daros = (args.daros_core or os.environ.get("DAROS_CORE")
                 or os.environ.get("DAROS_CORE_PATH"))
        ctrl_type, ctrl_note = load_controller_type(
            daros, f"{args.controller_channel}_lcmt")

    for event in lcm.EventLog(args.log, "r"):
        if event.channel == args.stats_channel:
            # A log written before the message layout changed still holds the
            # printed gaps in the packets channel, which is everything the
            # numbers are computed from. Losing the stats message costs context,
            # not the result, so it is not fatal.
            try:
                stats.append((event.timestamp,
                              wireless_contact_stats_lcmt.decode(event.data)))
            except ValueError:
                stale_stats[0] += 1
        elif event.channel == args.packets_channel:
            try:
                packets.append((event.timestamp,
                                wireless_contact_packets_lcmt.decode(event.data)))
            except ValueError:
                stale_packets[0] += 1
        elif args.scenario_channel and event.channel == args.scenario_channel:
            value = decode_scenario(event.data)
            if value is not None:
                scenarios.append((event.timestamp, value))
        elif event.channel == args.controller_channel:
            decoded = None
            if ctrl_type is not None:
                try:
                    decoded = ctrl_type.decode(event.data)
                except ValueError:
                    ctrl_type = None
                    ctrl_note = "controller message did not match the type"
            controller.append((event.timestamp, decoded))
        else:
            other[event.channel] += 1

    if stale_stats[0] or stale_packets[0]:
        print(f"note: {stale_stats[0]} stats and {stale_packets[0]} packet "
              "messages in this log predate the current message layout. "
              "Everything below is recomputed from the printed gaps.")
    return stats, packets, controller, scenarios, other, ctrl_note


def decode_scenario(data):
    """Decode a mode_cmd_lcmt without needing its generated binding.

    LCM lays the message out as an 8-byte big-endian fingerprint followed by the
    fields, and this one is a single int32. Decoding it here keeps the
    per-scenario breakdown working on a machine that has no DARoS-Core checkout.
    """
    if len(data) != 12:
        return None
    try:
        return struct.unpack(">qi", data)[1]
    except struct.error:
        return None


def scenario_windows(scenarios, t0):
    """Turn the scenario samples into the windows that were actually measured.

    The mode publishes the live id at 20 Hz and again the instant it changes, so
    a window is a run of consecutive samples carrying the same non-zero id. Zero
    is published while the robot is idle, moving between postures, or finished,
    and those stretches belong to no scenario.
    """
    windows = []
    current = None
    for ts, value in scenarios:
        t = (ts / 1e6) - t0
        if current is not None and value == current["id"]:
            current["end"] = t
            continue
        if current is not None:
            windows.append(current)
            current = None
        if value != 0:
            current = {"id": value, "start": t, "end": t}
    if current is not None:
        windows.append(current)

    # Number repeats so a sequence that runs a scenario twice stays readable.
    seen = defaultdict(int)
    for w in windows:
        seen[w["id"]] += 1
    counted = defaultdict(int)
    for w in windows:
        counted[w["id"]] += 1
        base = SCENARIO_NAMES.get(w["id"], f"scenario {w['id']}")
        w["name"] = (f"{base} #{counted[w['id']]}" if seen[w["id"]] > 1 else base)
    return windows


def build_time_map(stats):
    """Map the robot's monotonic clock onto the logger's clock.

    The logger stamps a message after the robot published it, so the difference
    is an offset plus a one-sided delay; the lower envelope of that difference
    is the offset itself.
    """
    clock = MinEnvelopeClock(bucket_s=0.5, window_s=1e9)
    for log_ts, msg in stats:
        if msg.host_mono_utime:
            clock.add(msg.host_mono_utime, log_ts - msg.host_mono_utime)
    clock.update()
    return clock


# ---------------------------------------------------------------------------
def scenario_breakdown(windows, per_packet):
    """Loss and timing for each measured window, from the per-packet stream.

    The cumulative counters in the stats message span the whole run, so they
    cannot answer "what was the loss during CycleFast". These are recomputed from
    the packets that fall inside each window.
    """
    rows = []
    times = per_packet["t"]
    for w in windows:
        received = missed = 0
        gaps = []
        for i, t in enumerate(times):
            if t < w["start"] or t > w["end"]:
                continue
            received += 1
            missed += per_packet["missed"][i]
            g = per_packet["pipe_gap_us"][i] or per_packet["gap_us"][i]
            if g > 0:
                gaps.append(g)
        expected = received + missed
        rows.append({
            "name": w["name"],
            "id": w["id"],
            "start": w["start"],
            "duration": w["end"] - w["start"],
            "received": received,
            "missed": missed,
            "loss": (missed / expected) if expected else 0.0,
            "worst_gap": max(gaps) if gaps else 0.0,
        })
    return rows


def print_scenario_breakdown(rows):
    if not rows:
        return
    print("")
    print("Per scenario")
    print(f"  {'':18}{'start':>8}{'length':>9}{'received':>11}{'missed':>9}"
          f"{'loss':>10}{'worst gap':>12}")
    for r in rows:
        print(f"  {r['name']:<18}{r['start']:>7.1f}s{r['duration']:>8.1f}s"
              f"{r['received']:>11}{r['missed']:>9}{r['loss'] * 100:>9.4f}%"
              f"{r['worst_gap']:>9.0f} us")

    measured = [r for r in rows if r["received"]]
    if len(measured) >= 2:
        best = min(measured, key=lambda r: r["loss"])
        worst = max(measured, key=lambda r: r["loss"])
        if worst["loss"] > 0:
            print("")
            print(f"  Worst was {worst['name']} at {worst['loss'] * 100:.4f}%, "
                  f"best was {best['name']} at {best['loss'] * 100:.4f}%.")
    empty = [r["name"] for r in rows if not r["received"]]
    if empty:
        print("")
        print("  No packets at all during: " + ", ".join(empty)
              + ". Either the bridge was not running then, or the link was down.")


def recompute_from_gaps(packets, args):
    """Per-sensor statistics from the printed gaps alone.

    Deliberately not read out of the stats message: the printed number is the
    measurement, and recomputing here keeps the analysis working on logs whose
    stats layout has since changed.
    """
    from wireless_bench.gapstream import GapSample
    from wireless_bench.linkstats import GapAggregator

    agg = GapAggregator(tx_interval_us=args.tx_interval_us,
                        outage_us=args.outage_us)
    host = 0.0
    for _, msg in packets:
        for i in range(msg.n):
            host += msg.gap_us[i]
            agg.on_gap(GapSample(int(msg.gap_us[i]), msg.pipe[i]), host)
    agg.finish()
    return agg.snapshot(host)


def apply_intervals(per_packet, intervals):
    """Recount missed polls per packet against each sensor's own interval.

    The per-packet stream carries the bridge's count, made with whatever
    interval the bridge assumed when it ran. Recounting here from the printed
    gap keeps the scenario table and the plots consistent with the sensor
    table, including for logs recorded before the polling rate changed.
    """
    if not intervals:
        return
    seen = set()
    for i, pipe in enumerate(per_packet["pipe"]):
        interval = intervals.get(pipe)
        if interval is None:
            continue
        if pipe not in seen:            # a sensor's first line has no predecessor
            seen.add(pipe)
            per_packet["missed"][i] = per_packet["pipe_missed"][i] = 0
            continue
        n = max(0, int(per_packet["gap_us"][i] / interval + 0.5) - 1)
        per_packet["missed"][i] = per_packet["pipe_missed"][i] = n


def print_sensor_table(snap, args):
    rows = [(i, p) for i, p in enumerate(snap.pipes) if p.cum_received]
    if not rows and not snap.have_pipe_ids:
        print(f"  single stream: received {snap.cum_received}, "
              f"missed {snap.cum_missed} polls "
              f"({snap.cum_loss_rate * 100:.2f}%)")
        return
    print(f"  {'':7}{'interval':>10}{'received':>10}{'rate':>8}{'loss':>9}"
          f"{'loss, outage':>14}{'outages':>9}{'dupes':>8}{'worst gap':>13}")
    print(f"  {'':7}{'us':>10}{'':>10}{'pkt/s':>8}{'':>9}{'= 1 event':>14}"
          f"{'':>9}{'':>8}{'':>13}")
    for i, p in rows:
        print(f"  pipe {i}{p.interval_us:>10.0f}{p.cum_received:>10}{p.rate_hz:>8.0f}"
              f"{p.cum_loss_rate * 100:>8.2f}%"
              f"{p.cum_loss_rate_events * 100:>13.2f}%"
              f"{p.cum_outages:>9}{p.cum_duplicates:>8}"
              f"{p.longest_gap_us / 1000.0:>10.1f} ms")
        print(f"  {'':7}loss runs 1/2/3/4/5/6/7/8+: "
              + "/".join(str(v) for v in p.burst_hist))


def summarize(stats, per_packet, controller, scenario_rows, other, ctrl_note, args):
    if not stats:
        print(f"No '{args.stats_channel}' messages in {args.log}.")
        print("Was prx_lcm_bridge.py running on the robot during the log?")
        if other:
            top = sorted(other.items(), key=lambda kv: -kv[1])[:8]
            print("Channels present: "
                  + ", ".join(f"{c} ({n})" for c, n in top))
        return False

    last = stats[-1][1]
    span_s = (stats[-1][0] - stats[0][0]) / 1e6

    print(f"Log:      {args.log}")
    print(f"Duration: {span_s:.1f} s of wireless data, "
          f"{len(stats)} stats messages")
    if controller:
        ctrl_span = (controller[-1][0] - controller[0][0]) / 1e6
        rate = len(controller) / ctrl_span if ctrl_span > 0 else 0.0
        print(f"Controller '{args.controller_channel}': {len(controller)} "
              f"messages over {ctrl_span:.1f} s ({rate:.0f} Hz)")
    else:
        print(f"Controller '{args.controller_channel}': no messages in the log")
    if ctrl_note:
        print(f"  (controller trace not decoded: {ctrl_note})")

    print("")
    intervals = getattr(args, "pipe_intervals", {})
    if intervals:
        how = "forced" if args.tx_interval_us > 0 else "detected from the gaps"
        print("Polling interval: "
              + ", ".join(f"pipe {p} {iv:.0f} us" for p, iv in sorted(intervals.items()))
              + f" ({how})")
    else:
        print(f"Polling interval: {last.tx_interval_us} us per sensor")
    print(f"Sensors seen:     {last.transmitters}")

    if last.have_pipe_ids:
        # The per-sensor table is printed above, recomputed from the printed
        # gaps. It is deliberately NOT read out of the stats message: a bridge
        # running older accounting wrote counts into that message which imply
        # 4811 packets/s from a sensor that polls at 2000/s, and believing it
        # turned a 0.15% link into a reported 28%.
        pass
    else:
        print("")
        print("  No pipe ids in this log, so loss cannot be split per foot.")

    print("")
    print(f"  stream coverage "
          + (f"{last.cum_coverage * 100:.2f} %" if last.cum_coverage >= 0
             else "not measurable"))
    print("  There is deliberately no link-wide loss number: the receiver keeps "
          "a last_time per pipe, so a printed gap belongs to one sensor and the "
          "combined arrival order is not recoverable from it.")

    if 0 <= last.cum_coverage < 0.99:
        print("")
        print("Coverage below 100%: the receiver printed lines the host never "
              "saw, because its RTT buffer overflowed. The loss rate above is "
              "measured over only the part of the run that got through. Raise "
              "CONFIG_SEGGER_RTT_BUFFER_SIZE_UP in the receiver's prj.conf.")
    if last.cum_ambiguous_gaps > max(1, last.cum_expected) * 0.02:
        print("")
        print("Many gaps are not near a whole number of slots. Either the "
              "polling interval is not what it is assumed to be, or the number "
              "of transmitters changed during the run.")
    if last.slot_changes:
        print("")
        print(f"A transmitter came up after the slot was fixed "
              f"({last.slot_changes} time(s)), so the link-wide counts cover "
              f"only the period after the last change. The per-foot counts and "
              f"the per-scenario table are unaffected.")
    if not last.slot_locked:
        print("")
        print("The slot was never established: too few gaps in this log.")

    print_scenario_breakdown(scenario_rows)
    _print_distribution(per_packet)
    return True


def _quantiles(values, fractions=(0.5, 0.99, 0.999)):
    ordered = sorted(values)
    if not ordered:
        return None
    picks = [ordered[min(len(ordered) - 1, int(f * (len(ordered) - 1)))]
             for f in fractions]
    return [ordered[0]] + picks + [ordered[-1]]


def _print_distribution(per_packet):
    """Gap distributions over the whole run, rather than one window."""
    columns = ["min", "p50", "p99", "p99.9", "max"]

    by_pipe = {}
    for i, pipe in enumerate(per_packet["pipe"]):
        value = per_packet["pipe_gap_us"][i]
        if pipe >= 0 and value > 0:
            by_pipe.setdefault(pipe, []).append(value)

    if by_pipe:
        print("")
        print(f"{'per-foot gap (us)':24}" + "".join(f"{c:>10}" for c in columns))
        for pipe in sorted(by_pipe):
            row = _quantiles(by_pipe[pipe])
            print(f"  pipe {pipe:<17}" + "".join(f"{v:>10.1f}" for v in row))

    gaps = [g for g in per_packet["gap_us"] if g > 0]
    if gaps:
        row = _quantiles(gaps)
        print("")
        print(f"{'link gap (us)':24}" + "".join(f"{c:>10}" for c in columns))
        print(f"{'':24}" + "".join(f"{v:>10.1f}" for v in row))


def gather_packets(packets, time_map):
    """Flatten the packet batches onto the log timeline."""
    out = {"t": [], "gap_us": [], "missed": [], "pipe": [],
           "pipe_gap_us": [], "pipe_missed": []}
    for _, msg in packets:
        for i in range(msg.n):
            t_host = msg.t_host_us[i]
            out["t"].append((t_host + time_map.offset_at(t_host)) / 1e6)
            out["gap_us"].append(msg.gap_us[i])
            out["missed"].append(msg.missed_before[i])
            out["pipe"].append(msg.pipe[i])
            out["pipe_gap_us"].append(msg.pipe_gap_us[i])
            out["pipe_missed"].append(msg.pipe_missed_before[i])
    return out


def write_csv(path, per_packet):
    import csv

    with open(path, "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["log_time_s", "pipe", "pipe_gap_us",
                         "pipe_missed_before", "link_gap_us",
                         "link_missed_before"])
        for i in range(len(per_packet["t"])):
            writer.writerow([per_packet["t"][i], per_packet["pipe"][i],
                             per_packet["pipe_gap_us"][i],
                             per_packet["pipe_missed"][i],
                             per_packet["gap_us"][i],
                             per_packet["missed"][i]])
    print(f"\nWrote {len(per_packet['t'])} packets to {path}")


# ---------------------------------------------------------------------------
# One hue carries the link. The controller trace is context, not a peer series,
# so it wears a muted ink. The second hue only appears if the firmware prints
# pipe ids, giving a real per-foot split.
def make_figure(stats, per_packet, controller, windows, scenario_rows,
                args, ctrl_note):
    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = stats[0][0] / 1e6
    stats_t = [(ts / 1e6) - t0 for ts, _ in stats]
    per_packet = dict(per_packet)
    per_packet["t"] = [t - t0 for t in per_packet["t"]]

    fig, axes = plt.subplots(3, 2, figsize=(15, 10.5), facecolor=SURFACE)
    fig.suptitle("Wireless contact link against controller motion",
                 color=INK_PRIMARY, fontsize=14, x=0.01, ha="left")

    for ax in axes.flat:
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(GRID)
        ax.tick_params(colors=INK_SECONDARY, labelsize=9)

    _panel_controller(axes[0][0], controller, t0, args, ctrl_note)
    _panel_loss_rate(axes[0][1], stats_t, stats, args.loss_window)
    _panel_missed_events(axes[1][0], per_packet)
    last = stats[-1][1]
    detected = list(getattr(args, "pipe_intervals", {}).values())
    ref_interval = detected[0] if detected else (last.tx_interval_us or 500)
    if scenario_rows:
        # With the experiment mode driving the run, loss by scenario is the
        # result; the raw gap scatter is already covered by the two panels below.
        _panel_scenario_loss(axes[1][1], scenario_rows)
    else:
        _panel_gaps(axes[1][1], per_packet, last.slot_us, ref_interval)
    _panel_gap_hist(axes[2][0], per_packet, last.slot_us, ref_interval)
    _panel_coverage(axes[2][1], stats_t, stats, args.coverage_warmup)

    # Mark the measured windows on every panel that shares the time axis, so a
    # feature in the loss trace can be read against the scenario that produced it.
    _shade_scenarios(axes[0][1], windows, label=True)
    for ax in (axes[0][0], axes[1][0]):
        _shade_scenarios(ax, windows)

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    out = args.output or os.path.splitext(args.log)[0] + "_wireless.pdf"
    fig.savefig(out, facecolor=SURFACE)
    print(f"\nWrote {out}")
    if args.show:
        plt.show()
    return out


def _shade_scenarios(ax, windows, label=False):
    if not windows:
        return
    for i, w in enumerate(windows):
        ax.axvspan(w["start"], w["end"], color=BAND_COLORS[i % len(BAND_COLORS)],
                   zorder=0, linewidth=0)
    if not label:
        return
    # Only one panel carries the names. The bands line up across the column, so
    # labelling every panel would just collide with each one's legend.
    span = ax.get_xlim()[1] - ax.get_xlim()[0] or 1.0
    for w in windows:
        if (w["end"] - w["start"]) / span < 0.06:
            continue
        ax.annotate(w["name"], xy=((w["start"] + w["end"]) / 2.0, 1.0),
                    xycoords=("data", "axes fraction"), xytext=(0, -4),
                    textcoords="offset points", ha="center", va="bottom",
                    color=INK_MUTED, fontsize=7.5, zorder=5, clip_on=False)


def _panel_scenario_loss(ax, rows):
    ax.set_title("Loss rate by scenario", color=INK_PRIMARY, fontsize=11,
                 loc="left")
    ax.set_ylabel("missed polls (%)", color=INK_SECONDARY, fontsize=9)

    measured = [r for r in rows if r["received"]]
    if not measured:
        ax.text(0.5, 0.5, "no packets inside any scenario window",
                transform=ax.transAxes, ha="center", color=INK_MUTED)
        return

    names = [r["name"] for r in measured]
    values = [r["loss"] * 100 for r in measured]
    positions = list(range(len(measured)))
    ax.bar(positions, values, color=LINK_COLOR, width=0.62, linewidth=0)
    ax.set_xticks(positions)
    ax.set_xticklabels(names, rotation=20, ha="right", fontsize=8)
    ax.set_ylim(0, max(values) * 1.25 if max(values) > 0 else 1.0)

    # One value per bar, which is the whole point of the panel.
    for x, v in zip(positions, values):
        ax.annotate(f"{v:.3f}%", xy=(x, v), xytext=(0, 3),
                    textcoords="offset points", ha="center",
                    color=INK_SECONDARY, fontsize=8)


def _panel_controller(ax, controller, t0, args, ctrl_note):
    ax.set_title("Controller motion", color=INK_PRIMARY, fontsize=11, loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)

    if not controller:
        ax.text(0.5, 0.5, f"no '{args.controller_channel}' in this log",
                transform=ax.transAxes, ha="center", color=INK_MUTED)
        return

    times = [(ts / 1e6) - t0 for ts, _ in controller]
    decoded = [msg for _, msg in controller if msg is not None]
    if not decoded or not hasattr(decoded[0], args.controller_field):
        ax.plot(times, range(len(times)), color=INK_MUTED, linewidth=1.5)
        ax.set_ylabel("controller messages", color=INK_SECONDARY, fontsize=9)
        note = ctrl_note or f"no field '{args.controller_field}'"
        ax.text(0.02, 0.92, note, transform=ax.transAxes, color=INK_MUTED,
                fontsize=8)
        return

    field = [getattr(msg, args.controller_field) for msg in decoded]
    n_elements = len(field[0])
    spread = [max(row[j] for row in field) - min(row[j] for row in field)
              for j in range(n_elements)]
    picks = sorted(range(n_elements), key=lambda j: -spread[j])
    picks = picks[: max(1, args.controller_traces)]

    for j in picks:
        ax.plot(times, [row[j] for row in field], color=INK_MUTED,
                linewidth=1.2, alpha=0.9)
    ax.set_ylabel(f"{args.controller_field} (rad)", color=INK_SECONDARY,
                  fontsize=9)
    ax.set_title(f"Controller motion, {len(picks)} most active of "
                 f"{n_elements} joints", color=INK_PRIMARY, fontsize=11,
                 loc="left")


# Below this many slots a windowed rate is quantization, not measurement.
_MIN_SLOTS_FOR_RATE = 200


def _rolling_loss(stats_t, stats, window_s, pipe=None):
    """Loss rate over a sliding window, from the cumulative counters."""
    if pipe is None:
        received = [msg.cum_received for _, msg in stats]
        missed = [msg.cum_missed for _, msg in stats]
    else:
        received = [msg.pipe_cum_received[pipe] for _, msg in stats]
        missed = [msg.pipe_cum_missed[pipe] for _, msg in stats]
    out = []
    start = 0
    for i, t in enumerate(stats_t):
        while stats_t[start] < t - window_s and start < i:
            start += 1
        d_missed = missed[i] - missed[start]
        d_expected = d_missed + (received[i] - received[start])
        out.append(100.0 * d_missed / d_expected
                   if d_expected >= _MIN_SLOTS_FOR_RATE else float("nan"))
    return out


def _panel_loss_rate(ax, stats_t, stats, window_s):
    ax.set_title(f"Loss rate, {window_s:g} s sliding window", color=INK_PRIMARY,
                 fontsize=11, loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)
    ax.set_ylabel("missed polls (%)", color=INK_SECONDARY, fontsize=9)

    last = stats[-1][1]
    if last.have_pipe_ids:
        for pipe in _active_pipes(last):
            ax.plot(stats_t, _rolling_loss(stats_t, stats, window_s, pipe),
                    color=PIPE_COLORS[pipe], linewidth=1.6,
                    label=f"pipe {pipe}")
        ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
                  loc="upper left")
    else:
        ax.plot(stats_t, _rolling_loss(stats_t, stats, window_s),
                color=LINK_COLOR, linewidth=1.6)
    ax.set_ylim(bottom=0)


def _active_pipes(last):
    return [p for p in range(2) if last.pipe_cum_received[p] > 0]


def _panel_missed_events(ax, per_packet):
    ax.set_title("Every loss event", color=INK_PRIMARY, fontsize=11, loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)
    ax.set_ylabel("consecutive slots missed", color=INK_SECONDARY, fontsize=9)

    from matplotlib.ticker import MaxNLocator

    have_pipes = any(p >= 0 for p in per_packet["pipe"])
    plotted = False
    if have_pipes:
        for pipe in sorted({p for p in per_packet["pipe"] if p >= 0}):
            xs = [t for t, p, m in zip(per_packet["t"], per_packet["pipe"],
                                       per_packet["pipe_missed"])
                  if p == pipe and m > 0]
            ys = [m for p, m in zip(per_packet["pipe"],
                                    per_packet["pipe_missed"])
                  if p == pipe and m > 0]
            if xs:
                plotted = True
            ax.scatter(xs, ys, s=18, color=PIPE_COLORS[pipe], alpha=0.75,
                       linewidths=0, label=f"pipe {pipe}")
        ax.set_ylabel("consecutive polls missed", color=INK_SECONDARY,
                      fontsize=9)
    else:
        xs = [t for t, m in zip(per_packet["t"], per_packet["missed"]) if m > 0]
        ys = [m for m in per_packet["missed"] if m > 0]
        plotted = bool(xs)
        ax.scatter(xs, ys, s=18, color=LINK_COLOR, alpha=0.75, linewidths=0)

    if not plotted:
        ax.text(0.5, 0.5, "no polls missed", transform=ax.transAxes,
                ha="center", color=INK_MUTED)
        return
    highest = max(max(per_packet["pipe_missed"] or [0]),
                  max(per_packet["missed"] or [0]))
    if highest <= 8:
        ax.set_yticks(list(range(1, int(highest) + 1)))
    else:
        ax.yaxis.set_major_locator(MaxNLocator(integer=True))
    ax.set_ylim(0.5, highest + 0.5)
    if have_pipes:
        ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
                  loc="upper left")


def _panel_gaps(ax, per_packet, slot_us, interval_us):
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)

    if not per_packet["t"]:
        ax.set_title("Receive gap per packet", color=INK_PRIMARY, fontsize=11,
                     loc="left")
        ax.text(0.5, 0.5, "no per-packet data in this log",
                transform=ax.transAxes, ha="center", color=INK_MUTED)
        return

    series, reference, title, ylabel = _gap_series(per_packet, slot_us,
                                                   interval_us)
    ax.set_title(title, color=INK_PRIMARY, fontsize=11, loc="left")
    ax.set_ylabel(ylabel, color=INK_SECONDARY, fontsize=9)

    highest = 0.0
    for label, colour, xs, ys in series:
        ax.scatter(xs, ys, s=2, color=colour, alpha=0.35, linewidths=0,
                   label=label)
        highest = max(highest, max(ys) if ys else 0.0)
    ax.axhline(reference, color=INK_MUTED, linewidth=1.0, linestyle="--")
    ax.annotate(f"{reference:g} us nominal", xy=(0.02, reference),
                xycoords=("axes fraction", "data"), xytext=(0, 4),
                textcoords="offset points", color=INK_MUTED, fontsize=8)
    ax.set_ylim(0, min(highest * 1.05, reference * 5))
    if len(series) > 1:
        legend = ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
                           loc="upper left", markerscale=4)
        handles = getattr(legend, "legend_handles", None) or legend.legendHandles
        for handle in handles:
            handle.set_alpha(1.0)


def _gap_series(per_packet, slot_us, interval_us):
    """Per-foot gaps when the pipes are known, the link gap otherwise."""
    pipes = sorted({p for p in per_packet["pipe"] if p >= 0})
    if pipes:
        series = []
        for pipe in pipes:
            xs, ys = [], []
            for t, p, g in zip(per_packet["t"], per_packet["pipe"],
                               per_packet["pipe_gap_us"]):
                if p == pipe and g > 0:
                    xs.append(t)
                    ys.append(g)
            series.append((f"pipe {pipe}", PIPE_COLORS[pipe], xs, ys))
        return (series, float(interval_us), "Gap between a foot's own packets",
                "gap since that foot's previous packet (us)")

    return ([("link", LINK_COLOR, per_packet["t"], per_packet["gap_us"])],
            float(slot_us), "Receive gap per packet",
            "gap since previous packet (us)")


def _panel_gap_hist(ax, per_packet, slot_us, interval_us):
    ax.set_ylabel("packets", color=INK_SECONDARY, fontsize=9)
    ax.set_yscale("log")

    if not per_packet["t"]:
        ax.set_title("Gap distribution", color=INK_PRIMARY, fontsize=11,
                     loc="left")
        ax.text(0.5, 0.5, "no packets", transform=ax.transAxes, ha="center",
                color=INK_MUTED)
        return

    series, reference, title, xlabel = _gap_series(per_packet, slot_us,
                                                   interval_us)
    ax.set_title(f"{title}, distribution", color=INK_PRIMARY, fontsize=11,
                 loc="left")
    ax.set_xlabel(xlabel, color=INK_SECONDARY, fontsize=9)

    upper = reference * 5
    step = reference / 10.0
    bins = [i * step for i in range(int(upper / step) + 2)]
    for label, colour, _, ys in series:
        if ys:
            ax.hist(ys, bins=bins, color=colour, linewidth=1.4,
                    histtype="step", label=label)
    if len(series) > 1:
        ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
                  loc="upper right")


def _panel_coverage(ax, stats_t, stats, warmup_s):
    ax.set_title("Stream coverage", color=INK_PRIMARY, fontsize=11, loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)
    ax.set_ylabel("observed gaps / elapsed time", color=INK_SECONDARY,
                  fontsize=9)

    # Coverage means nothing until enough time has elapsed, and a log recorded
    # before the bridge masked its own warmup carries a leading zero. Leaving the
    # opening seconds off covers both rather than drawing a spike from zero.
    series = [msg.cum_coverage if (t >= warmup_s and msg.cum_coverage >= 0)
              else float("nan")
              for t, (_, msg) in zip(stats_t, stats)]
    ax.plot(stats_t, series, color=LINK_COLOR, linewidth=1.6)
    ax.axhline(1.0, color=INK_MUTED, linewidth=1.0, linestyle="--")
    settled = [v for v in series if v == v]
    if not settled:
        ax.text(0.5, 0.5, "coverage not recorded in this log",
                transform=ax.transAxes, ha="center", color=INK_MUTED)
    low = min(settled) if settled else 0.0
    ax.set_ylim(min(0.9, low * 0.98), 1.05)
    ax.annotate("1.0 means every line reached the host", xy=(0.02, 1.0),
                xycoords=("axes fraction", "data"), xytext=(0, -12),
                textcoords="offset points", color=INK_MUTED, fontsize=8)


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if not os.path.exists(args.log):
        print(f"No such log: {args.log}", file=sys.stderr)
        return 1

    stats, packets, controller, scenarios, other, ctrl_note = read_log(args)
    if packets:
        print("")
        print(f"Per sensor, recomputed from {sum(m.n for _, m in packets)} "
              "printed gaps:")
        sensor_snap = recompute_from_gaps(packets, args)
        print_sensor_table(sensor_snap, args)
        args.pipe_intervals = {i: p.interval_us
                               for i, p in enumerate(sensor_snap.pipes)
                               if p.interval_us}
        print("")
    if not stats:
        summarize(stats, {"gap_us": [], "pipe": [], "pipe_gap_us": []},
                  controller, [], other, ctrl_note, args)
        return 1

    time_map = build_time_map(stats)
    per_packet = gather_packets(packets, time_map)
    apply_intervals(per_packet, getattr(args, "pipe_intervals", {}))
    t0 = stats[0][0] / 1e6
    windows = scenario_windows(scenarios, t0)
    scenario_rows = scenario_breakdown(windows, {
        **per_packet, "t": [t - t0 for t in per_packet["t"]]})
    summarize(stats, per_packet, controller, scenario_rows, other, ctrl_note, args)
    if args.csv:
        write_csv(args.csv, per_packet)

    try:
        make_figure(stats, per_packet, controller, windows, scenario_rows,
                    args, ctrl_note)
    except ImportError:
        print("\nmatplotlib is not installed; skipping the figure.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
