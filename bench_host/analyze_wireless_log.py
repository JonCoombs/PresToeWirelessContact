#!/usr/bin/env python3
"""Analyze a logexp LCM log: wireless link health against controller motion.

Both streams are recorded by the same lcm-logger, so every event already
carries a timestamp from one clock. This script puts the radio data on that
axis at microsecond resolution rather than at the resolution of the logger:
each stats message carries the robot's monotonic clock, the logger stamps its
arrival, and the difference is a transport delay that is never negative. The
lower envelope of that difference is the true offset between the two clocks, so
every packet can be placed on the log timeline exactly.

    ./analyze_wireless_log.py experiment_12/experiment_12.log

Writes a summary to the terminal, a PDF beside the log, and optionally a CSV of
every packet.
"""

from __future__ import annotations

import argparse
import glob
import os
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

# Categorical slots 1 and 2 of the reference palette: one hue per foot, in a
# fixed order, never cycled. The controller trace is context, not a peer
# series, so it wears a muted ink rather than a third hue.
FOOT_COLORS = ["#2a78d6", "#eb6834"]
INK_PRIMARY = "#0b0b0b"
INK_SECONDARY = "#52514e"
INK_MUTED = "#8a8985"
GRID = "#e6e5e1"
SURFACE = "#fcfcfb"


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
    stats, packets, controller = [], [], []
    other = defaultdict(int)

    ctrl_type = None
    ctrl_note = None
    if args.controller_channel:
        daros = (args.daros_core or os.environ.get("DAROS_CORE")
                 or os.environ.get("DAROS_CORE_PATH"))
        ctrl_type, ctrl_note = load_controller_type(
            daros, f"{args.controller_channel}_lcmt")

    for event in lcm.EventLog(args.log, "r"):
        if event.channel == args.stats_channel:
            stats.append((event.timestamp,
                          wireless_contact_stats_lcmt.decode(event.data)))
        elif event.channel == args.packets_channel:
            packets.append((event.timestamp,
                            wireless_contact_packets_lcmt.decode(event.data)))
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

    return stats, packets, controller, other, ctrl_note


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
def summarize(stats, per_foot, controller, other, ctrl_note, args):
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
    print(f"Polling interval: {last.tx_interval_us} us per foot")
    print("")
    header = f"{'':22}" + "".join(f"{'pipe %d' % i:>16}" for i in range(2))
    print(header)
    rows = [
        ("packets received", [last.cum_received[i] for i in range(2)], "{:d}"),
        ("polls missed", [last.cum_missed[i] for i in range(2)], "{:d}"),
        ("loss rate", [last.cum_loss_rate[i] * 100 for i in range(2)], "{:.4f} %"),
        ("loss by sequence", [last.cum_missed_seq[i] for i in range(2)], "{:d}"),
        ("ambiguous gaps", [last.cum_ambiguous_gaps[i] for i in range(2)], "{:d}"),
        ("PRX-side received", [last.prx_rx_count[i] for i in range(2)], "{:d}"),
        ("PRX-side missed", [last.prx_missed_count[i] for i in range(2)], "{:d}"),
    ]
    for name, values, fmt in rows:
        print(f"{name:22}" + "".join(f"{fmt.format(v):>16}" for v in values))

    for pipe in range(2):
        runs = list(last.burst_hist[pipe])
        print(f"pipe {pipe} loss runs of 1/2/3/4/5+ polls: "
              + "/".join(str(v) for v in runs))

    if any(last.cum_ambiguous_gaps):
        print(f"\nAmbiguous gaps over the run: "
              f"{list(last.cum_ambiguous_gaps)}")
        print("  Gaps that far from a whole polling interval mean the interval "
              "is not what was assumed, or the transmitter is not free-running.")
    if last.prx_dropped_records:
        print(f"\nPRX dropped {last.prx_dropped_records} records over RTT. "
              "Per-packet detail has holes; the PRX-side counters stay exact.")
    if last.cum_missed[0] != last.cum_missed_seq[0] or \
            last.cum_missed[1] != last.cum_missed_seq[1]:
        print("\nGap-inferred and sequence-inferred loss disagree. That is "
              "worth chasing: it usually means a transmitter restarted.")

    _print_distributions(per_foot)
    return True


def _quantiles(values, fractions=(0.5, 0.99, 0.999)):
    ordered = sorted(values)
    if not ordered:
        return None
    picks = [ordered[min(len(ordered) - 1, int(f * (len(ordered) - 1)))]
             for f in fractions]
    return [ordered[0]] + picks + [ordered[-1]]


def _print_distributions(per_foot):
    """Per-packet distributions, over the whole run rather than one window."""
    if not any(per_foot[p]["t"] for p in per_foot):
        return

    columns = ["min", "p50", "p99", "p99.9", "max"]
    for name, key in (("receive interval (us)", "interval"),
                      ("delay above floor (us)", "latency")):
        print("")
        print(f"{name:24}" + "".join(f"{c:>10}" for c in columns))
        for pipe in sorted(per_foot):
            values = [v for v in per_foot[pipe][key]
                      if key != "interval" or v > 0]
            stats_row = _quantiles(values)
            if stats_row is None:
                continue
            print(f"  pipe {pipe:<18}"
                  + "".join(f"{v:>10.1f}" for v in stats_row))


def gather_packets(packets, time_map):
    """Flatten the packet batches into per-foot arrays on the log timeline."""
    out = {p: {"t": [], "interval": [], "latency": [], "missed": [],
               "contact": []} for p in range(2)}
    for _, msg in packets:
        for i in range(msg.n):
            pipe = msg.pipe[i]
            if pipe not in out:
                continue
            t_host = msg.t_host_us[i]
            out[pipe]["t"].append((t_host + time_map.offset_at(t_host)) / 1e6)
            out[pipe]["interval"].append(msg.interval_us[i])
            out[pipe]["latency"].append(msg.latency_us[i])
            out[pipe]["missed"].append(msg.missed_before[i])
            out[pipe]["contact"].append(msg.contact[i])
    return out


def write_csv(path, per_foot):
    import csv

    rows = []
    for pipe, data in per_foot.items():
        for i in range(len(data["t"])):
            rows.append((data["t"][i], pipe, data["interval"][i],
                         data["latency"][i], data["missed"][i],
                         data["contact"][i]))
    rows.sort()
    with open(path, "w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["log_time_s", "pipe", "interval_us", "latency_us",
                         "missed_before", "contact"])
        writer.writerows(rows)
    print(f"\nWrote {len(rows)} packets to {path}")


# ---------------------------------------------------------------------------
def make_figure(stats, per_foot, controller, args, ctrl_note):
    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t0 = stats[0][0] / 1e6
    stats_t = [(ts / 1e6) - t0 for ts, _ in stats]
    for data in per_foot.values():
        data["t"] = [t - t0 for t in data["t"]]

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
    _panel_missed_events(axes[1][0], per_foot)
    _panel_intervals(axes[1][1], per_foot, stats[-1][1].tx_interval_us)
    _panel_interval_hist(axes[2][0], per_foot, stats[-1][1].tx_interval_us)
    _panel_latency_cdf(axes[2][1], per_foot)

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    out = args.output or os.path.splitext(args.log)[0] + "_wireless.pdf"
    fig.savefig(out, facecolor=SURFACE)
    print(f"\nWrote {out}")
    if args.show:
        plt.show()
    return out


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
        # Fall back to showing that the controller was publishing, which is
        # still enough to see the two streams overlap in time.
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


# Below this many polls a windowed rate is quantization, not measurement.
_MIN_POLLS_FOR_RATE = 200


def _rolling_loss(stats_t, stats, pipe, window_s):
    """Loss rate over a sliding window, from the cumulative counters.

    A single publish window holds only a handful of packets, so its own loss
    rate is mostly quantization noise. Differencing the cumulative counters
    across a wider window gives a rate that can actually be read.
    """
    received = [msg.cum_received[pipe] for _, msg in stats]
    missed = [msg.cum_missed[pipe] for _, msg in stats]
    out = []
    start = 0
    for i, t in enumerate(stats_t):
        while stats_t[start] < t - window_s and start < i:
            start += 1
        d_missed = missed[i] - missed[start]
        d_expected = d_missed + (received[i] - received[start])
        out.append(100.0 * d_missed / d_expected
                   if d_expected >= _MIN_POLLS_FOR_RATE else float("nan"))
    return out


def _panel_loss_rate(ax, stats_t, stats, window_s):
    ax.set_title(f"Loss rate, {window_s:g} s sliding window", color=INK_PRIMARY,
                 fontsize=11, loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)
    ax.set_ylabel("missed polls (%)", color=INK_SECONDARY, fontsize=9)

    for pipe in range(2):
        series = _rolling_loss(stats_t, stats, pipe, window_s)
        ax.plot(stats_t, series, color=FOOT_COLORS[pipe], linewidth=1.6,
                label=f"pipe {pipe}")
    ax.set_ylim(bottom=0)
    ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9, loc="upper left")


def _panel_missed_events(ax, per_foot):
    ax.set_title("Every loss event", color=INK_PRIMARY, fontsize=11, loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)
    ax.set_ylabel("consecutive polls missed", color=INK_SECONDARY, fontsize=9)

    any_events = False
    for pipe in range(2):
        data = per_foot[pipe]
        xs = [t for t, m in zip(data["t"], data["missed"]) if m > 0]
        ys = [m for m in data["missed"] if m > 0]
        if xs:
            any_events = True
        ax.scatter(xs, ys, s=18, color=FOOT_COLORS[pipe], alpha=0.75,
                   linewidths=0, label=f"pipe {pipe}")
    if not any_events:
        ax.text(0.5, 0.5, "no polls missed", transform=ax.transAxes,
                ha="center", color=INK_MUTED)
    else:
        from matplotlib.ticker import MaxNLocator
        ax.yaxis.set_major_locator(MaxNLocator(integer=True))
        ax.set_ylim(bottom=0.5)
        ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
                  loc="upper left")


def _panel_intervals(ax, per_foot, interval_us):
    ax.set_title("Receive interval per packet", color=INK_PRIMARY, fontsize=11,
                 loc="left")
    ax.set_xlabel("time in log (s)", color=INK_SECONDARY, fontsize=9)
    ax.set_ylabel("gap since previous packet (us)", color=INK_SECONDARY,
                  fontsize=9)

    for pipe in range(2):
        data = per_foot[pipe]
        ax.scatter(data["t"], data["interval"], s=2, color=FOOT_COLORS[pipe],
                   alpha=0.35, linewidths=0, label=f"pipe {pipe}")
    ax.axhline(interval_us, color=INK_MUTED, linewidth=1.0, linestyle="--")
    ax.annotate(f"{interval_us} us nominal", xy=(0.02, interval_us),
                xycoords=("axes fraction", "data"), xytext=(0, 4),
                textcoords="offset points", color=INK_MUTED, fontsize=8)
    legend = ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
                       loc="upper left", markerscale=4)
    # matplotlib renamed this attribute in 3.7; the robot may have either.
    handles = getattr(legend, "legend_handles", None) or legend.legendHandles
    for handle in handles:
        handle.set_alpha(1.0)


def _panel_interval_hist(ax, per_foot, interval_us):
    ax.set_title("Receive interval distribution", color=INK_PRIMARY,
                 fontsize=11, loc="left")
    ax.set_xlabel("gap since previous packet (us)", color=INK_SECONDARY,
                  fontsize=9)
    ax.set_ylabel("packets", color=INK_SECONDARY, fontsize=9)
    ax.set_yscale("log")

    all_gaps = [g for pipe in range(2) for g in per_foot[pipe]["interval"] if g > 0]
    if not all_gaps:
        ax.text(0.5, 0.5, "no packets", transform=ax.transAxes, ha="center",
                color=INK_MUTED)
        return

    upper = min(max(all_gaps), interval_us * 6)
    bins = [i * interval_us / 10.0 for i in range(int(upper / interval_us * 10) + 2)]
    for pipe in range(2):
        gaps = [g for g in per_foot[pipe]["interval"] if g > 0]
        ax.hist(gaps, bins=bins, histtype="step", linewidth=1.4,
                color=FOOT_COLORS[pipe], label=f"pipe {pipe}")
    ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
              loc="upper right")


def _panel_latency_cdf(ax, per_foot):
    ax.set_title("Send-to-receive delay above the floor", color=INK_PRIMARY,
                 fontsize=11, loc="left")
    ax.set_xlabel("delay above the radio turnaround (us)", color=INK_SECONDARY,
                  fontsize=9)
    ax.set_ylabel("share of packets", color=INK_SECONDARY, fontsize=9)

    plotted = False
    for pipe in range(2):
        values = sorted(v for v in per_foot[pipe]["latency"])
        if not values:
            continue
        plotted = True
        ys = [(i + 1) / len(values) for i in range(len(values))]
        ax.plot(values, ys, color=FOOT_COLORS[pipe], linewidth=1.4,
                label=f"pipe {pipe}")
    if not plotted:
        ax.text(0.5, 0.5, "no per-packet data in this log",
                transform=ax.transAxes, ha="center", color=INK_MUTED)
        return
    ax.set_ylim(0, 1.02)
    ax.legend(frameon=False, labelcolor=INK_SECONDARY, fontsize=9,
              loc="lower right")


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if not os.path.exists(args.log):
        print(f"No such log: {args.log}", file=sys.stderr)
        return 1

    stats, packets, controller, other, ctrl_note = read_log(args)
    if not stats:
        summarize(stats, {}, controller, other, ctrl_note, args)
        return 1

    time_map = build_time_map(stats)
    per_foot = gather_packets(packets, time_map)
    summarize(stats, per_foot, controller, other, ctrl_note, args)
    if args.csv:
        write_csv(args.csv, per_foot)

    try:
        make_figure(stats, per_foot, controller, args, ctrl_note)
    except ImportError:
        print("\nmatplotlib is not installed; skipping the figure.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
