# Wireless contact benchmark: host tooling

Measures how well the ESB link from the two foot sensors holds up while the
robot is moving, and puts the result in the same log as the controller data.

Nothing here touches DARoS-Core. The bridge runs as a separate process on the
robot computer and publishes on the LCM multicast group the controller already
uses, so `logexp` records it with no change to the controller or to `logexp`
itself.

```
  PTX foot sensor (pipe 0) ─┐
                            ├─ 500 us polling ──> PRX board ──USB/RTT──> robot computer
  PTX foot sensor (pipe 1) ─┘                                                 │
                                                                    prx_lcm_bridge.py
                                                                              │
   controller (DARoS-Core) ──> LCM 239.255.76.67:7667 <────────────────────────┘
                                        │
                                   logexp on the laptop
                                        │
                              analyze_wireless_log.py
```

## What gets measured

Each foot transmits once every 500 us. Loss is therefore counted in **missed
polling intervals**: the gap between two consecutive receptions on the same
pipe, divided by the polling interval, says how many polls went missing.

    intervals = round(gap / 500 us)
    missed    = intervals - 1

A gap of 500 us is nominal, 1000 us means one missed poll, 1500 us means two.
Gaps that are not close to a whole number of intervals are counted separately
as **ambiguous** rather than folded into the loss number, so a broken
assumption shows up as a number instead of quietly corrupting the result.

The payload also carries a sequence number, which gives a second, independent
count of the same loss. The two are reported side by side. They should agree;
when they do not, the polling interval is not what it is assumed to be, or a
transmitter restarted mid-run.

| Published field | Meaning |
|---|---|
| `missed`, `cum_missed` | missed polling intervals, inferred from receive gaps |
| `loss_rate`, `cum_loss_rate` | missed / (missed + received) |
| `burst_hist` | how many loss runs were 1, 2, 3, 4 and 5-or-more polls long |
| `max_burst` | longest consecutive run of missed polls in the window |
| `interval_*_us` | gap between consecutive receptions on the same pipe |
| `latency_*_us` | send-to-receive delay above the radio turnaround floor |
| `age_us` | how stale the newest packet from that foot is |
| `ambiguous_gaps` | gaps too far from a whole number of intervals to classify |
| `cum_missed_seq` | the same loss counted from the sequence numbers |
| `prx_*` | the same counters computed on the PRX itself |

The `prx_*` counters arrive in a record the receiver sends ten times a second,
so they trail the host-side counters by up to 100 ms. They are there to stay
exact when the per-packet stream has holes, not to match packet for packet.

Index 0 is ESB pipe 0 and index 1 is ESB pipe 1. Which foot each one is comes
from `CONFIG_ESB_PTX_PIPE` when the transmitters are flashed.

### About the latency number

The PTX and PRX each run their own free-running GRTC counter, with no shared
time base, so the raw send-to-receive difference is a true delay plus an
unknown constant. The constant is removed by tracking the lower envelope of
that difference, which leaves the delay **above the fixed radio turnaround**:
it reads near zero for a nominal packet and shows the jitter above it. It is
not an absolute one-way latency, and measuring one would need a wired
reference between the two boards.

The missed-poll counts do not depend on any of this. They come from the PRX
clock alone and are exact.

## Running an experiment

On the robot computer, in its own terminal:

```bash
cd ~/PresToeWirelessContact/bench_host
./run_bridge.sh
```

Then start the controller and run `logexp` on the laptop as usual. The bridge
and the controller are independent: either can start first, and restarting one
does not disturb the other.

Check the pipeline without any hardware attached:

```bash
./run_bridge.sh --source sim --sim-loss 0.02
```

Useful options:

| Option | Why |
|---|---|
| `--rtt-backend pylink\|telnet\|rttlogger` | force one way of reading RTT |
| `--rate 200` | publish stats faster than the default 100 Hz |
| `--no-publish-packets` | aggregated stats only, no per-packet detail |
| `--raw-capture run.bin` | keep the raw records locally as a backstop |
| `--source file:run.bin` | reprocess a raw capture offline |
| `--tx-interval-us` | if the firmware polling interval is changed |
| `--duration 120` | stop on its own after two minutes |

## Reading the log

```bash
export DAROS_CORE=~/DARoS-Core     # only read, to decode the controller channel
./analyze_wireless_log.py ~/experiments/experiment_12/experiment_12.log \
    --csv experiment_12_packets.csv
```

That prints a summary, writes `experiment_12_wireless.pdf` beside the log, and
optionally a CSV with one row per radio packet.

## How the two streams line up in time

Three layers, each tighter than the last:

1. **The log itself.** `lcm-logger` stamps every event with one clock, so the
   controller messages and the wireless messages already share an axis. This
   works with no extra effort and is good to well under a millisecond over the
   direct Ethernet link.
2. **The robot's own clock.** Every published message carries the robot's
   `CLOCK_MONOTONIC` and `CLOCK_REALTIME` at the moment of publishing, so the
   LCM transport delay can be measured and removed instead of assumed.
3. **The PRX clock.** Packet timestamps come from the PRX's 1 MHz counter. The
   host reads each record some time after the PRX wrote it, and that delay is
   never negative, so the lower envelope of the difference is the true offset
   between the two clocks. The analysis script fits that envelope, including
   its slope, which is the drift between the two crystals in parts per million.
   This places each radio packet on the log timeline at microsecond resolution
   rather than at the resolution of whenever the host happened to read it.

The bridge also timestamps one controller channel on its own clock, published
as `ctrl_last_mono_utime`. That pins the controller's sample stream directly to
the radio time base without the controller publishing anything extra. Set
`--sync-channel ""` to turn it off.

## Layout

| Path | What it is |
|---|---|
| `prx_lcm_bridge.py` | the bridge; run this on the robot |
| `analyze_wireless_log.py` | offline analysis of a logexp log |
| `run_bridge.sh` | launcher with a couple of environment checks |
| `wireless_bench/records.py` | record framing, mirrors the firmware wire format |
| `wireless_bench/linkstats.py` | missed-poll and latency accounting |
| `wireless_bench/clocksync.py` | lower-envelope clock fitting |
| `wireless_bench/sources.py` | RTT, serial, replay and simulated inputs |
| `lcm_types/*.lcm` | the two published message types |
| `lcm_py/` | generated Python bindings, committed |
| `tests/` | `python3 -m unittest discover -s tests` |

Regenerate the bindings after editing a `.lcm` file with
`./generate_lcm_types.sh`.

## If something is wrong

**No `wireless_contact_stats` in the log.** The bridge publishes with TTL 255
on `udpm://239.255.76.67:7667`, the same as the controller. If the controller
shows up in the log and the bridge does not, check that the bridge actually
started and read its terminal output.

**`no usable RTT backend`.** None of the three ways to reach RTT worked; the
message lists what each one reported. The usual cause is the SEGGER J-Link
tools not being installed on the robot computer. `pip install pylink-square`
gives the best backend if the J-Link shared library is present.

**`PRX dropped N records`.** The RTT buffer filled because the host could not
keep up. Per-packet detail has holes, but the counters the PRX computes itself
stay exact, and the summary reports both.

**Many ambiguous gaps.** Receive gaps are not landing near whole multiples of
the polling interval. Either the interval is not 500 us, in which case pass
`--tx-interval-us`, or a transmitter is not free-running at the rate assumed.

**Gap-inferred and sequence-inferred loss disagree.** Almost always a
transmitter restart. `prx_resync_count` counts those.

**`prx_resync_count` climbing on every packet.** A transmitter is running
firmware from before the sequence number was added, so its payload carries a
constant where the sequence should be. The gap-inferred loss is still correct;
reflash that PTX to get the cross-check back.
