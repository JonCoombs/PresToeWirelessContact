# Wireless contact benchmark: host tooling

Measures how well the ESB link from the foot sensors holds up while the robot
is moving, and puts the result in the same log as the controller data.

Nothing here touches DARoS-Core. The bridge runs as a separate process on the
robot computer and publishes on the LCM multicast group the controller already
uses, so `logexp` records it with no change to the controller or to `logexp`
itself.

```
  PTX foot sensor (pipe 0) ─┐
                            ├───── polling ─────> PRX board ──USB/RTT──> robot computer
  PTX foot sensor (pipe 1) ─┘                                                 │
                                                                    prx_lcm_bridge.py
                                                                              │
   controller (DARoS-Core) ──> LCM 239.255.76.67:7667 <────────────────────────┘
                                        │
                                   logexp on the laptop
                                        │
                              analyze_wireless_log.py
```

## What the firmware prints

One line per received packet, plain ASCII so it stays readable in the RTT
viewer: the pipe, then the microseconds since the previous packet the receiver
saw on any pipe.

```c
printk("%u %llu\n", rx_payload.pipe, current_time - last_time);
```

The parser also accepts `<pipe>,<gap>` and `<pipe>:<gap>`, and a bare `<gap>`
with no pipe, which falls back to link-wide numbers only. Zephyr's boot banner
and log lines share the same RTT channel; anything that is not a number is
counted and skipped, so they cost nothing.

The receiver's RTT buffer has to be big enough, in its `prj.conf`:

```
CONFIG_SEGGER_RTT_BUFFER_SIZE_UP=32768
```

Two feet at 500 us, or one foot at 250 us, produce about 4000 lines a second, roughly 25 kB/s,
and the Zephyr default up-buffer of 1024 bytes holds only about 40 ms of that.
This matters more than it looks: gaps are the only record of time passing, so
a line the host never receives disappears without a trace. The `coverage`
field is what exposes it, described below.

## What gets measured

Two counts, answering different questions.

**Per foot**, which is what the experiment is about. Each transmitter is
measured against its own previous packet and the full polling interval, so a
one-interval gap is nominal and two intervals means that foot missed one poll:

    intervals = round(pipe_gap / tx_interval)
    missed    = intervals - 1

**For the link as a whole**, the same arithmetic against the *slot*, which is
the spacing between receptions from any transmitter. Two feet interleaved half
an interval apart give a 250 us slot:

    slot   = tx_interval / transmitters
    missed = round(gap / slot) - 1

The aggregate view is not the per-foot numbers added up in disguise; it is what
survives if the pipe id ever stops being printed. A missed slot cannot be
attributed to a foot from the aggregate stream alone, which is exactly why each
transmitter needs its own timeline.

Gaps that are not near a whole number of intervals are counted separately as
**ambiguous** rather than folded into the loss number, so a broken assumption
shows up as a number instead of quietly corrupting the result.

The polling interval is detected per sensor from its own gaps, so the same
scripts handle 500 us with two feet and 250 us with one without being told. It
is the most common gap, which holds even under heavy loss because a lost poll
lengthens one line rather than multiplying the long ones. The summary prints
what it detected, and `--tx-interval-us` forces a value if you ever need to.

| Published field | Meaning |
|---|---|
| `pipe_missed`, `pipe_cum_missed` | polls that foot missed |
| `pipe_loss_rate`, `pipe_cum_loss_rate` | missed / (missed + received), per foot |
| `pipe_gap_*_us` | that foot's own inter-packet gap, nominally one polling interval |
| `pipe_interval_us` | that foot's polling interval, detected or forced |
| `pipe_burst_hist` | that foot's loss runs of 1 to 7 and 8-or-more polls |
| `pipe_max_burst`, `pipe_longest_gap_us` | that foot's worst case |
| `missed`, `cum_missed` | missed slots across the link |
| `loss_rate`, `cum_loss_rate` | missed / (missed + received), link-wide |
| `gap_*_us` | the numbers the receiver printed, nominally 250 us |
| `slot_us`, `transmitters`, `slot_from_pipe_ids` | what the slot was taken to be |
| `ambiguous_gaps` | gaps too far from a whole number to classify |
| `outages`, `longest_gap_us` | gaps long enough to read as a dropout |
| `coverage`, `cum_coverage` | observed gaps over elapsed time |

### The one thing this format cannot do

**It cannot tell a lost packet from a lost line.** There are no sequence
numbers, so a line the receiver printed but the host never read is invisible.
Hence `coverage`: the observed gaps divided by the elapsed time. At 1.0 every
line is getting through and the loss rate covers the whole run. Below that, the
RTT buffer is overflowing and the loss rate is measured over only the part that
arrived. Watch this number before trusting a result.

## Running an experiment

Copy this directory to the robot once, from the laptop:

```bash
./deploy_to_robot.sh          # rsync to daros@172.16.0.1:~/wireless-bench
```

It is self-contained: this directory plus a python3 that can import `lcm`.
Nothing from DARoS-Core, and no build step. Then on the robot, in its own
terminal:

```bash
cd ~/wireless-bench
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
| `--transmitters 2` | state the slot instead of inferring it |
| `--tx-interval-us 250` | force the polling interval instead of detecting it per sensor |
| `--rtt-backend pylink\|telnet\|rttlogger` | force one way of reading RTT |
| `--rate 200` | publish stats faster than the default 100 Hz |
| `--no-publish-packets` | aggregated stats only, no per-packet detail |
| `--raw-capture run.txt` | keep the raw lines locally as a backstop |
| `--source file:run.txt` | reprocess a capture offline |
| `--replay-realtime` | pace a replay, so its log timeline matches the radio one |
| `--rtt-attach-retries 3` | how many times to retry a failed SWD attach |
| `--duration 120` | stop on its own after two minutes |
| `--scenario-channel ""` | ignore the scenario channel and report the run as one |

## Driving the robot through the scenarios

The experiment itself is a DARoS-Core control mode, `WirelessExpMode`, ctrl mode
15. It runs the five cases in one take and publishes which one is live on
`WIRELESS_EXP_SCENARIO`, so the radio log can be cut by scenario afterwards
rather than by hand:

| id | scenario | what it isolates |
|---|---|---|
| 0 | not measuring | idle, moving between postures, or finished |
| 1 | CrouchPassive | structure and room, no motor current |
| 2 | StraightPassive | the same, in the other geometry |
| 3 | CrouchHold | holding current at a fixed geometry |
| 4 | CycleSlow | the geometry moving |
| 5 | CycleFast | the same motion, drives working harder |

One scenario per run, chosen in `Configs/wireless_exp.yaml` with `scenario: N`,
repeated `trials: K` times. Put the robot in the calibration pose, set
`test_mode_id: 15`, start the bridge and `logexp`, then press the spacebar once:
the robot ramps smoothly from wherever it is to the scenario's posture, settles,
and measures. Trials chain by themselves unless `auto_advance` is false, and the
robot ramps back to its starting pose at the end so the next run can begin
without re-posing it by hand.

Each trial is its own measurement window, so the analysis lists them separately
as `CrouchHold #1`, `CrouchHold #2` and so on. A motors-off scenario is re-driven
to its posture before every window rather than measuring the sag left by the
last one.

Nothing here depends on that mode. Without it the analysis just reports the run
as a whole.

## Reading the log

```bash
export DAROS_CORE=~/DARoS-Core     # only read, to decode the controller channel
./analyze_wireless_log.py ~/experiments/experiment_12/experiment_12.log \
    --csv experiment_12_packets.csv
```

That prints a summary, writes `experiment_12_wireless.pdf` beside the log, and
optionally a CSV with one row per radio packet.

When the scenario channel is in the log, the summary also breaks loss down by
scenario and the figure gains a bar chart of it, which is the comparison the
experiment exists to make:

```
Per scenario
                       start   length   received   missed      loss   worst gap
  CrouchHold #1        18.0s    30.0s     118234      241   0.2034%     1004 us
  CrouchHold #2        68.1s    30.0s     118301      198   0.1671%     1002 us
  CrouchHold #3       118.2s    30.0s     118199      256   0.2160%     1503 us
```

The windows come from the ids the control mode published, so they are the
stretches that were actually being measured. The approach and settle time
between postures is excluded, because the mode publishes 0 throughout it.

## How the two streams line up in time

Three layers, each tighter than the last:

1. **The log itself.** `lcm-logger` stamps every event with one clock, so the
   controller messages and the wireless messages already share an axis. This
   works with no extra effort and is good to well under a millisecond over the
   direct Ethernet link.
2. **The robot's own clock.** Every published message carries the robot's
   `CLOCK_MONOTONIC` and `CLOCK_REALTIME` at the moment of publishing, so the
   LCM transport delay can be measured and removed instead of assumed.
3. **The receiver's clock.** Accumulating the gaps rebuilds the receiver's own
   timeline, exactly, as long as coverage holds at 1.0. The host reads each
   line some time after the receiver printed it, and that delay is never
   negative, so the lower envelope of the difference is the true offset between
   the two clocks. The analysis fits that envelope, including its slope, which
   is the drift between the two crystals in parts per million.

The bridge also timestamps one controller channel on its own clock, published
as `ctrl_last_mono_utime`. That pins the controller's sample stream to the
radio time base without the controller publishing anything extra. Set
`--sync-channel ""` to turn it off.

## Layout

| Path | What it is |
|---|---|
| `prx_lcm_bridge.py` | the bridge; run this on the robot |
| `analyze_wireless_log.py` | offline analysis of a logexp log |
| `run_bridge.sh` | launcher with a couple of environment checks |
| `deploy_to_robot.sh` | rsync this directory to the robot |
| `wireless_bench/gapstream.py` | parsing the receiver's ASCII output |
| `wireless_bench/linkstats.py` | slot detection and missed-slot accounting |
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
message lists every attempt. The usual cause is the SEGGER J-Link tools not
being installed on the robot computer. `pip install pylink-square` gives the
best backend if the J-Link shared library is present.

**`could not attach to the target`, repeatedly.** Attaching over SWD fails
intermittently, so each backend is retried. If every retry fails while the
probe itself is healthy, the board has got into a state where it will not
accept a debugger: power-cycle it by unplugging the USB cable. This was
observed twice on an nRF54L15DK after several attach and detach cycles, and a
power cycle cleared it both times.

**A replayed capture produces an odd-looking figure.** A full-speed replay
compresses the log timeline while the packet timeline stays real, so the two
axes disagree. Pass `--replay-realtime` if you want the figure from a replay
to look like the live one. The numbers are correct either way.

**Lines arrived but none parsed.** The receiver is printing something other
than a bare number per packet. Run with `--raw-capture` and look at the file.

**Coverage below 100%.** The receiver is printing lines the host never sees.
Raise `CONFIG_SEGGER_RTT_BUFFER_SIZE_UP`. Until then the loss rate is measured
over only the fraction of the run that got through.

**Many ambiguous gaps.** Gaps are not landing near whole multiples of a
sensor's polling interval. Either a forced `--tx-interval-us` is wrong, or the
firmware's interval changed mid-run. The summary prints the interval each
sensor was measured against.

**The interval came out wrong.** It is the most common gap among a sensor's
first 200 lines, so a sensor that starts in a burst of heavy loss could read
as twice its real interval. The summary prints what was detected; pass
`--tx-interval-us` to override it.