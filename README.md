# PresToeWirelessContact

ESB wireless contact sensing for the PresToe robot: firmware for the foot-worn
transmitters and the receiver, plus the host tooling that turns the receiver's
output into latency and packet-loss data synchronized with the robot
controller's own log.

## Layout

| Path | What it is |
|---|---|
| `esb_ptx_benchmarking/` | PTX firmware; its polling interval is set in the source, 500 us with two feet or 250 us with one |
| `esb_prx_benchmarking/` | PRX firmware, on the robot, emits binary records over RTT |
| `esb_ptx_button/`, `esb_prx_button/` | earlier button-based samples |
| `shared/esb_bench_protocol.h` | the wire format, shared by firmware and host |
| `bench_host/` | host tooling: LCM bridge and log analysis. **Start here.** |
| `RTT_read/` | earlier Windows-only RTT reader |

## Running a benchmark

See [`bench_host/README.md`](bench_host/README.md). In short: flash the three
boards, run `bench_host/run_bridge.sh` on the robot computer alongside the
controller, and record as usual with `logexp`. The wireless data lands in the
same log as the controller data, on the same time axis.

## Building the firmware

Both applications are nRF Connect SDK / Zephyr apps for the nRF54L15 DK.

The two transmitters must be built with different pipes, which is a build
option rather than a source edit:

```bash
west build -b nrf54l15dk/nrf54l15/cpuapp esb_ptx_benchmarking -d build/ptx_pipe0
west build -b nrf54l15dk/nrf54l15/cpuapp esb_ptx_benchmarking -d build/ptx_pipe1 \
    -- -DCONFIG_ESB_PTX_PIPE=1
west build -b nrf54l15dk/nrf54l15/cpuapp esb_prx_benchmarking -d build/prx
```

The receiver gives pipe 0 a zero phase offset and pipe 1 a half-interval
offset, so the two feet interleave inside the polling interval.

## What the receiver sends

The PRX writes fixed-size binary records to SEGGER RTT, one per received
payload plus a counters record ten times a second. The layout lives in
`shared/esb_bench_protocol.h`, which both the firmware and the host parser
include, so the two cannot drift apart.

Records go out on the same RTT channel as the console. The host framer finds
its own alignment and ignores anything that is not a valid record, so console
output costs nothing but a few skipped bytes.
