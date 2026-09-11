"""Host-side tooling for the PresToe ESB wireless contact benchmark.

The PRX board pushes binary records over SEGGER RTT. This package frames those
records, turns them into missed-polling-interval and latency statistics, and
the bridge script publishes the result on LCM so the robot's own logger picks
it up alongside the controller data.
"""

__all__ = ["records", "sources", "clocksync", "linkstats"]
