"""Host-side tooling for the PresToe ESB wireless contact benchmark.

The PRX board prints one number per received packet over SEGGER RTT: the
microseconds since the previous packet it received. This package parses that
stream, turns the gaps into missed-poll and timing statistics, and the bridge
script publishes the result on LCM so the robot's own logger picks it up
alongside the controller data.
"""

__all__ = ["gapstream", "sources", "clocksync", "linkstats"]
