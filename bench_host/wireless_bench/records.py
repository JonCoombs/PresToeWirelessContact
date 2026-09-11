"""Framing and parsing for the PRX record stream.

The wire format is defined once in shared/esb_bench_protocol.h and mirrored
here. Records share an RTT channel with Zephyr's console output, so the framer
has to hunt for alignment and reject anything that is not a well-formed record.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Iterator, List

# Must match shared/esb_bench_protocol.h.
TX_INTERVAL_US = 500
NUM_PIPES = 2

SYNC_PACKET = 0xA5
SYNC_SUMMARY = 0xB6

PACKET_RECORD_LEN = 16
SUMMARY_RECORD_LEN = 44

_PACKET_STRUCT = struct.Struct("<BBHIIHBB")
_SUMMARY_STRUCT = struct.Struct("<BBHIIIIIIIIIHBB")

# A packet record whose receive timestamp sits further than this behind the
# previous one is a false positive from the console text sharing the channel.
_MAX_BACKWARDS_US = 10_000
# ...and one further than this ahead is treated the same way, unless the framer
# has just resynchronized and has no trustworthy reference.
_MAX_FORWARDS_US = 30_000_000


@dataclass(frozen=True)
class PacketRecord:
    """One ESB payload received by the PRX."""

    pipe: int
    seq: int
    t_rx_us: int  # PRX GRTC low word, wraps every ~71.6 minutes
    t_tx_us: int  # PTX GRTC low word, a different free-running clock
    dropped: int  # records the PRX skipped just before this one
    contact: int


@dataclass(frozen=True)
class SummaryRecord:
    """Counters computed on the PRX itself.

    These survive RTT buffer overruns, so they are the authority on totals when
    the per-packet stream has holes in it.
    """

    summary_seq: int
    t_us: int
    rx_count: tuple
    missed_gap: tuple
    missed_seq: tuple
    dropped_records: int
    resync_count: int


def xor8(data: bytes) -> int:
    acc = 0
    for byte in data:
        acc ^= byte
    return acc


class RecordFramer:
    """Turns a byte stream into records, tolerating noise and partial reads."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self._last_t_rx = None
        self.parse_errors = 0  # sync byte found, record did not validate
        self.skipped_bytes = 0  # bytes discarded while hunting for alignment
        self.resyncs = 0
        self.in_sync = False

    def feed(self, data: bytes) -> List[object]:
        """Append bytes and return every complete record they completed."""
        if data:
            self._buf.extend(data)

        out: List[object] = []
        buf = self._buf
        n = len(buf)
        i = 0

        while i < n:
            sync = buf[i]
            if sync == SYNC_PACKET:
                need = PACKET_RECORD_LEN
            elif sync == SYNC_SUMMARY:
                need = SUMMARY_RECORD_LEN
            else:
                i += 1
                self.skipped_bytes += 1
                self._lose_sync()
                continue

            if i + need > n:
                # Wait for the rest of a record that may still be in flight.
                break

            chunk = bytes(buf[i : i + need])
            record = self._parse(chunk)
            if record is None:
                i += 1
                self.parse_errors += 1
                self._lose_sync()
                continue

            out.append(record)
            self.in_sync = True
            i += need

        del buf[:i]
        return out

    def _lose_sync(self) -> None:
        if self.in_sync:
            self.in_sync = False
            self.resyncs += 1

    def _parse(self, chunk: bytes):
        if xor8(chunk[:-1]) != chunk[-1]:
            return None

        if chunk[0] == SYNC_PACKET:
            (_, pipe, seq, t_rx, t_tx, dropped, contact, _) = _PACKET_STRUCT.unpack(chunk)
            if pipe >= NUM_PIPES:
                return None
            if not self._timestamp_plausible(t_rx):
                return None
            self._last_t_rx = t_rx
            return PacketRecord(pipe, seq, t_rx, t_tx, dropped, contact)

        fields = _SUMMARY_STRUCT.unpack(chunk)
        (_, flags, summary_seq, t_us, rx0, rx1, mg0, mg1, ms0, ms1,
         dropped_records, resync_count, reserved0, reserved1, _) = fields
        if reserved0 or reserved1:
            return None
        return SummaryRecord(
            summary_seq=summary_seq,
            t_us=t_us,
            rx_count=(rx0, rx1),
            missed_gap=(mg0, mg1),
            missed_seq=(ms0, ms1),
            dropped_records=dropped_records,
            resync_count=resync_count,
        )

    def _timestamp_plausible(self, t_rx: int) -> bool:
        """Reject records whose timestamp cannot follow the previous one.

        The checksum alone leaves roughly one false record per byte position in
        eight million. Requiring the PRX clock to move sensibly forward removes
        effectively all of those, because console text carries no such order.
        """
        if self._last_t_rx is None or not self.in_sync:
            return True
        delta = (t_rx - self._last_t_rx) & 0xFFFFFFFF
        if delta < _MAX_FORWARDS_US:
            return True
        # Small backwards steps happen when two packets land in the same
        # microsecond or the counter is read out of order.
        return (0x100000000 - delta) <= _MAX_BACKWARDS_US


def iter_records(stream, chunk_size: int = 65536) -> Iterator[object]:
    """Frame a file-like binary stream. Used for replaying raw captures."""
    framer = RecordFramer()
    while True:
        data = stream.read(chunk_size)
        if not data:
            break
        for record in framer.feed(data):
            yield record


def encode_packet_record(record: PacketRecord) -> bytes:
    """Inverse of the framer, used by the simulator and the tests."""
    body = _PACKET_STRUCT.pack(
        SYNC_PACKET, record.pipe, record.seq, record.t_rx_us,
        record.t_tx_us, record.dropped, record.contact, 0,
    )[:-1]
    return body + bytes([xor8(body)])


def encode_summary_record(record: SummaryRecord) -> bytes:
    body = _SUMMARY_STRUCT.pack(
        SYNC_SUMMARY, 0, record.summary_seq, record.t_us,
        record.rx_count[0], record.rx_count[1],
        record.missed_gap[0], record.missed_gap[1],
        record.missed_seq[0], record.missed_seq[1],
        record.dropped_records, record.resync_count, 0, 0, 0,
    )[:-1]
    return body + bytes([xor8(body)])
