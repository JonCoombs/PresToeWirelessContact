"""Byte sources for the PRX record stream.

The PRX is an nRF54L15DK attached to the robot computer over USB, so the
records come back over SEGGER RTT. Three RTT backends are supported because
which one is usable depends on what is installed on the robot:

  pylink     the J-Link SDK through pylink-square. Lowest latency, reads any
             RTT channel, no subprocess. Preferred when importable.
  telnet     J-Link Commander with its RTT telnet server. No extra Python
             dependency, but it only serves RTT channel 0.
  rttlogger  JLinkRTTLogger writing into a FIFO. Last resort: it buffers, so
             records arrive in bursts.

Plus three backends that need no hardware at all: a serial port, replay of a
raw capture, and a synthetic generator for dry runs.
"""

from __future__ import annotations

import errno
import os
import random
import select
import shutil
import socket
import subprocess
import tempfile
import time
from typing import Optional

from .records import (
    NUM_PIPES,
    PacketRecord,
    SummaryRecord,
    TX_INTERVAL_US,
    encode_packet_record,
    encode_summary_record,
)

DEFAULT_DEVICE = "nRF54L15_M33"
DEFAULT_SPEED_KHZ = 8000
DEFAULT_TELNET_PORT = 19021


class SourceError(RuntimeError):
    pass


class ByteSource:
    name = "base"

    def read(self, timeout: float) -> bytes:
        raise NotImplementedError

    def close(self) -> None:
        pass

    def describe(self) -> str:
        return self.name


# ---------------------------------------------------------------------------
# J-Link RTT
# ---------------------------------------------------------------------------
class PylinkRTTSource(ByteSource):
    name = "rtt-pylink"

    def __init__(self, device: str, speed_khz: int, channel: int,
                 serial_no: Optional[str] = None) -> None:
        try:
            import pylink  # noqa: F401
        except ImportError as exc:  # pragma: no cover - depends on the host
            raise SourceError(
                "pylink-square is not installed (pip install pylink-square)"
            ) from exc
        import pylink

        self._channel = channel
        self._jlink = pylink.JLink()
        self._jlink.open(serial_no=int(serial_no) if serial_no else None)
        self._jlink.set_tif(pylink.enums.JLinkInterfaces.SWD)
        self._jlink.connect(device, speed_khz)
        self._jlink.rtt_start(None)

        # The control block only appears once the target has booted far enough.
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                self._jlink.rtt_get_num_up_buffers()
                break
            except Exception:  # pragma: no cover - timing dependent
                time.sleep(0.05)
        else:
            raise SourceError("RTT control block not found on the target")

        self._device = device

    def read(self, timeout: float) -> bytes:
        data = self._jlink.rtt_read(self._channel, 65536)
        if not data:
            time.sleep(min(timeout, 0.001))
            return b""
        return bytes(data)

    def close(self) -> None:
        try:
            self._jlink.rtt_stop()
        finally:
            self._jlink.close()

    def describe(self) -> str:
        return f"{self.name} device={self._device} channel={self._channel}"


class _ChildProcessSource(ByteSource):
    """Shared teardown for the backends that drive a J-Link executable."""

    def __init__(self) -> None:
        self._proc: Optional[subprocess.Popen] = None
        self._logfile = None

    def _spawn(self, argv, log_path: str):
        exe = shutil.which(argv[0])
        if exe is None:
            raise SourceError(
                f"{argv[0]} not found on PATH. Install the SEGGER J-Link tools "
                "on the robot computer."
            )
        self._logfile = open(log_path, "wb")
        self._proc = subprocess.Popen(
            [exe] + argv[1:],
            stdin=subprocess.PIPE,
            stdout=self._logfile,
            stderr=subprocess.STDOUT,
        )
        return self._proc

    def _check_alive(self) -> None:
        if self._proc is not None and self._proc.poll() is not None:
            raise SourceError(
                f"{self.name}: J-Link process exited with code "
                f"{self._proc.returncode}; see its log for details"
            )

    def close(self) -> None:
        if self._proc is not None:
            try:
                if self._proc.stdin:
                    self._proc.stdin.write(b"q\n")
                    self._proc.stdin.flush()
            except OSError:
                pass
            try:
                self._proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
            self._proc = None
        if self._logfile is not None:
            self._logfile.close()
            self._logfile = None


class TelnetRTTSource(_ChildProcessSource):
    """J-Link Commander plus its RTT telnet server. Channel 0 only."""

    name = "rtt-telnet"

    def __init__(self, device: str, speed_khz: int, channel: int,
                 serial_no: Optional[str] = None,
                 port: int = DEFAULT_TELNET_PORT,
                 log_path: Optional[str] = None) -> None:
        super().__init__()
        if channel != 0:
            raise SourceError(
                "the telnet backend can only read RTT channel 0; use the "
                "pylink backend for other channels"
            )

        argv = [
            "JLinkExe", "-NoGui", "1", "-ExitOnError", "1", "-AutoConnect", "1",
            "-Device", device, "-If", "SWD", "-Speed", str(speed_khz),
            "-RTTTelnetPort", str(port),
        ]
        if serial_no:
            argv += ["-SelectEmuBySN", str(serial_no)]

        self._log_path = log_path or os.path.join(
            tempfile.gettempdir(), "prx_bridge_jlinkexe.log")
        self._spawn(argv, self._log_path)

        self._sock = None
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            self._check_alive()
            try:
                self._sock = socket.create_connection(("127.0.0.1", port), 1.0)
                break
            except OSError:
                time.sleep(0.25)
        if self._sock is None:
            self.close()
            raise SourceError(
                f"could not reach the J-Link RTT telnet server on port {port}; "
                f"see {self._log_path}"
            )
        self._sock.setblocking(False)
        self._device = device
        self._port = port

    def read(self, timeout: float) -> bytes:
        ready, _, _ = select.select([self._sock], [], [], timeout)
        if not ready:
            self._check_alive()
            return b""
        try:
            data = self._sock.recv(65536)
        except BlockingIOError:
            return b""
        if data == b"":
            raise SourceError("the J-Link RTT telnet connection closed")
        return data

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        super().close()

    def describe(self) -> str:
        return f"{self.name} device={self._device} port={self._port}"


class RTTLoggerSource(_ChildProcessSource):
    """JLinkRTTLogger writing into a FIFO we drain."""

    name = "rtt-logger"

    def __init__(self, device: str, speed_khz: int, channel: int,
                 serial_no: Optional[str] = None,
                 log_path: Optional[str] = None) -> None:
        super().__init__()
        self._dir = tempfile.mkdtemp(prefix="prx_rtt_")
        self._fifo = os.path.join(self._dir, "rtt.fifo")
        os.mkfifo(self._fifo)

        argv = [
            "JLinkRTTLogger", "-Device", device, "-If", "SWD",
            "-Speed", str(speed_khz), "-RTTChannel", str(channel),
        ]
        if serial_no:
            argv += ["-USB", str(serial_no)]
        argv.append(self._fifo)

        self._log_path = log_path or os.path.join(
            tempfile.gettempdir(), "prx_bridge_rttlogger.log")
        self._spawn(argv, self._log_path)

        # Opening the read end non-blocking succeeds before the writer appears.
        self._fd = os.open(self._fifo, os.O_RDONLY | os.O_NONBLOCK)
        self._device = device
        self._channel = channel

    def read(self, timeout: float) -> bytes:
        ready, _, _ = select.select([self._fd], [], [], timeout)
        if not ready:
            self._check_alive()
            return b""
        try:
            return os.read(self._fd, 65536)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                return b""
            raise

    def close(self) -> None:
        try:
            os.close(self._fd)
        except (OSError, AttributeError):
            pass
        super().close()
        shutil.rmtree(self._dir, ignore_errors=True)

    def describe(self) -> str:
        return f"{self.name} device={self._device} channel={self._channel}"


# ---------------------------------------------------------------------------
# Non-RTT sources
# ---------------------------------------------------------------------------
class SerialSource(ByteSource):
    name = "serial"

    def __init__(self, port: str, baud: int = 1000000) -> None:
        try:
            import serial  # noqa: F401
        except ImportError as exc:
            raise SourceError(
                "pyserial is not installed (pip install pyserial)") from exc
        import serial

        self._port = port
        self._ser = serial.Serial(port, baud, timeout=0)

    def read(self, timeout: float) -> bytes:
        ready, _, _ = select.select([self._ser.fileno()], [], [], timeout)
        if not ready:
            return b""
        return self._ser.read(65536)

    def close(self) -> None:
        self._ser.close()

    def describe(self) -> str:
        return f"{self.name} {self._port}"


class FileSource(ByteSource):
    """Replay a raw capture written by --raw-capture."""

    name = "file"

    def __init__(self, path: str, realtime: bool = False,
                 bytes_per_second: float = 64000.0) -> None:
        self._path = path
        self._fh = open(path, "rb")
        self._realtime = realtime
        self._chunk = max(64, int(bytes_per_second / 100.0))
        self.exhausted = False

    def read(self, timeout: float) -> bytes:
        if self._realtime:
            time.sleep(min(timeout, 0.01))
        data = self._fh.read(self._chunk if self._realtime else 65536)
        if not data:
            self.exhausted = True
        return data

    def close(self) -> None:
        self._fh.close()

    def describe(self) -> str:
        return f"{self.name} {self._path}"


class SimulatedSource(ByteSource):
    """Synthetic PRX stream, for exercising the pipeline without hardware.

    Reproduces the real timing: two pipes half an interval apart, each polling
    once per interval, with a configurable independent loss probability and a
    summary record at the same rate the firmware emits one.
    """

    name = "sim"

    def __init__(self, loss_rate: float = 0.01, jitter_us: float = 8.0,
                 latency_us: float = 70.0, seed: Optional[int] = None,
                 summary_period_s: float = 0.1) -> None:
        self._rng = random.Random(seed)
        self._loss = loss_rate
        self._jitter = jitter_us
        self._latency = latency_us
        self._summary_period_us = summary_period_s * 1e6

        self._t0_mono = time.monotonic()
        self._prx_epoch = self._rng.randrange(0, 1 << 32)
        self._tx_epoch = [self._rng.randrange(0, 1 << 32) for _ in range(NUM_PIPES)]
        self._next_slot = [0, TX_INTERVAL_US // 2]
        self._seq = [0] * NUM_PIPES
        self._rx_count = [0] * NUM_PIPES
        self._missed = [0] * NUM_PIPES
        self._summary_seq = 0
        self._next_summary_us = self._summary_period_us
        self._contact = [0] * NUM_PIPES

    def read(self, timeout: float) -> bytes:
        time.sleep(min(timeout, 0.005))
        now_us = (time.monotonic() - self._t0_mono) * 1e6
        out = bytearray()

        while True:
            pipe = min(range(NUM_PIPES), key=lambda p: self._next_slot[p])
            slot = self._next_slot[pipe]
            if slot > now_us:
                break
            self._next_slot[pipe] = slot + TX_INTERVAL_US

            seq = self._seq[pipe]
            self._seq[pipe] = (seq + 1) & 0xFFFF
            if self._rng.random() < self._loss:
                self._missed[pipe] += 1
                continue

            self._rx_count[pipe] += 1
            if self._rng.random() < 0.002:
                self._contact[pipe] ^= 0x01

            jitter = self._rng.gauss(0.0, self._jitter)
            t_rx = int(self._prx_epoch + slot + self._latency + max(0.0, jitter))
            t_tx = int(self._tx_epoch[pipe] + slot)
            out += encode_packet_record(PacketRecord(
                pipe=pipe, seq=seq, t_rx_us=t_rx & 0xFFFFFFFF,
                t_tx_us=t_tx & 0xFFFFFFFF, dropped=0,
                contact=self._contact[pipe],
            ))

        while self._next_summary_us <= now_us:
            out += encode_summary_record(SummaryRecord(
                summary_seq=self._summary_seq & 0xFFFF,
                t_us=int(self._prx_epoch + self._next_summary_us) & 0xFFFFFFFF,
                rx_count=tuple(self._rx_count),
                missed_gap=tuple(self._missed),
                missed_seq=tuple(self._missed),
                dropped_records=0,
                resync_count=0,
            ))
            self._summary_seq += 1
            self._next_summary_us += self._summary_period_us

        return bytes(out)

    def describe(self) -> str:
        return f"{self.name} loss={self._loss:.4f}"


# ---------------------------------------------------------------------------
def open_source(args) -> ByteSource:
    """Build the source the command line asked for, with RTT auto-selection."""
    spec = args.source

    if spec == "sim":
        return SimulatedSource(loss_rate=args.sim_loss, seed=args.sim_seed)
    if spec.startswith("file:"):
        return FileSource(spec[len("file:"):], realtime=args.replay_realtime)
    if spec.startswith("serial:"):
        return SerialSource(spec[len("serial:"):], args.baud)
    if spec != "rtt":
        raise SourceError(f"unknown source '{spec}'")

    backends = ["pylink", "telnet", "rttlogger"]
    if args.rtt_backend != "auto":
        backends = [args.rtt_backend]

    errors = []
    for backend in backends:
        try:
            if backend == "pylink":
                return PylinkRTTSource(args.jlink_device, args.jlink_speed,
                                       args.rtt_channel, args.jlink_serial)
            if backend == "telnet":
                return TelnetRTTSource(args.jlink_device, args.jlink_speed,
                                       args.rtt_channel, args.jlink_serial,
                                       args.telnet_port)
            if backend == "rttlogger":
                return RTTLoggerSource(args.jlink_device, args.jlink_speed,
                                       args.rtt_channel, args.jlink_serial)
            raise SourceError(f"unknown RTT backend '{backend}'")
        except Exception as exc:  # noqa: BLE001 - report and try the next one
            errors.append(f"  {backend}: {exc}")

    raise SourceError("no usable RTT backend:\n" + "\n".join(errors))
