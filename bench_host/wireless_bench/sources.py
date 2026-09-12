"""Byte sources for the PRX output stream.

The PRX is an nRF54L15DK attached to the robot computer over USB, so its
output comes back over SEGGER RTT. Three RTT backends are supported
because which one is usable depends on what is installed on the robot:

  pylink     the J-Link SDK through pylink-square. Lowest latency, reads any
             RTT channel, no subprocess. Preferred when importable.
  telnet     J-Link Commander with its RTT telnet server. No extra Python
             dependency, but it only serves RTT channel 0.
  rttlogger  JLinkRTTLogger writing into a FIFO. Last resort: it buffers, so
             lines arrive in bursts.

Plus three backends that need no hardware at all: a serial port, replay of a
raw capture, and a synthetic generator for dry runs.
"""

from __future__ import annotations

import ctypes
import errno
import os
import random
import select
import shutil
import signal
import socket
import subprocess
import tempfile
import time
from typing import Optional

from .gapstream import NUM_PIPES, TX_INTERVAL_US, GapSample, format_gap_line

DEFAULT_DEVICE = "nRF54L15_M33"
DEFAULT_SPEED_KHZ = 8000
DEFAULT_TELNET_PORT = 19021


class SourceError(RuntimeError):
    pass


class ByteSource:
    name = "base"
    # False when the source delivers faster than real time, which makes any
    # comparison against the host clock meaningless.
    realtime = True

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


def _die_with_parent():
    """Ask the kernel to SIGTERM this child when its parent goes away.

    Normal teardown kills the J-Link process, but it cannot run if the bridge
    itself is SIGKILLed or its terminal disappears. The orphan then keeps both
    the debug probe and the telnet port, and every later run fails at startup
    with a connection that closes immediately. Seen on the robot, where a
    JLinkExe from a killed session blocked the next three attempts.
    """
    try:
        libc = ctypes.CDLL("libc.so.6", use_errno=True)
        libc.prctl(1, signal.SIGTERM)   # PR_SET_PDEATHSIG
    except Exception:  # noqa: BLE001 - best effort, never block the spawn
        pass


def _port_holder(port: int) -> Optional[str]:
    """Describe whatever is already listening on the RTT telnet port."""
    try:
        with socket.socket() as probe:
            probe.settimeout(0.5)
            if probe.connect_ex(("127.0.0.1", port)) != 0:
                return None
    except OSError:
        return None
    try:
        out = subprocess.run(["ss", "-ltnp"], capture_output=True, text=True,
                             timeout=3).stdout
        for line in out.splitlines():
            if f":{port} " in line and "pid=" in line:
                return line.split("users:")[-1].strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return "another process"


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
            preexec_fn=_die_with_parent,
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

        holder = _port_holder(port)
        if holder is not None:
            raise SourceError(
                f"port {port} is already held by {holder}. That is almost "
                "certainly a J-Link left behind by an earlier run, and it still "
                "owns the debug probe. Kill it (pkill JLinkExe) and try again.")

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
        self._pending = b""
        self._settle()

    def _settle(self) -> None:
        """Confirm the target really attached before calling this usable.

        The telnet server comes up as soon as J-Link Commander starts, so
        connecting to it proves nothing: on a failed SWD attach the process
        exits a moment later and takes the connection with it. Waiting for
        actual target output turns that into a construction failure, which the
        caller can retry, instead of a read failure part way into a run.
        """
        banner_allowance = 512
        deadline = time.monotonic() + 8.0
        received = bytearray()

        while time.monotonic() < deadline:
            if self._proc is not None and self._proc.poll() is not None:
                self.close()
                raise SourceError(
                    "J-Link exited right after connecting, which means it "
                    f"could not attach to the target; see {self._log_path}")
            ready, _, _ = select.select([self._sock], [], [], 0.25)
            if not ready:
                continue
            try:
                chunk = self._sock.recv(65536)
            except BlockingIOError:
                continue
            if chunk == b"":
                self.close()
                raise SourceError(
                    "the J-Link RTT telnet connection closed during startup; "
                    f"see {self._log_path}")
            received += chunk
            if len(received) > banner_allowance:
                self._pending = bytes(received)
                return

        self._pending = bytes(received)
        if not received:
            self.close()
            raise SourceError(
                "connected to the RTT telnet server but the target sent "
                f"nothing; see {self._log_path}")

    def read(self, timeout: float) -> bytes:
        if self._pending:
            data, self._pending = self._pending, b""
            return data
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
        self.realtime = realtime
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
    """Synthetic receiver output, for exercising the pipeline without hardware.

    Reproduces what the firmware prints: the receiver keeps a last_time PER
    PIPE, so a pipe-N line carries the microseconds since pipe N's OWN previous
    packet. A healthy pair therefore prints 500 on every line whichever pipe it
    is on, and a sensor that drops a poll prints 1000 on its next line without
    disturbing the other.
    """

    name = "sim"

    def __init__(self, loss_rate: float = 0.01, jitter_us: float = 4.0,
                 seed: Optional[int] = None, transmitters: int = 2,
                 emit_pipe: bool = True,
                 interval_us: int = TX_INTERVAL_US) -> None:
        self._interval = interval_us
        self._rng = random.Random(seed)
        self._loss = loss_rate
        self._jitter = jitter_us
        self._emit_pipe = emit_pipe
        self._transmitters = max(1, min(transmitters, 4))

        self._t0_mono = time.monotonic()
        step = self._interval / self._transmitters
        self._next_slot = [i * step for i in range(self._transmitters)]
        self._pipe_last: dict = {}

    def read(self, timeout: float) -> bytes:
        time.sleep(min(timeout, 0.005))
        now_us = (time.monotonic() - self._t0_mono) * 1e6
        out = bytearray()

        while True:
            pipe = min(range(self._transmitters), key=lambda p: self._next_slot[p])
            slot = self._next_slot[pipe]
            if slot > now_us:
                break
            self._next_slot[pipe] = slot + self._interval

            if self._rng.random() < self._loss:
                continue

            t_rx = slot + abs(self._rng.gauss(0.0, self._jitter))
            previous = self._pipe_last.get(pipe)
            if previous is None:
                # The firmware's first line on a pipe is measured from a counter
                # that started at zero, so it is a huge meaningless number.
                self._pipe_last[pipe] = t_rx
                out += format_gap_line(GapSample(
                    int(t_rx) + 1_000_000, pipe if self._emit_pipe else -1))
                continue

            gap = int(round(t_rx - previous))
            self._pipe_last[pipe] = t_rx
            out += format_gap_line(
                GapSample(gap, pipe if self._emit_pipe else -1))

        return bytes(out)

    def describe(self) -> str:
        return (f"{self.name} loss={self._loss:.4f} "
                f"transmitters={self._transmitters} every {self._interval} us"
                + ("" if self._emit_pipe else ", no pipe ids"))


# ---------------------------------------------------------------------------
def source_is_realtime(args) -> bool:
    """Whether the configured source delivers at the pace the receiver ran."""
    spec = args.source
    if spec.startswith("file:"):
        return bool(getattr(args, "replay_realtime", False))
    return True


def open_source(args) -> ByteSource:
    """Build the source the command line asked for, with RTT auto-selection."""
    spec = args.source

    if spec == "sim":
        return SimulatedSource(loss_rate=args.sim_loss, seed=args.sim_seed,
                               transmitters=max(1, args.sim_transmitters),
                               emit_pipe=args.sim_pipe_ids,
                               interval_us=getattr(args, "sim_interval_us",
                                                   TX_INTERVAL_US))
    if spec.startswith("file:"):
        return FileSource(spec[len("file:"):], realtime=args.replay_realtime)
    if spec.startswith("serial:"):
        return SerialSource(spec[len("serial:"):], args.baud)
    if spec != "rtt":
        raise SourceError(f"unknown source '{spec}'")

    backends = ["pylink", "telnet", "rttlogger"]
    if args.rtt_backend != "auto":
        backends = [args.rtt_backend]

    # Attaching to the target over SWD fails intermittently: observed roughly
    # one attempt in three on an nRF54L15DK that was otherwise healthy, with
    # the probe reporting "Could not connect to the target device" and
    # succeeding on the next try. Losing an experiment to that is not
    # acceptable, so each backend gets several attempts.
    attempts = max(1, getattr(args, "rtt_attach_retries", 3))
    errors = []
    for backend in backends:
        for attempt in range(attempts):
            try:
                return _open_rtt_backend(backend, args)
            except SourceError as exc:
                errors.append(f"  {backend} attempt {attempt + 1}: {exc}")
            except Exception as exc:  # noqa: BLE001
                errors.append(f"  {backend} attempt {attempt + 1}: {exc}")
            if attempt + 1 < attempts:
                time.sleep(1.0)

    raise SourceError("no usable RTT backend:\n" + "\n".join(errors))


def _open_rtt_backend(backend: str, args) -> ByteSource:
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
