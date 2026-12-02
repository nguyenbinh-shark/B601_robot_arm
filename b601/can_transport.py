"""Safe SocketCAN and mock CAN transport with hard read-only TX guard."""

from collections import deque
from dataclasses import dataclass
import json
from pathlib import Path
import socket
import struct
import time
from typing import Iterable

from .robstride_can import encode_param_read

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
CAN_SFF_MASK = 0x000007FF
CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)

SOL_CAN_RAW = getattr(socket, "SOL_CAN_RAW", 101)
CAN_RAW_ERR_FILTER = getattr(socket, "CAN_RAW_ERR_FILTER", 2)
SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)


@dataclass(frozen=True)
class CanFrame:
    timestamp: float
    arbitration_id: int
    data: bytes
    is_extended: bool = True
    is_error: bool = False
    dlc: int | None = None

    def __post_init__(self):
        if self.dlc is None:
            object.__setattr__(self, "dlc", len(self.data))
        if not 0 <= self.dlc <= 8 or len(self.data) > 8:
            raise ValueError("CAN payload must be 0..8 bytes")
        if self.is_extended:
            if not 0 <= self.arbitration_id <= CAN_EFF_MASK:
                raise ValueError("29-bit extended CAN ID out of range")
        elif not 0 <= self.arbitration_id <= CAN_SFF_MASK:
            raise ValueError("11-bit standard CAN ID out of range")

    def to_raw_bytes(self) -> bytes:
        raw_id = self.arbitration_id
        if self.is_extended:
            raw_id |= CAN_EFF_FLAG
        if self.is_error:
            raw_id |= CAN_ERR_FLAG
        padded = bytes(self.data).ljust(8, b"\x00")
        return struct.pack(CAN_FRAME_FMT, raw_id, self.dlc, padded)

    @classmethod
    def from_raw_bytes(cls, raw: bytes, timestamp: float) -> "CanFrame":
        if len(raw) != CAN_FRAME_SIZE:
            raise ValueError(f"expected {CAN_FRAME_SIZE}-byte CAN frame, got {len(raw)}")
        raw_id, dlc, payload = struct.unpack(CAN_FRAME_FMT, raw)
        is_extended = bool(raw_id & CAN_EFF_FLAG)
        is_error = bool(raw_id & CAN_ERR_FLAG)
        mask = CAN_EFF_MASK if is_extended or is_error else CAN_SFF_MASK
        clean_dlc = min(int(dlc), 8)
        return cls(
            timestamp=float(timestamp),
            arbitration_id=int(raw_id & mask),
            data=payload[:clean_dlc],
            is_extended=is_extended,
            is_error=is_error,
            dlc=clean_dlc,
        )


def _extract_kernel_timestamp(ancdata) -> float | None:
    for level, ctype, cdata in ancdata:
        if level == socket.SOL_SOCKET and ctype == SO_TIMESTAMPNS and len(cdata) >= 16:
            sec, nsec = struct.unpack("=qq", cdata[:16])
            return float(sec) + float(nsec) * 1e-9
    return None


class SocketCanBus:
    """Linux SocketCAN raw socket with mandatory read-only protection by default."""

    def __init__(self, interface: str = "can0", *, read_only: bool = True, timeout: float = 0.05):
        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("Python socket module does not support AF_CAN on this host")
        self.interface = interface
        self.read_only = bool(read_only)
        self.timeout = float(timeout)
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self._sock.settimeout(self.timeout)
            try:
                self._sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
                self._has_ts = True
            except OSError:
                self._has_ts = False
            try:
                self._sock.setsockopt(SOL_CAN_RAW, CAN_RAW_ERR_FILTER, CAN_EFF_MASK)
            except OSError:
                pass
            self._sock.bind((self.interface,))
        except Exception:
            self._sock.close()
            raise

    def recv(self, timeout: float | None = None) -> CanFrame | None:
        if timeout is not None:
            self._sock.settimeout(float(timeout))
        try:
            if self._has_ts:
                raw, ancdata, _flags, _addr = self._sock.recvmsg(CAN_FRAME_SIZE, 128)
                ts = _extract_kernel_timestamp(ancdata)
                if ts is None:
                    ts = time.monotonic()
            else:
                raw = self._sock.recv(CAN_FRAME_SIZE)
                ts = time.monotonic()
        except (BlockingIOError, TimeoutError):
            return None
        finally:
            if timeout is not None:
                self._sock.settimeout(self.timeout)
        return CanFrame.from_raw_bytes(raw, ts)

    def send(self, frame: CanFrame) -> None:
        if self.read_only:
            raise PermissionError("CAN bus is opened in read-only mode; transmission blocked")
        self._sock.send(frame.to_raw_bytes())

    def request_position(self, motor_id: int, host_id: int) -> None:
        """Query the mechanical encoder without granting access to general CAN TX."""
        arb_id, data = encode_param_read(motor_id, 0x7019, host_id)
        frame = CanFrame(time.monotonic(), arb_id, data)
        self._sock.send(frame.to_raw_bytes())

    def close(self) -> None:
        self._sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()


class MockCanBus:
    """In-memory CAN bus for unit tests and offline replay with identical TX guard."""

    def __init__(self, frames: Iterable[CanFrame] = (), *, read_only: bool = True):
        self.read_only = bool(read_only)
        self.rx_queue = deque(frames)
        self.tx_log: list[CanFrame] = []
        self.closed = False

    def recv(self, timeout: float | None = None) -> CanFrame | None:
        if self.closed:
            raise RuntimeError("bus is closed")
        if not self.rx_queue:
            return None
        return self.rx_queue.popleft()

    def send(self, frame: CanFrame) -> None:
        if self.closed:
            raise RuntimeError("bus is closed")
        if self.read_only:
            raise PermissionError("CAN bus is opened in read-only mode; transmission blocked")
        self.tx_log.append(frame)

    def close(self) -> None:
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()


def write_capture_frame(stream, frame: CanFrame) -> None:
    record = {
        "t": frame.timestamp,
        "id": frame.arbitration_id,
        "ext": frame.is_extended,
        "err": frame.is_error,
        "dlc": frame.dlc,
        "data": frame.data.hex(),
    }
    stream.write(json.dumps(record, separators=(",", ":")) + "\n")


def iter_capture_frames(path: Path):
    with Path(path).open("r", encoding="utf-8") as handle:
        for line in handle:
            stripped = line.strip()
            if not stripped:
                continue
            item = json.loads(stripped)
            yield CanFrame(
                timestamp=float(item["t"]),
                arbitration_id=int(item["id"]),
                data=bytes.fromhex(item["data"]),
                is_extended=bool(item.get("ext", True)),
                is_error=bool(item.get("err", False)),
                dlc=int(item["dlc"]) if "dlc" in item else None,
            )
