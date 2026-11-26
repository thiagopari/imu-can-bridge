"""DBC-backed CAN codec. Virtual bus only, not yet run on hardware."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cantools

DBC_PATH = Path(__file__).resolve().parents[1] / "dbc" / "imu.dbc"
DB = cantools.database.load_file(str(DBC_PATH))


class FrameValidationError(ValueError):
    def __init__(self, reason: str, *, counter_gap: bool = False, repeat: bool = False):
        super().__init__(reason)
        self.reason = reason
        self.counter_gap = counter_gap
        self.repeat = repeat


def crc8_j1850(data: bytes) -> int:
    """CRC-8/SAE-J1850 (poly 0x1D, init/xorout 0xFF, non-reflected)."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


@dataclass(frozen=True)
class DecodedFrame:
    name: str
    signals: dict[str, Any]
    counter: int
    lost: int = 0


class ImuCodec:
    """Encode/decode IMU DBC frames and enforce CRC plus per-ID counters."""

    def __init__(self) -> None:
        self._tx_counters: dict[int, int] = {}
        self._rx_counters: dict[int, int] = {}

    def encode(self, name: str, signals: dict[str, Any], *, counter: int | None = None):
        import can

        msg = DB.get_message_by_name(name)
        if counter is None:
            counter = self._tx_counters.get(msg.frame_id, -1) + 1
        counter &= 0xF
        values = dict(signals, Counter=counter, CRC=0)
        if any(signal.name == "Reserved" for signal in msg.signals):
            values["Reserved"] = 0
        raw = bytearray(msg.encode(values, scaling=True, strict=True))
        raw[-1] = crc8_j1850(raw[:-1])
        self._tx_counters[msg.frame_id] = counter
        return can.Message(arbitration_id=msg.frame_id, data=raw, is_extended_id=False, check=True)

    def decode(self, frame, *, check_counter: bool = True) -> DecodedFrame:
        if getattr(frame, "is_error_frame", False) or getattr(frame, "is_remote_frame", False):
            raise FrameValidationError("error or remote frame rejected")
        if getattr(frame, "is_extended_id", False):
            raise KeyError(frame.arbitration_id)  # 29-bit IDs are foreign traffic
        msg = DB.get_message_by_frame_id(frame.arbitration_id)
        if len(frame.data) != msg.length:
            raise FrameValidationError(f"wrong DLC for {msg.name}: {len(frame.data)} != {msg.length}")
        if getattr(frame, "is_fd", False):
            raise FrameValidationError("CAN FD frame rejected: classic CAN required")
        data = bytes(frame.data)
        if data[-1] != crc8_j1850(data[:-1]):
            raise FrameValidationError(f"bad CRC for {msg.name}")
        signals = msg.decode(data, decode_choices=False, scaling=True)
        count = int(signals["Counter"])
        prev = self._rx_counters.get(msg.frame_id)
        if check_counter and prev is not None:
            delta = (count - prev) & 0xF
            if delta == 0:
                raise FrameValidationError(f"repeated counter for {msg.name}: {count}", repeat=True)
            self._rx_counters[msg.frame_id] = count
            return DecodedFrame(msg.name, signals, count, max(0, delta - 1))
        self._rx_counters[msg.frame_id] = count
        return DecodedFrame(msg.name, signals, count)

    def reset_rx(self) -> None:
        self._rx_counters.clear()
