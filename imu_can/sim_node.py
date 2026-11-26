"""Synthetic ESP32-side sender for virtual-bus development; not hardware-tested."""
from __future__ import annotations
import argparse
import math
import time
import can
from .codec import ImuCodec


def send_signal(bus, codec: ImuCodec, name: str, values: dict) -> None:
    bus.send(codec.encode(name, values))


def run(channel: str = "imu-can", interface: str = "virtual", duration: float | None = None) -> None:
    bus = can.Bus(interface=interface, channel=channel, receive_own_messages=False)
    codec = ImuCodec()
    start = time.monotonic()
    next_imu = start
    next_status = start
    try:
        while duration is None or time.monotonic() - start < duration:
            now = time.monotonic()
            if now >= next_imu:
                t = now - start
                angle = 0.5 * t
                # Quaternion last: the receiver publishes when it closes the cycle.
                send_signal(bus, codec, "IMU_GYRO", {"G_X": 0.0, "G_Y": 0.0, "G_Z": 0.5})
                send_signal(bus, codec, "IMU_ACCEL", {"A_X": 0.0, "A_Y": 0.0, "A_Z": 9.81})
                send_signal(bus, codec, "IMU_QUAT", {
                    "Q_W": math.cos(angle / 2), "Q_X": 0.0,
                    "Q_Y": 0.0, "Q_Z": math.sin(angle / 2),
                })
                next_imu += 0.01
            if now >= next_status:
                send_signal(bus, codec, "IMU_STATUS", {
                    "CAL_SYS": 3, "CAL_GYRO": 3, "CAL_ACCEL": 3, "CAL_MAG": 3,
                    "Mode": 12, "Error": 0, "Uptime_ms": int((now - start) * 1000) & 0xFFFFFFFF,
                })
                next_status += 0.1
            time.sleep(min(0.001, max(0, next_imu - time.monotonic())))
    finally:
        bus.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default="imu-can")
    parser.add_argument("--interface", default="virtual")
    parser.add_argument("--duration", type=float)
    args = parser.parse_args()
    run(args.channel, args.interface, args.duration)
