#!/usr/bin/env python3
"""Measure virtual CAN loss/latency; virtual bus only, not hardware results."""
from __future__ import annotations
import argparse
import collections
import threading
import time
import sys
from pathlib import Path
import can
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from imu_can.codec import ImuCodec

FLOOD_HZ = 2000


class Collector(can.Listener):
    def __init__(self, expected, lock, stats):
        self.expected, self.lock, self.stats = expected, lock, stats
    def on_message_received(self, msg):
        if msg.arbitration_id not in (0x100, 0x101, 0x102, 0x103):
            return
        with self.lock:
            self.stats["received"] += 1
            if msg.arbitration_id == 0x100:
                times = self.expected.get((msg.arbitration_id, bytes(msg.data)))
                if times:
                    self.stats["latencies"].append(time.monotonic() - times.popleft())


def run_trial(label: str, duration: float, channel: str, output: Path, flooded: bool):
    output.mkdir(parents=True, exist_ok=True)
    tx = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
    rx = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
    expected, lock = collections.defaultdict(collections.deque), threading.Lock()
    stats = {"sent": 0, "received": 0, "latencies": [], "flood": 0}
    logger = can.Logger(str(output / f"{label}.log"))
    notifier = can.Notifier(rx, [logger, Collector(expected, lock, stats)])
    codec = ImuCodec()
    started = time.monotonic()
    next_imu, next_status = started, started
    stop = threading.Event()
    flood_bus = can.Bus(interface="virtual", channel=channel, receive_own_messages=False) if flooded else None

    def flood():
        # 2,000 frames/s is about half of a 500 kbit/s bus of 8-byte classic frames (111-135 bits each).
        # An unthrottled Python sender only measures how far the receiver queue falls behind.
        msg = can.Message(arbitration_id=0x010, data=b"flood123", is_extended_id=False)
        next_burst = time.monotonic()
        while not stop.is_set():
            for _ in range(FLOOD_HZ // 100):
                flood_bus.send(msg)
            stats["flood"] += FLOOD_HZ // 100
            next_burst += 0.01
            time.sleep(max(0.0, next_burst - time.monotonic()))

    thread = threading.Thread(target=flood, daemon=True) if flooded else None
    if thread:
        thread.start()
    try:
        while time.monotonic() - started < duration:
            now = time.monotonic()
            if now >= next_imu:
                msg = codec.encode("IMU_QUAT", {"Q_W": 1.0, "Q_X": 0.0, "Q_Y": 0.0, "Q_Z": 0.0})
                with lock:
                    expected[(msg.arbitration_id, bytes(msg.data))].append(now)
                    stats["sent"] += 1
                tx.send(msg)
                gyro_msg = codec.encode("IMU_GYRO", {"G_X": 0.0, "G_Y": 0.0, "G_Z": 0.5})
                accel_msg = codec.encode("IMU_ACCEL", {"A_X": 0.0, "A_Y": 0.0, "A_Z": 9.81})
                with lock:
                    stats["sent"] += 2
                tx.send(gyro_msg)
                tx.send(accel_msg)
                next_imu += 0.01
            if now >= next_status:
                tx.send(codec.encode("IMU_STATUS", {"CAL_SYS": 3, "CAL_GYRO": 3, "CAL_ACCEL": 3,
                    "CAL_MAG": 3, "Mode": 12, "Error": 0, "Uptime_ms": int((now-started)*1000)}))
                with lock:
                    stats["sent"] += 1
                next_status += 0.1
            time.sleep(0.0005)
    finally:
        stop.set()
        if thread:
            thread.join(timeout=1)
        time.sleep(0.1)
        notifier.stop()
        logger.stop()
        tx.shutdown()
        rx.shutdown()
        if flood_bus:
            flood_bus.shutdown()
    sent, received = stats["sent"], stats["received"]
    losses = max(0, sent - received) / sent * 100 if sent else 0.0
    latency_ms = sorted(v * 1000 for v in stats["latencies"])
    def percentile(p):
        return latency_ms[min(len(latency_ms)-1, int((len(latency_ms)-1)*p))] if latency_ms else float("nan")
    result = {"label": label, "sent": sent, "received": received, "loss_pct": losses,
              "latency_p50_ms": percentile(0.50), "latency_p99_ms": percentile(0.99),
              "flood_hz": stats["flood"] / duration}
    print(f"{label}: sent={sent} received={received} loss={losses:.4f}% flood={result['flood_hz']:.0f}/s "
          f"latency_p50={result['latency_p50_ms']:.3f}ms latency_p99={result['latency_p99_ms']:.3f}ms")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=60.0, help="seconds per run (default 60)")
    parser.add_argument("--channel", default="imu-measure")
    parser.add_argument("--output", type=Path, default=Path("results"))
    args = parser.parse_args()
    run_trial("idle", args.duration, args.channel, args.output, False)
    run_trial("flooded", args.duration, args.channel + "-flood", args.output, True)

if __name__ == "__main__":
    main()
