"""Pure IMU bridge health state machine."""
from __future__ import annotations
from enum import Enum


class HealthState(str, Enum):
    OK = "OK"
    STALE = "STALE"
    BUS_ERROR = "BUS_ERROR"


class HealthMonitor:
    """Tracks heartbeat misses and invalid frames without ROS dependencies."""
    def __init__(self) -> None:
        self.state = HealthState.STALE
        self.missed_heartbeats = 3
        self.counter_gaps = 0
        self.bad_frames = 0
        self.valid_frames = 0
        self.lost_frames = 0
        self.foreign_frames = 0

    def heartbeat(self) -> None:
        self.missed_heartbeats = 0
        self.state = HealthState.OK

    def tick(self, missed: int = 1) -> None:
        if self.state == HealthState.BUS_ERROR:
            return
        self.missed_heartbeats += missed
        if self.missed_heartbeats >= 3:
            self.state = HealthState.STALE

    def bad_frame(self, *, counter_gap: bool = False) -> None:
        self.bad_frames += 1
        if counter_gap:
            self.counter_gaps += 1

    def good_frame(self) -> None:
        self.valid_frames += 1

    def bus_error(self) -> None:
        self.state = HealthState.BUS_ERROR

    @property
    def may_publish(self) -> bool:
        return self.state == HealthState.OK
