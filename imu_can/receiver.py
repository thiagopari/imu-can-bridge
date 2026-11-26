"""Bus-independent validation and publication gate; virtual bus only, not yet run on hardware."""
import time
import can
from .codec import ImuCodec, FrameValidationError
from .health import HealthMonitor, HealthState


class ImuReceiver:
    def __init__(self):
        self.codec = ImuCodec()
        self.health = HealthMonitor()
        self.last_signals = {}
        self._arrived = {}
        self.last_frame_name = None
        self.last_error_reason = None
        self.last_heartbeat_time = None

    def ingest(self, frame):
        try:
            decoded = self.codec.decode(frame)
        except KeyError:
            self.health.foreign_frames += 1
            return None
        except FrameValidationError as exc:
            self.health.bad_frame()
            self.last_error_reason = exc.reason
            return None
        self.health.good_frame()
        self.last_error_reason = None
        if decoded.lost:
            self.health.counter_gaps += 1
            self.health.lost_frames += decoded.lost
        self.last_frame_name = decoded.name
        now = time.monotonic()
        if decoded.name == "IMU_STATUS":
            self.health.heartbeat()
            self.last_heartbeat_time = now
        elif decoded.name in ("IMU_GYRO", "IMU_ACCEL"):
            self.last_signals[decoded.name] = decoded.signals
            self._arrived[decoded.name] = now
        elif decoded.name == "IMU_QUAT":
            # The sender transmits the quaternion last in each 10 ms cycle, so it closes the set.
            # ponytail: assumes FIFO transmit order; a controller that reorders queued frames by ID
            # would send 0x100 first, and the trigger would have to move to IMU_ACCEL.
            self.last_signals[decoded.name] = decoded.signals
            required = ("IMU_GYRO", "IMU_ACCEL")
            if (self.health.may_publish and all(n in self._arrived for n in required)
                    and max(abs(now - self._arrived[n]) for n in required) <= 0.025):
                import math
                sample = dict(decoded.signals)
                for name in required:
                    sample.update(self.last_signals[name])
                norm = math.sqrt(sum(sample[k] ** 2 for k in ("Q_W", "Q_X", "Q_Y", "Q_Z")))
                if norm < 0.5:
                    return None
                for key in ("Q_W", "Q_X", "Q_Y", "Q_Z"):
                    sample[key] /= norm
                return sample
        return None

    def poll(self, bus):
        """Drain currently available frames. Return produced samples; API failures set BUS_ERROR."""
        produced = []
        try:
            while True:
                frame = bus.recv(timeout=0.0)
                if frame is None:
                    break
                sample = self.ingest(frame)
                if sample is not None:
                    produced.append(sample)
        except can.CanOperationError:
            self.health.bus_error()
            self.last_signals.clear()
            self._arrived.clear()
        return produced

    def tick(self, missed=1):
        self.health.tick(missed)
        if self.health.state in (HealthState.STALE, HealthState.BUS_ERROR):
            self.last_signals.clear()
            self._arrived.clear()

    def bus_error(self):
        self.health.bus_error()
        self.last_signals.clear()
        self._arrived.clear()

    def may_publish(self):
        return self.health.state == HealthState.OK
