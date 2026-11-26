import os
import threading
import time
import can
from imu_can import sim_node
from imu_can.codec import ImuCodec
from imu_can.health import HealthState
from imu_can.receiver import ImuReceiver


def mk(codec, name, **override):
    values = {"IMU_QUAT": {"Q_W": 1., "Q_X": 0., "Q_Y": 0., "Q_Z": 0.},
              "IMU_GYRO": {"G_X": 0., "G_Y": 0., "G_Z": .5},
              "IMU_ACCEL": {"A_X": 0., "A_Y": 0., "A_Z": 9.81},
              "IMU_STATUS": {"CAL_SYS": 3, "CAL_GYRO": 3, "CAL_ACCEL": 3,
                             "CAL_MAG": 3, "Mode": 12, "Error": 0, "Uptime_ms": 1}}[name]
    values.update(override)
    return codec.encode(name, values)


def get_one(tx, rx, receiver, frame):
    tx.send(frame)
    return receiver.ingest(rx.recv(timeout=.5))


def ready(tx, rx, receiver, codec):
    get_one(tx, rx, receiver, mk(codec, "IMU_STATUS"))
    assert receiver.health.state == HealthState.OK


def send_sample(tx, rx, receiver, codec):
    get_one(tx, rx, receiver, mk(codec, "IMU_GYRO"))
    get_one(tx, rx, receiver, mk(codec, "IMU_ACCEL"))
    return get_one(tx, rx, receiver, mk(codec, "IMU_QUAT"))


def test_valid_positive_control(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec) is not None


def test_stale_clears_sensor_cache_and_gates_output(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec)
    receiver.tick(3)
    assert not receiver.last_signals
    assert send_sample(tx, rx, receiver, codec) is None
    assert receiver.health.state == HealthState.STALE


def test_wrong_dlc_and_fd_frames_rejected(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec)
    valid = mk(codec, "IMU_QUAT")
    short = can.Message(arbitration_id=valid.arbitration_id, data=valid.data[:7], is_extended_id=False)
    assert get_one(tx, rx, receiver, short) is None
    assert "wrong DLC" in receiver.last_error_reason
    fd = can.Message(arbitration_id=0x100, data=valid.data, is_extended_id=False, is_fd=True)
    # Inject directly: classic vcan devices correctly refuse transmission of FD frames.
    assert receiver.ingest(fd) is None
    assert "CAN FD" in receiver.last_error_reason
    assert receiver.health.bad_frames == 2
    assert receiver.health.counter_gaps == 0


def test_bad_crc_has_positive_control(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec)
    bad = mk(codec, "IMU_QUAT")
    bad.data[-1] ^= 0x80
    assert get_one(tx, rx, receiver, bad) is None
    assert receiver.health.bad_frames == 1 and receiver.health.counter_gaps == 0


def test_error_and_remote_frames_rejected_after_positive_control(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec)
    valid = mk(codec, "IMU_QUAT").data
    error = can.Message(arbitration_id=0x100, data=valid, is_extended_id=False, is_error_frame=True)
    remote = can.Message(arbitration_id=0x100, data=valid, is_extended_id=False, is_remote_frame=True)
    for frame in (error, remote):
        assert receiver.ingest(frame) is None
        assert "error or remote" in receiver.last_error_reason
    assert receiver.health.bad_frames == 2


def test_counter_skip_accepted_and_repeat_rejected(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    # Positive sample before the explicit skipped quaternion counter.
    assert send_sample(tx, rx, receiver, codec)
    skip = codec.encode("IMU_QUAT", {"Q_W": 1, "Q_X": 0, "Q_Y": 0, "Q_Z": 0}, counter=2)
    assert get_one(tx, rx, receiver, skip) is not None
    assert receiver.health.bad_frames == 0
    assert receiver.health.counter_gaps == 1 and receiver.health.lost_frames == 1
    repeat = codec.encode("IMU_QUAT", {"Q_W": 1, "Q_X": 0, "Q_Y": 0, "Q_Z": 0}, counter=2)
    assert get_one(tx, rx, receiver, repeat) is None
    assert receiver.health.bad_frames == 1


def test_low_quaternion_norm_is_suppressed_after_positive_control(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec)
    tiny = codec.encode("IMU_QUAT", {"Q_W": .1, "Q_X": .1, "Q_Y": .1, "Q_Z": .1})
    assert get_one(tx, rx, receiver, tiny) is None


def test_foreign_flood_does_not_disrupt_n_ordered_sample_sets(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    interface = "socketcan" if os.getenv("CAN_CHANNEL") else "virtual"
    channel = os.getenv("CAN_CHANNEL") or tx.channel_info.split()[-1]
    foreign = can.Bus(interface=interface, channel=channel, receive_own_messages=False)
    stop = threading.Event()
    def flood():
        # 2,000 frames/s, about half a 500 kbit/s bus; an unpaced loop overflows vcan0 socket buffers.
        msg = can.Message(arbitration_id=0x010, data=b"12345678", is_extended_id=False)
        while not stop.is_set():
            for _ in range(20):
                foreign.send(msg)
            time.sleep(.01)
    thread = threading.Thread(target=flood, daemon=True)
    thread.start()
    count, produced = 25, 0
    try:
        for _ in range(count):  # 100 Hz cycles, drained with poll() like the bridge timer
            tx.send(mk(codec, "IMU_GYRO")); tx.send(mk(codec, "IMU_ACCEL")); tx.send(mk(codec, "IMU_QUAT"))
            time.sleep(.01)
            produced += len(receiver.poll(rx))
    finally:
        stop.set(); thread.join(1); foreign.shutdown()
    assert produced == count
    assert receiver.health.bad_frames == receiver.health.counter_gaps == 0
    assert receiver.health.foreign_frames > 0


def test_poll_bus_error_then_valid_heartbeat_recovers(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    assert send_sample(tx, rx, receiver, codec)
    class BrokenBus:
        def recv(self, timeout=None):
            raise can.CanOperationError("injected bus-off")
    assert receiver.poll(BrokenBus()) == []
    assert receiver.health.state == HealthState.BUS_ERROR
    assert not receiver.last_signals
    assert get_one(tx, rx, receiver, mk(codec, "IMU_STATUS")) is None
    assert receiver.health.state == HealthState.OK


def test_extended_id_is_foreign_traffic(bus_pair):
    tx, rx = bus_pair
    receiver, codec = ImuReceiver(), ImuCodec()
    ready(tx, rx, receiver, codec)
    ext = can.Message(arbitration_id=0x100, data=mk(codec, "IMU_QUAT").data, is_extended_id=True)
    assert get_one(tx, rx, receiver, ext) is None
    assert receiver.health.foreign_frames == 1 and receiver.health.bad_frames == 0


def test_sim_cycle_pairs_frames_from_one_cycle():
    channel = f"imu-sim-{time.monotonic_ns()}"
    rx = can.Bus(interface="virtual", channel=channel, receive_own_messages=False)
    receiver = ImuReceiver()
    thread = threading.Thread(target=sim_node.run, args=(channel, "virtual", .3), daemon=True)
    thread.start()
    published, deadline = 0, time.monotonic() + .5
    try:
        while time.monotonic() < deadline:
            frame = rx.recv(timeout=.01)
            if frame is not None and receiver.ingest(frame) is not None:
                published += 1
                # The sim advances every per-ID counter once per cycle, so equal counters mean one cycle.
                counters = receiver.codec._rx_counters
                assert counters[0x100] == counters[0x101] == counters[0x102]
    finally:
        thread.join(1)
        rx.shutdown()
    assert published > 10
