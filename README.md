# IMU over CAN bridge (virtual bus)

This repository implements the Raspberry Pi side of a BNO055-to-CAN bridge, plus a synthetic ESP32-side sender. It provides a DBC, frame validation, health tracking, a ROS 2 Jazzy publisher, fault tests, and a virtual-bus measurement tool.

**Scope: virtual bus only, not yet run on hardware.** There is no hardware here, and no hardware CAN results are claimed.

## Protocol

`dbc/imu.dbc` defines four classic CAN 2.0A frames. Each is 8 bytes and carries a 4-bit rolling counter and CRC-8/SAE-J1850 (poly `0x1D`, init/xorout `0xFF`) over all bytes preceding the CRC byte. Per-ID counter skips are accepted and counted as lost frames; repeats are rejected. Each 10 ms cycle sends `IMU_GYRO`, `IMU_ACCEL`, then `IMU_QUAT`, and the bridge publishes when the quaternion closes the cycle. The sender must keep that order: a CAN controller that reorders queued frames by ID would send `0x100` first and pair each quaternion with the previous cycle's rates.

| Frame | CAN ID | Rate | Values |
|---|---:|---:|---|
| `IMU_QUAT` | `0x100` | 100 Hz | w, x, y, z as signed 13-bit values at 0.00025, counter and CRC |
| `IMU_GYRO` | `0x101` | 100 Hz | x, y, z in rad/s at 1/900; signed int16 |
| `IMU_ACCEL` | `0x102` | 100 Hz | x, y, z in m/s² at 1/100; signed int16 |
| `IMU_STATUS` | `0x103` | 10 Hz | four 2-bit calibration levels, 4-bit mode, 4-bit error code, uptime ms |

Gyro source values are converted from the BNO055 angular-rate units to rad/s before quantization. Acceleration is expressed in SI units before quantization. The 310 frames/s schedule (three 100 Hz frames plus one 10 Hz heartbeat) uses roughly 8% of a 500 kbit/s bus at about 130 transmitted bits per 8-byte classic frame, before retransmissions.

## Run it

Python 3.12, `python-can` and `cantools` are needed; the ROS node needs ROS 2 Jazzy. The venv uses system site packages so that ROS's `rclpy` and `numpy` load in it:

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r requirements.txt
```

python-can's `virtual` interface connects buses inside one process only, so the tests, the ROS smoke test and `tools/measure.py` run in-process. To run the simulator and the bridge as two processes, use a vcan device (Linux, needs sudo; Ubuntu may need `linux-modules-extra-$(uname -r)`):

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
PYTHONPATH="$PWD" .venv/bin/python -m imu_can.sim_node --interface socketcan --channel vcan0
```

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR=/tmp/imu_can/ros_log
PYTHONPATH="$PWD:$PYTHONPATH" .venv/bin/python ros/imu_can_bridge.py --ros-args -p interface:=socketcan -p channel:=vcan0
```

ROS smoke test (bridge and a probe node in one process, virtual interface):

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH="$PWD:$PYTHONPATH" .venv/bin/python tests/ros_smoke.py
```

The node publishes `sensor_msgs/Imu` to `imu/data` and health diagnostics to `/diagnostics`. It drops frames with wrong DLC, CAN FD frames, bad CRC, repeats, and error/remote frames. Its CAN filters pass only the four standard IMU IDs; without filters, as in the fault suite, the receiver counts unknown and 29-bit IDs as foreign traffic. Output requires a valid heartbeat and gyro plus acceleration data no older than 25 ms. Quaternion values are normalized and norms below 0.5 are suppressed. Covariance diagonal parameters default to 0.01 rad² (orientation), 0.0009 (gyro), and 0.01 (acceleration), representative BNO055 datasheet accuracy defaults.

## Fault suite

Run locally on python-can's virtual interface:

```bash
.venv/bin/python -m pytest -q -o cache_dir=/tmp/imu-can-pytest-cache
```

Set `CAN_CHANNEL=vcan0` to select SocketCAN instead. The CI job configures a classic vcan0 device; local sandbox testing here used the virtual interface.

| Fault | Injection | Expected result |
|---|---|---|
| Node unplugged | Stop simulator; advance three heartbeat periods | `STALE`; a complete sample set publishes nothing |
| Wrong DLC or CAN FD | Send a valid frame cut to 7 bytes, or a valid 8-byte frame flagged FD | Bad-frame count increments; frame rejected |
| Error or remote frame | Flag a valid payload as an error or remote frame | Bad-frame count increments; frame rejected |
| Bad CRC | Flip a CRC bit | Bad-frame count increments; frame rejected |
| Counter skip | Advance the rolling counter by 2–15 | Accepted; counter-gap increments and `delta − 1` is added to lost frames |
| Counter repeat | Repeat the previous rolling counter | Bad-frame count increments; frame rejected |
| Foreign traffic flood | Third sender transmits ID `0x010` at 2,000 frames/s during 25 IMU cycles at 100 Hz | All 25 samples published; foreign-frame count increments |
| Extended ID | Send a valid IMU payload on 29-bit ID `0x100` | Counted as foreign traffic; not decoded |
| Bus off | Inject `can.CanOperationError` at the python-can API | `BUS_ERROR`, then `OK` on next valid heartbeat (API-injected, not a physical bus-off test) |

## Virtual-bus measurement

Run `tools/measure.py` for 60 seconds idle and 60 seconds with a third sender at 2,000 frames/s on ID `0x010`, about half the capacity of a 500 kbit/s bus of 8-byte classic frames. It prints frame loss and same-host monotonic latency p50/p99 and writes candump-format logs to ignored `results/`:

```bash
.venv/bin/python tools/measure.py
```

Measured values (**virtual bus, same host**) from this checkout:

| Condition | Frames sent / received | Loss | Latency p50 | Latency p99 |
|---|---:|---:|---:|---:|
| Idle, 60 s | 18,600 / 18,600 | 0% | 0.168 ms | 0.627 ms |
| 2,000 frame/s foreign flood, 60 s | 18,600 / 18,600 | 0% | 0.220 ms | 1.071 ms |

The virtual bus has no arbitration or bit timing, so these numbers cover the software path only. On a real bus, ID `0x010` wins arbitration over the IMU IDs and adds queueing delay that this measurement cannot show.
