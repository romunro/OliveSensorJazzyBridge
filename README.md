# OliveSensorJazzyBridge

A two-process C++ bridge that forwards an **Olive olixSense** IMU
`sensor_msgs/msg/Imu` stream from a **FastDDS** (ROS 2) domain into a
**Zenoh** domain, so ROS 2 nodes that speak Zenoh can consume the IMU without
the sensor itself needing Zenoh support.

## Why a two-process bridge?

The Olive olixSense-X1-PRO IMU publishes its `sensor_msgs/msg/Imu` topic over
**DDS** (FastDDS) on its own network domain. The robot controller, however,
runs on **ROS 2 with the Zenoh RMW** (`rmw_zenoh_cpp`). A single ROS 2 process
can only load one RMW implementation per process (`RMW_IMPLEMENTATION`), so the
bridge is split into two cooperating processes connected by a fixed-size
`AF_UNIX` datagram socket:

```
┌──────────────────┐    AF_UNIX SOCK_DGRAM     ┌───────────────────┐
│    imu_dds_rx    │    392-byte ImuPacket,    │    imu_zenoh_tx   │
│ rmw_fastrtps_cpp │  trivially copyable, no   │  rmw_zenoh_cpp    │
│                  │◀─────────────────────────▶│                   │
│  DDS domain N    │                           │  Zenoh domain M   │
└──────────────────┘                           └───────────────────┘
```

- **`imu_dds_rx`** subscribes to the IMU topic with `rmw_fastrtps_cpp`, stamps
  each sample with a receive timestamp and a monotonic sequence number, and
  writes it to the Unix socket as a raw `ImuPacket`.
- **`imu_zenoh_tx`** binds the socket, reads packets in a `poll()` loop,
  validates the magic/version, optionally restamps or overrides the `frame_id`,
  counts sequence gaps, and republishes `sensor_msgs/msg/Imu` with
  `rmw_zenoh_cpp`. It logs throughput, bridge-hop latency percentiles, and gap
  counts periodically.

## Repository layout

```
.
├── LICENSE
├── README.md
└── src/
    └── olive_imu_bridge/          # colcon package
        ├── CMakeLists.txt
        ├── package.xml
        ├── scripts/
        │   └── run_olive_imu_bridge.sh   # launcher (starts TX, then RX)
        └── src/
            ├── imu_packet.hpp     # shared wire format
            ├── imu_dds_rx.cpp     # DDS subscriber -> socket
            └── imu_zenoh_tx.cpp   # socket -> Zenoh publisher
```

## Requirements

- ROS 2 (tested on **Humble**)
- `rmw_fastrtps_cpp` (DDS side) and `rmw_zenoh_cpp` (Zenoh side)
- `sensor_msgs`
- A Zenoh router reachable by the controller (standard `rmw_zenoh` setup)

## Build

From the root of a colcon workspace that contains this package:

```bash
colcon build --packages-select olive_imu_bridge
source install/setup.bash
```

## Usage

The launcher starts the Zenoh TX process first (so the socket exists), waits
for the socket to appear, then starts the DDS RX process. Both are shut down
cleanly on `SIGINT`/`SIGTERM`.

```bash
export BASE_DIR=/path/to/your/workspace
RESTAMP=false \
INPUT_TOPIC=/olive/olixSense/x1/id001/imu \
OUTPUT_TOPIC=/olive/olixSense/x1/id001/imu \
DDS_DOMAIN_ID=10 \
ZENOH_DOMAIN_ID=201 \
  bash src/olive_imu_bridge/scripts/run_olive_imu_bridge.sh
```

### Launcher environment variables

| Variable | Default | Meaning |
|---|---|---|
| `BASE_DIR` | workspace path | Base directory for the socket + logs |
| `INPUT_TOPIC` | `/olive/olixSense/x1/id001/imu` | DDS topic the IMU publishes |
| `OUTPUT_TOPIC` | `/olive/olixSense/x1/id001/imu` | Zenoh topic republished |
| `DDS_DOMAIN_ID` | `10` | ROS domain of the IMU (FastDDS) |
| `ZENOH_DOMAIN_ID` | `201` | ROS domain republished on (Zenoh) |
| `SOCKET_PATH` | `${BASE_DIR}/olive_imu_bridge.sock` | AF_UNIX datagram socket |
| `ROS_LOG_DIR` | `${BASE_DIR}/ros_logs` | rclcpp log directory |
| `RX_RELIABILITY` | `best_effort` | QoS reliability of the DDS subscription |
| `TX_RELIABILITY` | `reliable` | QoS reliability of the Zenoh publisher |
| `RESTAMP` | `false` | Replace the IMU timestamp with the RX receive time |
| `FRAME_ID_OVERRIDE` | *(empty)* | Force `header.frame_id` |
| `STATS_PERIOD_SEC` | `5.0` | Stats logging period (`0` disables) |
| `CPU_PIN` | *(empty)* | `taskset` CPU list applied to both processes |
| `PUBLISH_RATE` | `200` | Olive IMU output rate in Hz (`1..1000`; e.g., `1000` for debugging) |
| `CONFIGURE_OLIVE` | `true` | Apply `PUBLISH_RATE` to `OLIVE_IMU_NODE` over DDS at startup |
| `DISABLE_OLIVE_FILTERS` | `true` | Zero Olive software low-pass/EMA/smoothing/deadband parameters at startup |
| `OLIVE_IMU_NODE` | `/olive_olixSense_id001_imu` | Target Olive ROS 2 node name for parameter configuration |

### Node parameters

Both nodes accept `socket_path`, `qos_reliability`, and `qos_depth` (default
depth `10`). The TX node additionally accepts `output_topic`, `restamp`,
`frame_id_override`, and `stats_period_sec`; the RX node accepts `input_topic`.

## Wire format (`ImuPacket`)

The two processes exchange a **fixed 392-byte, trivially copyable** struct
(`src/olive_imu_bridge/src/imu_packet.hpp`) over `SOCK_DGRAM`:

- `magic` (`0x4F4C4956`, `"OLIV"`) and `version` (`1`) for validation
- `seq` (monotonic, set by RX) and `rx_mono_ns` (RX receive time; used for
  restamp + hop statistics)
- `stamp_sec` / `stamp_nanosec` (the original `header.stamp`)
- `frame_id[64]`
- orientation `[4]` + covariance `[9]`, angular velocity `[3]` + covariance
  `[9]`, linear acceleration `[3]` + covariance `[9]` (all `double`)

Because the packet is trivially copyable, the RX side can `send()` it and the
TX side can `recv()` it with a single syscall each — no serialization and no
heap allocation in the hot path.

## Notes

- **`RESTAMP`** — set to `true` only when the IMU's clock is *not*
  time-synchronised (e.g. its NTP is broken and its stamps are stale). When the
  IMU clock is NTP-synced to the robot host, leave it `false` so the original
  sensor timestamp is preserved end-to-end (restamping hides real transport
  latency rather than removing clock skew).
- **QoS** — the DDS subscription defaults to `best_effort` (matching the IMU)
  and the Zenoh publisher to `reliable`. Adjust with `RX_RELIABILITY` /
  `TX_RELIABILITY`.
- **Stats** — the TX node logs `rate`, bridge-hop `p50/p99/max` (µs),
  `stamp_age` (`wall_now - header.stamp`, ms), and `seq_gaps` every
  `STATS_PERIOD_SEC`.

## Multi-sensor logger (`scripts/log_sensors.py`)

`scripts/log_sensors.py` logs the Olive IMU, Bertec AM6817 force plate, and
HRP-5P `LeftHandForceSensor` concurrently into CSV (default) or compressed NPZ
files plus a `metadata.json` summary, recording both `CLOCK_REALTIME`
(`rx_wall_ns`, NTP-aligned) and `CLOCK_MONOTONIC` (`rx_mono_ns`) per sample.

```bash
# All three sensors at 1 kHz (when mc_rtc is NOT running):
# 1) Build & start the read-only LeftHandForceSensor forwarder (on the robot PC hosting shm_iob)
make build-lh-ft
./bin/lh_ft_shm_udp --check                          # verify shm_iob size & sensorId 3
./bin/lh_ft_shm_udp --dest 127.0.0.1:50002           # use logger's IP if remote

# 2) Start the multi-sensor logger
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=10 \
  python3 scripts/log_sensors.py --bertec-mode serial --bertec-port /dev/ttyUSB0 --lh-mode udp --format npz

# Olive IMU (1 kHz over DDS) + Bertec (1 kHz UDP while mc_rtc runs)
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=10 \
  python3 scripts/log_sensors.py --bertec-mode udp --format csv
```

### HRP-5P `LeftHandForceSensor` definition (`isri-aist/hrp5p-iob`)

- `iob/HRP5P/HRP5P.conf`: `EcatForceSensor` `"Term LH (ATI EtherCAT F/T Sensor)"`,
  `sensorId 3`, `IOnet.period = 0.001` (**1000 Hz**).
- `iob/HRP5P/memmap.h`: System V shared memory `shm_iob`
  (`ftok("/etc/hosts", 'b')`, mode `0666`), field `state.force[3][6]`, updated
  every 1 kHz cycle in `TransListenerImpl::slaves2iob()`.
- Because `mc_rtc` / `hrpEC` only delivers one sample per control tick (200 Hz),
  capturing at 1000 Hz requires a small forwarder on the robot RT PC reading
  `shm_iob->state.force[3]` and sending 64-byte UDP packets (`<QQ6d`) to
  `--lh-udp` (default `127.0.0.1:50002`).

### UDP packet formats (little-endian)

- **Bertec (`--bertec-udp`, default `127.0.0.1:50001`)** — `<QQB7x6d8H` (88 B):
  `sample_count`, `timestamp_ns`, `seq`, 7 B pad, `Fx..Mz` (`double[6]`), raw ADC (`uint16[8]`).
- **LeftHandForceSensor (`--lh-udp`, default `127.0.0.1:50002`)** — `<QQ6d` (64 B):
  `frame`, `timestamp_ns`, `Fx..Mz` (`double[6]`).

## License

Apache-2.0 — see [`LICENSE`](LICENSE).