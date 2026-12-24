#!/usr/bin/env python3
"""
High-rate multi-sensor logger for Olive IMU, Bertec AM6817, and HRP-5P LeftHandForceSensor.

Each sensor runs in its own thread and writes its own timestamped stream (CSV or NPZ)
alongside a metadata.json summary. Every sample records both CLOCK_REALTIME (wall_ns,
NTP-aligned with Olive IMU header.stamp and mc_rtc logs) and CLOCK_MONOTONIC (mono_ns,
immune to NTP slews for jitter/interval analysis).

Sensor sources and max rates:
  1. Olive IMU (/olive/olixSense/x1/id001/imu) - 1000 Hz via ROS 2 (DDS or Zenoh).
     Inherits RMW_IMPLEMENTATION and ROS_DOMAIN_ID from the environment.
  2. Bertec AM6817 force plate - 1000 Hz via:
       - serial: direct POSIX termios driver (1.5 Mbps, HDLC 0x7E framing) when
         mc_rtc's BertecForceSensorPlugin is NOT holding /dev/ttyUSB*.
       - udp:    receives 88-byte little-endian packets (<QQB7x6d8H) forwarded over
         localhost UDP while mc_rtc runs.
  3. HRP-5P LeftHandForceSensor - defined in isri-aist/hrp5p-iob:
       - iob/HRP5P/HRP5P.conf: EcatForceSensor "Term LH (ATI EtherCAT F/T Sensor)",
         sensorId=3, IOnet period=0.001 (1000 Hz).
       - iob/HRP5P/memmap.h: System V shm_iob (ftok("/etc/hosts", 'b'), mode 0666),
         state.force[3][6] updated every 1 kHz cycle in TransListenerImpl::slaves2iob().
     Supported modes:
       - udp:  receives 64-byte little-endian packets (<QQ6d) from a shm_iob forwarder.
       - ros2: subscribes to a geometry_msgs/msg/WrenchStamped topic.
       - none: skip live capture (align offline from mc_rtc .bin log).

UDP packet layouts (little-endian):
  BertecUdpPacket ("<QQB7x6d8H", 88 bytes):
    uint64 sample_count, uint64 timestamp_ns, uint8 seq, 7B pad,
    double[6] wrench (Fx, Fy, Fz, Mx, My, Mz), uint16[8] raw_adc
  WrenchUdpPacket ("<QQ6d", 64 bytes):
    uint64 frame, uint64 timestamp_ns,
    double[6] wrench (Fx, Fy, Fz, Mx, My, Mz)
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import select
import signal
import socket
import struct
import sys
import termios
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

# --- UDP wire formats -------------------------------------------------------

BERTEC_UDP_STRUCT = struct.Struct("<QQB7x6d8H")  # 88 bytes
WRENCH_UDP_STRUCT = struct.Struct("<QQ6d")       # 64 bytes

# --- Bertec AM6817 serial protocol constants --------------------------------

BERTEC_BAUD_RATE = termios.B1500000
BERTEC_SYNC_BYTE = 0x7E
BERTEC_ESC_BYTE = 0x7D
BERTEC_ESC_XOR = 0x20
BERTEC_PAYLOAD_SIZE = 17  # 1 seq + 8 * uint16 LE

BERTEC_CMD_STOP_PING = b"\x01"
BERTEC_CMD_GET_INFO = b"\x02"
BERTEC_CMD_GET_CALIBRATION = b"\x03"
BERTEC_CMD_START_STREAM = b"\x06\x00"


def _unescape_hdlc(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        b = data[i]
        if b == BERTEC_ESC_BYTE:
            if i + 1 >= n:
                return b""
            out.append(data[i + 1] ^ BERTEC_ESC_XOR)
            i += 2
        else:
            out.append(b)
            i += 1
    return bytes(out)


def _parse_bertec_calibration(text: str) -> tuple[str, list[list[float]]]:
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    model = ""
    matrix: list[list[float]] = []
    section = ""
    for line in lines[1:]:
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1].lower()
            continue
        if section == "calibration matrix":
            parts = line.split()
            if len(parts) == 9:
                matrix.append([float(x) for x in parts[1:]])
        elif section == "nameplate" and line.startswith("M "):
            model = line[2:].strip()
    if len(matrix) != 6:
        raise ValueError(f"Expected 6 Bertec calibration rows, got {len(matrix)}")
    return model, matrix


class BertecSerialReader:
    """Minimal POSIX termios reader for the Bertec AM6817-E amplifier."""

    def __init__(self, port: str = "/dev/ttyUSB0", timeout: float = 0.5) -> None:
        self.port = port
        self.timeout = timeout
        self._fd: Optional[int] = None
        self._rx_buf = bytearray()
        self.model = ""
        self.serial = ""
        self.sample_rate_hz = 1000
        self.matrix: Optional[list[list[float]]] = None
        self.baseline: list[float] = [32768.0] * 8

    @staticmethod
    def _is_bertec_tty(dev_path: str) -> bool:
        if not os.path.exists(dev_path):
            return False
        tty_name = os.path.basename(os.path.realpath(dev_path))
        sys_dev = os.path.join("/sys/class/tty", tty_name, "device")
        if not os.path.exists(sys_dev):
            sys_dev = os.path.join("/sys/bus/usb-serial/devices", tty_name)
        if not os.path.exists(sys_dev):
            return False
        cur = os.path.realpath(sys_dev)
        mfg = ""
        prod = ""
        for _ in range(5):
            for fname, is_mfg in (("manufacturer", True), ("product", False)):
                fpath = os.path.join(cur, fname)
                if os.path.isfile(fpath):
                    try:
                        with open(fpath, "r", encoding="utf-8", errors="ignore") as f:
                            val = f.read().strip().lower()
                        if is_mfg and not mfg:
                            mfg = val
                        elif not is_mfg and not prod:
                            prod = val
                    except OSError:
                        pass
            if mfg and prod:
                break
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
        return ("bertec" in mfg) or ("am68" in prod) or ("bertec" in prod)

    def _resolve_port(self) -> str:
        if self.port and self.port != "auto" and os.path.exists(self.port):
            if self._is_bertec_tty(self.port):
                return os.path.realpath(self.port)
            # Respect explicit path even if sysfs lookup doesn't match (e.g. symlink)
            return os.path.realpath(self.port)
        by_id = "/dev/serial/by-id"
        if os.path.isdir(by_id):
            for name in sorted(os.listdir(by_id)):
                low = name.lower()
                if "bertec" in low or "am68" in low:
                    return os.path.realpath(os.path.join(by_id, name))
        for name in sorted(os.listdir("/dev")):
            if name.startswith("ttyUSB"):
                cand = os.path.join("/dev", name)
                if self._is_bertec_tty(cand):
                    return cand
        return ""

    def open(self) -> None:
        resolved = self._resolve_port()
        if not resolved:
            raise RuntimeError("No Bertec AM6817 USB-serial device found")
        self.port = resolved
        fd = os.open(resolved, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = BERTEC_BAUD_RATE
        attrs[5] = BERTEC_BAUD_RATE
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        self._fd = fd
        time.sleep(0.05)
        self.stop_stream()

        # Read info
        os.write(fd, BERTEC_CMD_GET_INFO)
        resp = self._read_exact(24, self.timeout)
        if resp[0] != 0x01:
            raise RuntimeError(f"Unexpected get_info ACK: 0x{resp[0]:02x}")
        _fw, _ee, self.sample_rate_hz, _nch = struct.unpack("<HHHB", resp[1:8])
        self.serial = resp[8:24].rstrip(b"\x00").decode("ascii", errors="replace")

        # Read calibration
        self.stop_stream()
        os.write(fd, BERTEC_CMD_GET_CALIBRATION)
        cal_resp = self._read_exact(1025, 1.0)
        if cal_resp[0] != 0x01:
            raise RuntimeError(f"Unexpected get_calibration ACK: 0x{cal_resp[0]:02x}")
        text = cal_resp[1:].split(b"\x00", 1)[0].decode("ascii", errors="replace")
        self.model, self.matrix = _parse_bertec_calibration(text)

    def close(self) -> None:
        if self._fd is None:
            return
        try:
            self.stop_stream()
        except OSError:
            pass
        os.close(self._fd)
        self._fd = None
        self._rx_buf.clear()

    def _read_exact(self, n: int, timeout: float) -> bytes:
        assert self._fd is not None
        deadline = time.monotonic() + timeout
        while len(self._rx_buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"Bertec serial timeout waiting for {n} bytes")
            r, _, _ = select.select([self._fd], [], [], rem)
            if not r:
                continue
            chunk = os.read(self._fd, 4096)
            if chunk:
                self._rx_buf.extend(chunk)
        out = bytes(self._rx_buf[:n])
        del self._rx_buf[:n]
        return out

    def stop_stream(self) -> None:
        assert self._fd is not None
        os.write(self._fd, BERTEC_CMD_STOP_PING)
        time.sleep(0.02)
        termios.tcflush(self._fd, termios.TCIFLUSH)
        self._rx_buf.clear()

    def start_stream(self) -> None:
        assert self._fd is not None
        self.stop_stream()
        os.write(self._fd, BERTEC_CMD_START_STREAM)
        ack = self._read_exact(1, self.timeout)
        if ack[0] != 0x01:
            raise RuntimeError(f"Bertec start_stream failed, ACK=0x{ack[0]:02x}")

    def read_sample(self, stop_event: threading.Event) -> Optional[tuple[int, tuple[float, ...], tuple[int, ...]]]:
        assert self._fd is not None
        while not stop_event.is_set():
            start = self._rx_buf.find(BERTEC_SYNC_BYTE)
            end = self._rx_buf.find(BERTEC_SYNC_BYTE, start + 1) if start != -1 else -1
            if start == -1 or end == -1:
                if start > 0:
                    del self._rx_buf[:start]
                r, _, _ = select.select([self._fd], [], [], 0.05)
                if not r:
                    continue
                chunk = os.read(self._fd, 4096)
                if chunk:
                    self._rx_buf.extend(chunk)
                continue

            raw_frame = bytes(self._rx_buf[start + 1 : end])
            del self._rx_buf[:end]
            payload = _unescape_hdlc(raw_frame)
            if len(payload) != BERTEC_PAYLOAD_SIZE:
                continue
            seq = payload[0]
            raw = struct.unpack("<8H", payload[1:])
            if self.matrix is not None:
                delta = [raw[i] - self.baseline[i] for i in range(8)]
                w = tuple(sum(row[j] * delta[j] for j in range(8)) for row in self.matrix)
            else:
                w = (0.0,) * 6
            return seq, w, raw
        return None

    def tare(self, n_samples: int, stop_event: threading.Event) -> None:
        if n_samples <= 0:
            return
        self.start_stream()
        sums = [0.0] * 8
        got = 0
        try:
            while got < n_samples and not stop_event.is_set():
                sample = self.read_sample(stop_event)
                if sample is None:
                    break
                _, _, raw = sample
                for i in range(8):
                    sums[i] += raw[i]
                got += 1
        finally:
            self.stop_stream()
        if got > 0:
            self.baseline = [s / got for s in sums]


# --- Stats helpers ----------------------------------------------------------

@dataclass
class StreamStats:
    name: str
    total: int = 0
    drops: int = 0
    win_count: int = 0
    win_drops: int = 0
    stamp_ages_ms: list[float] = field(default_factory=list)
    lock: threading.Lock = field(default_factory=threading.Lock)

    def add(self, drop_inc: int = 0, stamp_age_ms: Optional[float] = None) -> None:
        with self.lock:
            self.total += 1
            self.win_count += 1
            if drop_inc > 0:
                self.drops += drop_inc
                self.win_drops += drop_inc
            if stamp_age_ms is not None and len(self.stamp_ages_ms) < 8192:
                self.stamp_ages_ms.append(stamp_age_ms)

    def snapshot_and_reset_window(self, dt_s: float) -> str:
        with self.lock:
            cnt = self.win_count
            drp = self.win_drops
            ages = self.stamp_ages_ms
            self.win_count = 0
            self.win_drops = 0
            self.stamp_ages_ms = []
        rate = cnt / dt_s if dt_s > 0 else 0.0
        line = f"{self.name}: rate={rate:6.1f} Hz | total={self.total} | drops={drp}"
        if ages:
            ages.sort()
            n = len(ages)
            p50 = ages[int(0.50 * (n - 1))]
            p99 = ages[int(0.99 * (n - 1))]
            mx = ages[-1]
            line += f" | stamp_age p50={p50:.2f} p99={p99:.2f} max={mx:.2f} ms"
        return line

    def summary(self) -> dict:
        with self.lock:
            return {"total_samples": self.total, "drops": self.drops}


# --- Stream writer abstraction ----------------------------------------------

class StreamRecorder:
    """Writes a single sensor stream to CSV (low memory) or buffers rows for NPZ."""

    def __init__(self, name: str, header: list[str], out_dir: Path, fmt: str) -> None:
        self.name = name
        self.header = header
        self.fmt = fmt
        self._csv_file = None
        self._writer = None
        self._rows: list[tuple] = []
        if fmt == "csv":
            path = out_dir / f"{name}.csv"
            self._csv_file = open(path, "w", newline="", buffering=1024 * 64)
            self._writer = csv.writer(self._csv_file)
            self._writer.writerow(header)

    def write(self, row: tuple) -> None:
        if self._writer is not None:
            self._writer.writerow(row)
        else:
            self._rows.append(row)

    def close(self) -> Optional[dict]:
        if self._csv_file is not None:
            self._csv_file.flush()
            self._csv_file.close()
            self._csv_file = None
            self._writer = None
            return None
        return {"header": self.header, "rows": self._rows}


def _save_npz(out_dir: Path, buffers: dict[str, dict]) -> Path:
    import numpy as np

    arrays: dict[str, np.ndarray] = {}
    for name, payload in buffers.items():
        header = payload["header"]
        rows = payload["rows"]
        if not rows:
            continue
        for col_idx, col_name in enumerate(header):
            col_vals = [r[col_idx] for r in rows]
            if isinstance(col_vals[0], str):
                arrays[f"{name}__{col_name}"] = np.array(col_vals, dtype=str)
            elif isinstance(col_vals[0], int):
                arrays[f"{name}__{col_name}"] = np.array(col_vals, dtype=np.int64)
            else:
                arrays[f"{name}__{col_name}"] = np.array(col_vals, dtype=np.float64)
    path = out_dir / "sensors.npz"
    np.savez_compressed(path, **arrays)
    return path


def _parse_host_port(spec: str) -> tuple[str, int]:
    host, port_s = spec.rsplit(":", 1)
    return host, int(port_s)


# --- Worker threads ---------------------------------------------------------

def _run_bertec_serial(
    args: argparse.Namespace,
    rec: StreamRecorder,
    stats: StreamStats,
    stop_event: threading.Event,
) -> None:
    reader = BertecSerialReader(args.bertec_port)
    try:
        reader.open()
        print(
            f"[bertec] Serial open: {reader.port} (model={reader.model}, "
            f"serial={reader.serial}, rate={reader.sample_rate_hz} Hz)",
            flush=True,
        )
        if args.bertec_tare > 0:
            print(f"[bertec] Taring ({args.bertec_tare} samples)...", flush=True)
            reader.tare(args.bertec_tare, stop_event)
        reader.start_stream()
        prev_seq: Optional[int] = None
        count = 0
        while not stop_event.is_set():
            sample = reader.read_sample(stop_event)
            if sample is None:
                break
            rx_wall_ns = time.time_ns()
            rx_mono_ns = time.monotonic_ns()
            seq, w, raw = sample
            drop_inc = 0
            if prev_seq is not None and ((prev_seq + 1) & 0xFF) != seq:
                drop_inc = (seq - prev_seq - 1) & 0xFF
            prev_seq = seq
            count += 1
            rec.write((rx_wall_ns, rx_mono_ns, rx_mono_ns, count, seq, *w, *raw))
            stats.add(drop_inc=drop_inc)
    except Exception as exc:
        print(f"[bertec] ERROR: {exc}", file=sys.stderr, flush=True)
    finally:
        reader.close()


def _run_bertec_udp(
    args: argparse.Namespace,
    rec: StreamRecorder,
    stats: StreamStats,
    stop_event: threading.Event,
) -> None:
    host, port = _parse_host_port(args.bertec_udp)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    sock.settimeout(0.1)
    print(f"[bertec] Listening UDP on {host}:{port} (88-byte <QQB7x6d8H)", flush=True)
    prev_seq: Optional[int] = None
    try:
        while not stop_event.is_set():
            try:
                data, _ = sock.recvfrom(256)
            except socket.timeout:
                continue
            if len(data) != BERTEC_UDP_STRUCT.size:
                continue
            rx_wall_ns = time.time_ns()
            rx_mono_ns = time.monotonic_ns()
            unpacked = BERTEC_UDP_STRUCT.unpack(data)
            sample_count = unpacked[0]
            sender_ts_ns = unpacked[1]
            seq = unpacked[2]
            wrench = unpacked[3:9]
            raw = unpacked[9:17]
            drop_inc = 0
            if prev_seq is not None and ((prev_seq + 1) & 0xFF) != seq:
                drop_inc = (seq - prev_seq - 1) & 0xFF
            prev_seq = seq
            rec.write((rx_wall_ns, rx_mono_ns, sender_ts_ns, sample_count, seq, *wrench, *raw))
            stats.add(drop_inc=drop_inc)
    finally:
        sock.close()


def _run_lh_udp(
    args: argparse.Namespace,
    rec: StreamRecorder,
    stats: StreamStats,
    stop_event: threading.Event,
) -> None:
    host, port = _parse_host_port(args.lh_udp)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    sock.settimeout(0.1)
    print(f"[lh_ft] Listening UDP on {host}:{port} (64-byte <QQ6d)", flush=True)
    prev_frame: Optional[int] = None
    try:
        while not stop_event.is_set():
            try:
                data, _ = sock.recvfrom(256)
            except socket.timeout:
                continue
            if len(data) != WRENCH_UDP_STRUCT.size:
                continue
            rx_wall_ns = time.time_ns()
            rx_mono_ns = time.monotonic_ns()
            unpacked = WRENCH_UDP_STRUCT.unpack(data)
            frame = unpacked[0]
            sender_ts_ns = unpacked[1]
            wrench = unpacked[2:8]
            drop_inc = 0
            if prev_frame is not None and frame > prev_frame + 1:
                drop_inc = frame - prev_frame - 1
            prev_frame = frame
            rec.write((rx_wall_ns, rx_mono_ns, sender_ts_ns, frame, *wrench))
            stats.add(drop_inc=drop_inc)
    finally:
        sock.close()


def _run_ros2_node(
    args: argparse.Namespace,
    imu_rec: Optional[StreamRecorder],
    imu_stats: Optional[StreamStats],
    lh_rec: Optional[StreamRecorder],
    lh_stats: Optional[StreamStats],
    stop_event: threading.Event,
) -> None:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    except ImportError as exc:
        print(f"[ros2] ERROR: rclpy not available ({exc}). Source your ROS 2 setup.bash.", file=sys.stderr, flush=True)
        return

    rclpy.init(args=None)
    node = Node("olive_multi_sensor_logger")

    def make_qos(reliability: str, depth: int) -> QoSProfile:
        rel = ReliabilityPolicy.RELIABLE if reliability == "reliable" else ReliabilityPolicy.BEST_EFFORT
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=rel)

    rmw = os.environ.get("RMW_IMPLEMENTATION", "default")
    domain = os.environ.get("ROS_DOMAIN_ID", "0")

    if imu_rec is not None and imu_stats is not None:
        from sensor_msgs.msg import Imu

        def on_imu(msg: Imu) -> None:
            rx_wall_ns = time.time_ns()
            rx_mono_ns = time.monotonic_ns()
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            stamp_age_ms = (rx_wall_ns - stamp_ns) * 1e-6 if stamp_ns > 0 else 0.0
            imu_rec.write((
                rx_wall_ns,
                rx_mono_ns,
                stamp_ns,
                stamp_age_ms,
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
                msg.orientation.x,
                msg.orientation.y,
                msg.orientation.z,
                msg.orientation.w,
                msg.header.frame_id,
            ))
            imu_stats.add(stamp_age_ms=stamp_age_ms if stamp_ns > 0 else None)

        node.create_subscription(Imu, args.imu_topic, on_imu, make_qos(args.imu_reliability, 50))
        print(
            f"[olive_imu] Subscribed to {args.imu_topic} "
            f"(reliability={args.imu_reliability}, RMW={rmw}, ROS_DOMAIN_ID={domain})",
            flush=True,
        )

    if lh_rec is not None and lh_stats is not None:
        from geometry_msgs.msg import WrenchStamped

        lh_count = 0

        def on_lh(msg: WrenchStamped) -> None:
            nonlocal lh_count
            rx_wall_ns = time.time_ns()
            rx_mono_ns = time.monotonic_ns()
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            lh_count += 1
            lh_rec.write((
                rx_wall_ns,
                rx_mono_ns,
                stamp_ns,
                lh_count,
                msg.wrench.force.x,
                msg.wrench.force.y,
                msg.wrench.force.z,
                msg.wrench.torque.x,
                msg.wrench.torque.y,
                msg.wrench.torque.z,
            ))
            lh_stats.add()

        node.create_subscription(WrenchStamped, args.lh_topic, on_lh, make_qos(args.lh_reliability, 50))
        print(
            f"[lh_ft] Subscribed to {args.lh_topic} "
            f"(reliability={args.lh_reliability}, RMW={rmw}, ROS_DOMAIN_ID={domain})",
            flush=True,
        )

    try:
        from rclpy.executors import ExternalShutdownException
        while not stop_event.is_set() and rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.05)
            except ExternalShutdownException:
                break
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# --- CLI --------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Log Olive IMU, Bertec AM6817, and HRP-5P LeftHandForceSensor in parallel.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument(
        "--out-dir",
        type=str,
        default=None,
        help="Output directory (default: logs/sensors_YYYYmmdd_HHMMSS)",
    )
    p.add_argument("--format", choices=("csv", "npz"), default="csv", help="Output format")
    p.add_argument("--duration", type=float, default=0.0, help="Recording duration in seconds (0 = until Ctrl+C)")
    p.add_argument("--stats-period", type=float, default=5.0, help="Live stats print period in seconds (0 = off)")

    # Olive IMU
    p.add_argument("--imu-mode", choices=("ros2", "none"), default="ros2", help="Olive IMU capture mode")
    p.add_argument("--imu-topic", type=str, default="/olive/olixSense/x1/id001/imu", help="Olive IMU ROS 2 topic")
    p.add_argument(
        "--imu-reliability",
        choices=("best_effort", "reliable"),
        default="best_effort",
        help="Olive IMU QoS reliability",
    )

    # Bertec AM6817
    p.add_argument(
        "--bertec-mode",
        choices=("udp", "serial", "none"),
        default="udp",
        help="Bertec AM6817 capture mode (use 'serial' only when mc_rtc is not holding /dev/ttyUSB*)",
    )
    p.add_argument("--bertec-port", type=str, default="/dev/ttyUSB0", help="Bertec serial device (serial mode)")
    p.add_argument("--bertec-tare", type=int, default=200, help="Bertec tare samples (serial mode; 0 to skip)")
    p.add_argument("--bertec-udp", type=str, default="127.0.0.1:50001", help="Bertec UDP bind host:port (udp mode)")

    # HRP-5P LeftHandForceSensor (sensorId 3 in isri-aist/hrp5p-iob)
    p.add_argument(
        "--lh-mode",
        choices=("none", "udp", "ros2"),
        default="none",
        help="LeftHandForceSensor capture mode ('udp' for 1 kHz shm_iob forwarder, 'ros2' for WrenchStamped)",
    )
    p.add_argument("--lh-udp", type=str, default="127.0.0.1:50002", help="LeftHandForceSensor UDP bind host:port")
    p.add_argument("--lh-topic", type=str, default="/hrp5p/left_hand_ft", help="LeftHandForceSensor ROS 2 topic")
    p.add_argument(
        "--lh-reliability",
        choices=("best_effort", "reliable"),
        default="best_effort",
        help="LeftHandForceSensor QoS reliability (ros2 mode)",
    )
    return p


def main() -> int:
    args = build_parser().parse_args()

    if args.imu_mode == "none" and args.bertec_mode == "none" and args.lh_mode == "none":
        print("All sensor modes are 'none'; nothing to log.", file=sys.stderr)
        return 1

    stamp_str = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.out_dir) if args.out_dir else Path("logs") / f"sensors_{stamp_str}"
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"[logger] Writing {args.format.upper()} logs to {out_dir}", flush=True)

    stop_event = threading.Event()

    def handle_signal(signum: int, _frame: object) -> None:
        if not stop_event.is_set():
            print(f"\n[logger] Caught signal {signum}, stopping...", flush=True)
            stop_event.set()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    recorders: dict[str, StreamRecorder] = {}
    stats_map: dict[str, StreamStats] = {}
    threads: list[threading.Thread] = []

    imu_rec: Optional[StreamRecorder] = None
    imu_stats: Optional[StreamStats] = None
    if args.imu_mode == "ros2":
        imu_rec = StreamRecorder(
            "olive_imu",
            [
                "rx_wall_ns", "rx_mono_ns", "stamp_ns", "stamp_age_ms",
                "ax", "ay", "az", "gx", "gy", "gz", "qx", "qy", "qz", "qw", "frame_id",
            ],
            out_dir,
            args.format,
        )
        imu_stats = StreamStats("olive_imu")
        recorders["olive_imu"] = imu_rec
        stats_map["olive_imu"] = imu_stats

    if args.bertec_mode != "none":
        bertec_rec = StreamRecorder(
            "bertec",
            [
                "rx_wall_ns", "rx_mono_ns", "src_ts_ns", "sample_count", "seq",
                "Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm",
                *[f"ch{i}" for i in range(8)],
            ],
            out_dir,
            args.format,
        )
        bertec_stats = StreamStats("bertec")
        recorders["bertec"] = bertec_rec
        stats_map["bertec"] = bertec_stats
        target = _run_bertec_serial if args.bertec_mode == "serial" else _run_bertec_udp
        threads.append(
            threading.Thread(target=target, args=(args, bertec_rec, bertec_stats, stop_event), daemon=True)
        )

    lh_rec: Optional[StreamRecorder] = None
    lh_stats: Optional[StreamStats] = None
    if args.lh_mode != "none":
        lh_rec = StreamRecorder(
            "lh_ft",
            [
                "rx_wall_ns", "rx_mono_ns", "src_ts_ns", "frame",
                "Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm",
            ],
            out_dir,
            args.format,
        )
        lh_stats = StreamStats("lh_ft")
        recorders["lh_ft"] = lh_rec
        stats_map["lh_ft"] = lh_stats
        if args.lh_mode == "udp":
            threads.append(
                threading.Thread(target=_run_lh_udp, args=(args, lh_rec, lh_stats, stop_event), daemon=True)
            )

    if args.imu_mode == "ros2" or args.lh_mode == "ros2":
        threads.append(
            threading.Thread(
                target=_run_ros2_node,
                args=(args, imu_rec, imu_stats, lh_rec if args.lh_mode == "ros2" else None,
                      lh_stats if args.lh_mode == "ros2" else None, stop_event),
                daemon=True,
            )
        )

    start_wall_ns = time.time_ns()
    start_mono_ns = time.monotonic_ns()
    start_iso = datetime.now(timezone.utc).isoformat()
    deadline = (time.monotonic() + args.duration) if args.duration > 0 else None
    last_stats = time.monotonic()

    for t in threads:
        t.start()

    while not stop_event.is_set():
        time.sleep(0.05)
        now = time.monotonic()
        if deadline is not None and now >= deadline:
            stop_event.set()
            break
        if args.stats_period > 0 and (now - last_stats) >= args.stats_period:
            dt = now - last_stats
            last_stats = now
            for st in stats_map.values():
                print(f"[stats] {st.snapshot_and_reset_window(dt)}", flush=True)

    for t in threads:
        t.join(timeout=3.0)

    end_wall_ns = time.time_ns()
    end_mono_ns = time.monotonic_ns()
    elapsed_s = (end_mono_ns - start_mono_ns) * 1e-9

    npz_buffers: dict[str, dict] = {}
    for name, rec in recorders.items():
        buf = rec.close()
        if buf is not None:
            npz_buffers[name] = buf

    npz_path: Optional[Path] = None
    if args.format == "npz" and npz_buffers:
        npz_path = _save_npz(out_dir, npz_buffers)
        print(f"[logger] Saved {npz_path}", flush=True)

    meta = {
        "start_iso_utc": start_iso,
        "start_wall_ns": start_wall_ns,
        "end_wall_ns": end_wall_ns,
        "start_mono_ns": start_mono_ns,
        "end_mono_ns": end_mono_ns,
        "elapsed_s": elapsed_s,
        "format": args.format,
        "ros_env": {
            "RMW_IMPLEMENTATION": os.environ.get("RMW_IMPLEMENTATION", ""),
            "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", ""),
        },
        "args": vars(args),
        "streams": {name: st.summary() for name, st in stats_map.items()},
        "udp_formats": {
            "bertec": {"struct": "<QQB7x6d8H", "bytes": BERTEC_UDP_STRUCT.size},
            "lh_ft": {"struct": "<QQ6d", "bytes": WRENCH_UDP_STRUCT.size},
        },
        "lh_ft_definition": {
            "source_repo": "isri-aist/hrp5p-iob",
            "config_file": "iob/HRP5P/HRP5P.conf",
            "slave_id": "Term LH (ATI EtherCAT F/T Sensor)",
            "sensor_id": 3,
            "ionet_period_s": 0.001,
            "shm_path": "/etc/hosts",
            "shm_proj": "b",
            "shm_field": "state.force[3][6]",
        },
    }
    meta_path = out_dir / "metadata.json"
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)

    print(f"[logger] Done in {elapsed_s:.2f} s. Summary written to {meta_path}", flush=True)
    for name, st in stats_map.items():
        s = st.summary()
        rate = s["total_samples"] / elapsed_s if elapsed_s > 0 else 0.0
        print(f"  {name:10s}: {s['total_samples']:7d} samples ({rate:6.1f} Hz), {s['drops']} drops", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
