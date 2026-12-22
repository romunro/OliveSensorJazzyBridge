#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE_DIR="${BASE_DIR:-/home/torque_control/experiment/OliveSensorJazzyBridge}"

INPUT_TOPIC="${INPUT_TOPIC:-/olive/olixSense/x1/id001/imu}"
OUTPUT_TOPIC="${OUTPUT_TOPIC:-/olive/olixSense/x1/id001/imu}"
DDS_DOMAIN_ID="${DDS_DOMAIN_ID:-10}"
ZENOH_DOMAIN_ID="${ZENOH_DOMAIN_ID:-201}"
SOCKET_PATH="${SOCKET_PATH:-${BASE_DIR}/olive_imu_bridge.sock}"
ROS_LOG_DIR="${ROS_LOG_DIR:-${BASE_DIR}/ros_logs}"
RX_RELIABILITY="${RX_RELIABILITY:-best_effort}"
TX_RELIABILITY="${TX_RELIABILITY:-reliable}"
RESTAMP="${RESTAMP:-false}"
FRAME_ID_OVERRIDE="${FRAME_ID_OVERRIDE:-}"
STATS_PERIOD_SEC="${STATS_PERIOD_SEC:-5.0}"
CPU_PIN="${CPU_PIN:-}"

mkdir -p "$ROS_LOG_DIR"

pin_cmd=()
if [[ -n "$CPU_PIN" ]]; then
  pin_cmd=(taskset -c "$CPU_PIN")
fi

tx_args=(
  --ros-args
  -p "output_topic:=${OUTPUT_TOPIC}"
  -p "socket_path:=${SOCKET_PATH}"
  -p "qos_reliability:=${TX_RELIABILITY}"
  -p "restamp:=${RESTAMP}"
  -p "stats_period_sec:=${STATS_PERIOD_SEC}"
)
if [[ -n "$FRAME_ID_OVERRIDE" ]]; then
  tx_args+=(-p "frame_id_override:=${FRAME_ID_OVERRIDE}")
fi

rx_args=(
  --ros-args
  -p "input_topic:=${INPUT_TOPIC}"
  -p "socket_path:=${SOCKET_PATH}"
  -p "qos_reliability:=${RX_RELIABILITY}"
)

TX_PID=""
RX_PID=""

cleanup() {
  trap - INT TERM EXIT
  [[ -n "$RX_PID" ]] && kill -TERM "$RX_PID" 2>/dev/null || true
  [[ -n "$TX_PID" ]] && kill -TERM "$TX_PID" 2>/dev/null || true
  [[ -n "$RX_PID" ]] && wait "$RX_PID" 2>/dev/null || true
  [[ -n "$TX_PID" ]] && wait "$TX_PID" 2>/dev/null || true
}
trap cleanup INT TERM EXIT

env \
  RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  ROS_DOMAIN_ID="$ZENOH_DOMAIN_ID" \
  ROS_LOG_DIR="$ROS_LOG_DIR" \
  "${pin_cmd[@]}" "${SCRIPT_DIR}/imu_zenoh_tx" "${tx_args[@]}" &
TX_PID=$!

for _ in $(seq 1 50); do
  [[ -S "$SOCKET_PATH" ]] && break
  if ! kill -0 "$TX_PID" 2>/dev/null; then
    wait "$TX_PID"
    exit $?
  fi
  sleep 0.1
done

if [[ ! -S "$SOCKET_PATH" ]]; then
  echo "Error: Unix socket did not appear at ${SOCKET_PATH}" >&2
  exit 1
fi

env \
  -u ZENOH_SESSION_CONFIG_URI \
  -u ZENOH_ROUTER_CONFIG_URI \
  -u ZENOH_ROUTER_CHECK_ATTEMPTS \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ROS_DOMAIN_ID="$DDS_DOMAIN_ID" \
  ROS_LOCALHOST_ONLY=0 \
  ROS_LOG_DIR="$ROS_LOG_DIR" \
  "${pin_cmd[@]}" "${SCRIPT_DIR}/imu_dds_rx" "${rx_args[@]}" &
RX_PID=$!

status=0
wait -n "$TX_PID" "$RX_PID" || status=$?
exit "$status"
