SHELL := /bin/bash

ROS_SETUP ?= /opt/ros/humble/setup.bash
BASE_DIR ?= $(CURDIR)
PUBLISH_RATE ?= 200
CONFIGURE_OLIVE ?= true
DISABLE_OLIVE_FILTERS ?= true
RESTAMP ?= false
CPU_PIN ?=
DDS_DOMAIN_ID ?= 10
ZENOH_DOMAIN_ID ?= 201
STATS_PERIOD_SEC ?= 5.0
OLIVE_IMU_NODE ?= /olive_olixSense_id001_imu

LAUNCHER := $(BASE_DIR)/install/olive_imu_bridge/lib/olive_imu_bridge/run_olive_imu_bridge.sh

.PHONY: help build build-lh-ft run run-200 run-1000 log-mcrtc clean

help:
	@echo "Targets:"
	@echo "  make build       Build olive_imu_bridge in this workspace (isolated from mc_rtc)"
	@echo "  make build-lh-ft Build standalone read-only shm_iob -> UDP forwarder (lh_ft_shm_udp)"
	@echo "  make run         Launch bridge (PUBLISH_RATE=$(PUBLISH_RATE), CPU_PIN='$(CPU_PIN)', RESTAMP=$(RESTAMP))"
	@echo "  make run-200     Launch bridge at 200 Hz (standard)"
	@echo "  make run-1000    Launch bridge at 1000 Hz (debug)"
	@echo "  make log-mcrtc   Log IMU + Bertec (UDP) + LH F/T (shm_iob UDP) pinned to LOG_CPU_PIN=$(LOG_CPU_PIN)"
	@echo "  make clean       Remove local build/, install/, log/ directories"

build:
	set -e; \
	source "$(ROS_SETUP)"; \
	colcon build --packages-select olive_imu_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release

HRP5P_MEMMAP_DIR ?= /home/torque_control/workspace/src/hrp5p-iob/iob/HRP5P

build-lh-ft:
	mkdir -p "$(BASE_DIR)/bin"
	if [ -f "$(HRP5P_MEMMAP_DIR)/memmap.h" ]; then \
		echo "Building lh_ft_shm_udp against $(HRP5P_MEMMAP_DIR)/memmap.h"; \
		g++ -O2 -std=c++17 -pthread -Wall -Wextra -DUSE_EXTERNAL_MEMMAP -I"$(HRP5P_MEMMAP_DIR)" -o "$(BASE_DIR)/bin/lh_ft_shm_udp" "$(BASE_DIR)/src/lh_ft_shm_udp/lh_ft_shm_udp.cpp"; \
	else \
		g++ -O2 -std=c++17 -pthread -Wall -Wextra -o "$(BASE_DIR)/bin/lh_ft_shm_udp" "$(BASE_DIR)/src/lh_ft_shm_udp/lh_ft_shm_udp.cpp"; \
	fi

run:
	@if [ ! -f "$(LAUNCHER)" ]; then \
		echo "Launcher not found at $(LAUNCHER). Run 'make build' first." >&2; \
		exit 1; \
	fi
	set -e; \
	source "$(ROS_SETUP)"; \
	source "$(BASE_DIR)/install/setup.bash"; \
	BASE_DIR="$(BASE_DIR)" \
	PUBLISH_RATE="$(PUBLISH_RATE)" \
	CONFIGURE_OLIVE="$(CONFIGURE_OLIVE)" \
	DISABLE_OLIVE_FILTERS="$(DISABLE_OLIVE_FILTERS)" \
	RESTAMP="$(RESTAMP)" \
	CPU_PIN="$(CPU_PIN)" \
	DDS_DOMAIN_ID="$(DDS_DOMAIN_ID)" \
	ZENOH_DOMAIN_ID="$(ZENOH_DOMAIN_ID)" \
	STATS_PERIOD_SEC="$(STATS_PERIOD_SEC)" \
	OLIVE_IMU_NODE="$(OLIVE_IMU_NODE)" \
	bash "$(LAUNCHER)"

run-200:
	$(MAKE) run PUBLISH_RATE=200

run-1000:
	$(MAKE) run PUBLISH_RATE=1000

clean:
	rm -rf "$(BASE_DIR)/build" "$(BASE_DIR)/install" "$(BASE_DIR)/log"

LOG_FORMAT ?= npz
LOG_CPU_PIN ?= 2
LOG_NICE ?= 10
BERTEC_UDP ?= 127.0.0.1:50001
LH_UDP ?= 127.0.0.1:50002

log-mcrtc:
	@if [ ! -x "$(BASE_DIR)/bin/lh_ft_shm_udp" ]; then echo "Run 'make build-lh-ft' first." >&2; exit 1; fi
	@set -e; \
	source "$(ROS_SETUP)"; \
	taskset -c "$(LOG_CPU_PIN)" nice -n "$(LOG_NICE)" "$(BASE_DIR)/bin/lh_ft_shm_udp" --dest "$(LH_UDP)" & \
	LH_PID=$$!; \
	trap 'kill -TERM $$LH_PID 2>/dev/null || true; wait $$LH_PID 2>/dev/null || true' INT TERM EXIT; \
	RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="$(DDS_DOMAIN_ID)" \
	  taskset -c "$(LOG_CPU_PIN)" nice -n "$(LOG_NICE)" python3 "$(BASE_DIR)/scripts/log_sensors.py" \
	  --bertec-mode udp --bertec-udp "$(BERTEC_UDP)" \
	  --lh-mode udp --lh-udp "$(LH_UDP)" \
	  --format "$(LOG_FORMAT)"
