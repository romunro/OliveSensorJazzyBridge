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

.PHONY: help build run run-200 run-1000 clean

help:
	@echo "Targets:"
	@echo "  make build      Build olive_imu_bridge in this workspace (isolated from mc_rtc)"
	@echo "  make run        Launch bridge (PUBLISH_RATE=$(PUBLISH_RATE), CPU_PIN='$(CPU_PIN)', RESTAMP=$(RESTAMP))"
	@echo "  make run-200    Launch bridge at 200 Hz (standard)"
	@echo "  make run-1000   Launch bridge at 1000 Hz (debug)"
	@echo "  make clean      Remove local build/, install/, log/ directories"

build:
	set -e; \
	source "$(ROS_SETUP)"; \
	colcon build --packages-select olive_imu_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release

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
