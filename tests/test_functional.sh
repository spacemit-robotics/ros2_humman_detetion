#!/bin/bash
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
export PERCEPTION_MODULE=human_detection
export PERCEPTION_NODE=human_detection_node
export PERCEPTION_PACKAGES=human_detection
export PERCEPTION_TOPIC=/human_detection/boxes
export PERCEPTION_CONFIG_REL=config/yolov8.yaml
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${SCRIPT_DIR}/vision_functional.sh"
