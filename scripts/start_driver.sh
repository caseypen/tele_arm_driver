#!/usr/bin/env bash

set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"
SETUP_FILE="$WORKSPACE_DIR/install/setup.bash"

if [[ ! -f "$SETUP_FILE" ]]; then
    echo "错误：找不到 $SETUP_FILE，请先构建工作区。" >&2
    exit 1
fi

source "$SETUP_FILE"

if ! command -v ros2 >/dev/null 2>&1; then
    echo "错误：找不到 ros2 命令，请检查 ROS 2 环境。" >&2
    exit 1
fi

exec ros2 launch tele_arm_driver start_driver.launch.py "$@"
