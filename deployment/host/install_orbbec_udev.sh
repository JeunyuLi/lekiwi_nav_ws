#!/usr/bin/env bash
# 在宿主机安装 Orbbec udev 规则。设备节点权限由宿主 udev 决定，容器只是挂载 /dev。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RULES="$ROOT/src/sensor_driver/OrbbecSDK_ROS2/orbbec_camera/scripts/install_udev_rules.sh"

if [[ ! -f "$RULES" ]]; then
  echo "找不到 $RULES" >&2
  exit 1
fi

exec sudo bash "$RULES"
