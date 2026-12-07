#!/usr/bin/env bash
set -e

# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash

if [ -f /overlay_ws/lekiwi_nav_ws/install/setup.bash ]; then
  # shellcheck source=/dev/null
  source /overlay_ws/lekiwi_nav_ws/install/setup.bash
fi

# 默认 python / python3 是系统 Python 3.12（带 rclpy）。
# 旧镜像的 ENV 仍把 cuVSLAM 3.10 venv 放在 PATH 最前，这里拿掉。
# rerun 单独链到 /usr/local/bin，run_rgbd.py 不用把整个 venv 放到 PATH 前面。
if [ -n "${PATH:-}" ]; then
  PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -vx '/opt/cuvslam-venv/bin' | paste -sd: -)"
  export PATH
fi
if [ ! -e /usr/local/bin/python ]; then
  sudo ln -sfn /usr/bin/python3 /usr/local/bin/python
fi
if [ ! -e /usr/local/bin/rerun ] && [ -x /opt/cuvslam-venv/bin/rerun ]; then
  sudo ln -sfn /opt/cuvslam-venv/bin/rerun /usr/local/bin/rerun
fi

# 系统 Python 3.12 不能装 cp310 的 cuvslam wheel。工作空间里已有的 3.12 绑定直接加到 PYTHONPATH。
if [ -d /overlay_ws/lekiwi_nav_ws/build/cuvslam_py312 ]; then
  export PYTHONPATH="/overlay_ws/lekiwi_nav_ws/build/cuvslam_py312${PYTHONPATH:+:$PYTHONPATH}"
fi

if [ "$#" -gt 0 ]; then
  exec "$@"
fi

exec sleep infinity
