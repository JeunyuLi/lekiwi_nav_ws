#!/usr/bin/env bash
# 在宿主机启动 LeKiwi 的 Isaac Sim。安装路径从仓库根目录的 .env 读取。
# Conda 的库会破坏 Kit，所以这个进程会把 conda 从 PATH 里去掉。

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -f "${ROOT}/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "${ROOT}/.env"
  set +a
fi

if [[ -z "${ISAAC_SIM_PATH:-}" ]]; then
  echo "未设置 ISAAC_SIM_PATH。在 ${ROOT}/.env 里配置，参见 .env.example。" >&2
  exit 1
fi
if [[ ! -x "${ISAAC_SIM_PATH}/python.sh" ]]; then
  echo "ISAAC_SIM_PATH=${ISAAC_SIM_PATH} 下没有可执行的 python.sh。" >&2
  exit 1
fi

sanitize_path() {
  local value="${1:-}"
  local part
  local cleaned=""
  local IFS=":"
  read -ra parts <<< "${value}"
  for part in "${parts[@]}"; do
    if [[ -z "${part}" ]]; then
      continue
    fi
    if [[ "${part}" == *miniconda* || "${part}" == *anaconda* || "${part}" == */conda/* ]]; then
      continue
    fi
    cleaned+="${part}:"
  done
  printf "%s" "${cleaned%:}"
}

if [[ -n "${CONDA_PREFIX:-}" ]]; then
  echo "Isaac Sim: removing conda (${CONDA_DEFAULT_ENV:-${CONDA_PREFIX}}) from this process." >&2
fi

export PATH="$(sanitize_path "${PATH:-/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin}")"
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  export LD_LIBRARY_PATH="$(sanitize_path "${LD_LIBRARY_PATH}")"
fi
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER CONDA_SHLVL CONDA_PYTHON_EXE CONDA_EXE

set +u
source /opt/ros/jazzy/setup.bash
if [[ ! -f "${ROOT}/install/setup.bash" ]]; then
  echo "缺少 ${ROOT}/install/setup.bash，仿真需要 orbbec_camera_msgs。" >&2
  exit 1
fi
source "${ROOT}/install/setup.bash"
set -u
# symlink-install 在容器里把 Python 模块链到 /overlay_ws。宿主机上这条路径不存在，
# 改用同一份 build 产物，否则 import orbbec_camera_msgs 会失败。
if [[ ! -e /overlay_ws/lekiwi_nav_ws/build/orbbec_camera_msgs/rosidl_generator_py/orbbec_camera_msgs/msg/_metadata.py ]]; then
  export PYTHONPATH="${ROOT}/build/orbbec_camera_msgs/rosidl_generator_py${PYTHONPATH:+:$PYTHONPATH}"
  export LD_LIBRARY_PATH="${ROOT}/install/orbbec_camera_msgs/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DISTRO="${ROS_DISTRO:-jazzy}"

# 宿主机上的 install 符号链接指向容器里的 /overlay_ws，$(find) 解析不到包。
# 把 xacro 里的包路径换成源码目录再展开，交给 robot_state_publisher 发布。
DESC="${ROOT}/src/sensor_driver/lekiwi_description"
XACRO_TMP="$(mktemp)"
URDF_TMP="$(mktemp)"
PARAMS_TMP="$(mktemp --suffix=.yaml)"
RSP_PID=""
cleanup() {
  if [[ -n "${RSP_PID}" ]]; then
    kill "${RSP_PID}" 2>/dev/null || true
    wait "${RSP_PID}" 2>/dev/null || true
  fi
  rm -f "${XACRO_TMP}" "${URDF_TMP}" "${PARAMS_TMP}"
}
trap cleanup EXIT

sed "s|\$(find lekiwi_description)|${DESC}|g" "${DESC}/urdf/lekiwi_nav.urdf.xacro" > "${XACRO_TMP}"
xacro "${XACRO_TMP}" > "${URDF_TMP}"
/usr/bin/python3 - "${URDF_TMP}" "${PARAMS_TMP}" << 'PY'
import sys
from pathlib import Path

urdf = Path(sys.argv[1]).read_text()
lines = ["/**:", "  ros__parameters:", "    robot_description: |"]
for line in urdf.splitlines():
    lines.append("      " + line)
Path(sys.argv[2]).write_text("\n".join(lines) + "\n")
PY
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "${PARAMS_TMP}" &
RSP_PID=$!

sleep 0.5
if ! kill -0 "${RSP_PID}" 2>/dev/null; then
  echo "robot_state_publisher 没有启动，URDF 未发布。" >&2
  exit 1
fi

"${ISAAC_SIM_PATH}/python.sh" "${ROOT}/src/simulation/lekiwi_isaac.py" "$@"
