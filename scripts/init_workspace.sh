#!/usr/bin/env bash
# 容器内初始化 lekiwi_nav_ws。可重复执行。
# 用法: bash scripts/init_workspace.sh [--skip-fetch] [--skip-cuvslam] [--skip-nvblox] [--skip-colcon] [--skip-lerobot]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

SKIP_FETCH=0
SKIP_CUVSLAM=0
SKIP_NVBLOX=0
SKIP_COLCON=0
SKIP_LEROBOT=0
STEP=0
TOTAL=13
CUDA_ARCH="${CUDA_ARCH:-}"
JOBS="${JOBS:-$(nproc)}"

usage() {
  cat <<'EOF'
用法: bash scripts/init_workspace.sh [--skip-fetch] [--skip-cuvslam] [--skip-nvblox] [--skip-colcon] [--skip-lerobot]

在容器内初始化 lekiwi_nav_ws：把 ROS apt 换成清华源，安装 tmux 和
ros-jazzy-foxglove-bridge，安装工具、拉取子仓库、修复已知问题、
源码编译 cuVSLAM（含 Python 3.12 绑定）和 nvblox，colcon 编译 ROS 包，
并用 apt 安装 ffmpeg、ros-jazzy-teleop-twist-keyboard、ros-jazzy-nav2-bringup，把 lerobot[lekiwi] 装进系统 Python 3.12。

  --skip-fetch     跳过安装 vcstool/git-lfs、vcs import、已知问题修复
  --skip-cuvslam   跳过 cuVSLAM 编译
  --skip-nvblox    跳过 nvblox C++ 编译和安装
  --skip-colcon    跳过 colcon 编译
  --skip-lerobot   跳过 ffmpeg、键盘遥控、nav2-bringup 和 lerobot 安装

环境变量:
  CUDA_ARCH         未设置时按 nvidia-smi 的 compute_cap 探测（8.7 → 87，12.0 → 120）
  TORCH_INDEX_URL   设置后从该 index 安装 torch 和 torchvision
  JOBS              并行编译数，默认 nproc
  NVBLOX_JOBS       nvblox 的并行数，默认 2。Orin 上按 nproc 编 nvcc 会被杀掉
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --skip-fetch) SKIP_FETCH=1 ;;
    --skip-cuvslam) SKIP_CUVSLAM=1 ;;
    --skip-nvblox) SKIP_NVBLOX=1 ;;
    --skip-colcon) SKIP_COLCON=1 ;;
    --skip-lerobot) SKIP_LEROBOT=1 ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "未知参数: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
  shift
done

step() {
  STEP=$((STEP + 1))
  echo "==> [${STEP}/${TOTAL}] $1"
}

die() {
  local code="$1"
  shift
  echo "$*" >&2
  exit "$code"
}

# --- 已知问题修复。新增一项时追加名称和函数。 ---

fix_cartographer_gflags() {
  local repo="$ROOT/src/slam/cartographer_ros"
  local patch="$ROOT/src/slam/robot_slam_bringup/patches/0001-gflags-declare.patch"
  if git -C "$repo" apply --reverse --check "$patch" >/dev/null 2>&1; then
    echo "already applied"
    return 0
  fi
  if git -C "$repo" apply --check "$patch" >/dev/null 2>&1; then
    git -C "$repo" apply "$patch"
    echo "applied"
    return 0
  fi
  echo "补丁无法应用: $patch" >&2
  return 3
}

fix_ldlidar_pthread() {
  local header="$ROOT/src/sensor_driver/ldlidar_stl_ros2/ldlidar_driver/include/logger/log_module.h"
  if grep -qx '#include <pthread.h>' "$header"; then
    echo "already applied"
    return 0
  fi
  if grep -qx '//#include <pthread.h>' "$header"; then
    sed -i 's|^//#include <pthread.h>|#include <pthread.h>|' "$header"
    echo "已打开 ldlidar 的 #include <pthread.h>"
    return 0
  fi
  echo "找不到可修复的 pthread 行: $header" >&2
  return 3
}

FIX_NAMES=(
  "cartographer_ros gflags"
  "ldlidar pthread.h"
)
FIX_FUNCS=(
  fix_cartographer_gflags
  fix_ldlidar_pthread
)

apply_known_fixes() {
  local i rc
  for i in "${!FIX_NAMES[@]}"; do
    echo "-- ${FIX_NAMES[$i]}"
    set +e
    "${FIX_FUNCS[$i]}"
    rc=$?
    set -e
    if [[ "$rc" -ne 0 ]]; then
      exit 3
    fi
  done
}

step "检查运行环境"
missing=()
[[ -f /opt/ros/jazzy/setup.bash ]] || missing+=("/opt/ros/jazzy/setup.bash")
[[ -x /usr/local/cuda/bin/nvcc ]] || missing+=("/usr/local/cuda/bin/nvcc")
if [[ "${#missing[@]}" -gt 0 ]]; then
  echo "不在 lekiwi 开发容器内，缺少:" >&2
  printf '  %s\n' "${missing[@]}" >&2
  die 2 "请先在宿主机执行 ./run-dev.sh，再在容器里运行本脚本。"
fi
echo "工作区: $ROOT"

step "换成清华 ROS 源，安装 tmux 和 foxglove"
ros_key="/usr/share/keyrings/ros2-latest-archive-keyring.gpg"
[[ -f "$ros_key" ]] || die 2 "缺少 ROS apt 密钥 ${ros_key}"
# shellcheck disable=SC1091
ros_codename="$(. /etc/os-release && printf '%s\n' "$UBUNTU_CODENAME")"
[[ -n "$ros_codename" ]] || die 2 "无法读取 UBUNTU_CODENAME"
ros_line="deb [ signed-by=${ros_key} ] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu ${ros_codename} main"
ros_list="/etc/apt/sources.list.d/ros2.list"
if [[ -f "$ros_list" ]] && grep -qxF "$ros_line" "$ros_list"; then
  echo "ROS apt 已是清华源"
else
  echo "把 ROS apt 换成清华源"
  printf '%s\n' "$ros_line" | sudo tee "$ros_list" >/dev/null
fi
need_apt=()
dpkg -s tmux >/dev/null 2>&1 || need_apt+=(tmux)
dpkg -s ros-jazzy-foxglove-bridge >/dev/null 2>&1 || need_apt+=(ros-jazzy-foxglove-bridge)
if [[ "${#need_apt[@]}" -gt 0 ]]; then
  sudo apt-get update
  sudo apt-get install -y "${need_apt[@]}"
fi

step "安装 vcstool 和 git-lfs"
if [[ "$SKIP_FETCH" -eq 1 ]]; then
  echo "skip"
else
  need_apt=()
  command -v vcs >/dev/null 2>&1 || need_apt+=(python3-vcstool)
  command -v git-lfs >/dev/null 2>&1 || need_apt+=(git-lfs)
  if [[ "${#need_apt[@]}" -gt 0 ]]; then
    sudo apt-get update
    sudo apt-get install -y "${need_apt[@]}"
  fi
  git lfs install --skip-repo
fi

# 目录已存在就跳过。vcstool 的 --skip-existing 仍会对同 URL 的仓库执行 git fetch。
import_missing_repos() {
  local repos_file="$1"
  local filtered rc
  filtered="$(mktemp)"
  set +e
  python3 - "$repos_file" "$filtered" "$ROOT" <<'PY'
import os
import sys

import yaml

src, dst, root = sys.argv[1:]
data = yaml.safe_load(open(src))
repos = data.get("repositories") or {}
missing = {}
for path, spec in repos.items():
    full = os.path.join(root, path)
    if os.path.isdir(full) and os.listdir(full):
        print(f"skip existing: {path}", flush=True)
    else:
        missing[path] = spec
if not missing:
    sys.exit(2)
yaml.safe_dump({"repositories": missing}, open(dst, "w"), sort_keys=False)
PY
  rc=$?
  set -e
  if [[ "$rc" -eq 2 ]]; then
    rm -f "$filtered"
    return 0
  fi
  if [[ "$rc" -ne 0 ]]; then
    rm -f "$filtered"
    return "$rc"
  fi
  vcs import --recursive --skip-existing < "$filtered"
  rm -f "$filtered"
}

# lerobot 本体由 vcs 克隆。COLCON_IGNORE 和底盘脚本放在旁边，克隆后再拷进去。
apply_lerobot_overlay() {
  local dest="$ROOT/src/control/lerobot"
  local overlay="$ROOT/src/control/lerobot_overlay"
  if [[ ! -d "$dest" || ! -d "$overlay" ]]; then
    return 0
  fi
  cp -a "$overlay/." "$dest/"
}

step "vcs import 子仓库"
if [[ "$SKIP_FETCH" -eq 1 ]]; then
  echo "skip"
else
  import_missing_repos repos/sensor_driver.repos
  import_missing_repos repos/slam.repos
  import_missing_repos repos/control.repos
  apply_lerobot_overlay
fi

step "修复已知问题"
if [[ "$SKIP_FETCH" -eq 1 ]]; then
  echo "skip"
else
  apply_known_fixes
fi

step "探测 CUDA 架构"
if [[ "$SKIP_CUVSLAM" -eq 1 && "$SKIP_NVBLOX" -eq 1 ]]; then
  echo "skip"
elif [[ -n "${CUDA_ARCH}" ]]; then
  echo "CUDA_ARCH=${CUDA_ARCH}"
else
  cap=""
  if ! cap="$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader | head -n1 | tr -d '[:space:]')"; then
    die 2 "无法从 nvidia-smi 读取 compute_cap。请设置 CUDA_ARCH，例如 CUDA_ARCH=120。"
  fi
  if [[ ! "$cap" =~ ^([0-9]+)\.([0-9]+)$ ]]; then
    die 2 "无法从 nvidia-smi 读取 compute_cap（得到 ${cap:-空}）。请设置 CUDA_ARCH，例如 CUDA_ARCH=120。"
  fi
  CUDA_ARCH="${BASH_REMATCH[1]}${BASH_REMATCH[2]}"
  echo "CUDA_ARCH=${CUDA_ARCH}"
fi

step "编译 cuVSLAM 核心库"
if [[ "$SKIP_CUVSLAM" -eq 1 ]]; then
  echo "skip"
else
  export PATH="/usr/bin:${PATH}"
  cmake -S src/slam/cuVSLAM -B src/slam/cuVSLAM/build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CUDA_ARCHITECTURES="$CUDA_ARCH" \
    -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc
  cmake --build src/slam/cuVSLAM/build -j"$JOBS"
  [[ -f src/slam/cuVSLAM/build/bin/libcuvslam.so ]] || die 4 "未生成 src/slam/cuVSLAM/build/bin/libcuvslam.so"
fi

step "编译 cuVSLAM Python 3.12 绑定"
if [[ "$SKIP_CUVSLAM" -eq 1 ]]; then
  echo "skip"
else
  export PATH="/usr/bin:${PATH}"
  if [[ -d build/nanobind_py/nanobind ]]; then
    echo "已存在: build/nanobind_py"
  else
    mkdir -p build
    /usr/bin/python3 -m pip install --target build/nanobind_py nanobind
  fi
  CUVSLAM_BUILD_DIR="$ROOT/src/slam/cuVSLAM/build" \
    CMAKE_PREFIX_PATH="$ROOT/build/nanobind_py/nanobind/cmake" \
    cmake -S src/slam/cuVSLAM/python -B build/pycuvslam \
      -DPython_EXECUTABLE=/usr/bin/python3 \
      -DPython3_EXECUTABLE=/usr/bin/python3 \
      -DCMAKE_BUILD_TYPE=Release
  cmake --build build/pycuvslam -j"$JOBS"

  py_suffix="$(/usr/bin/python3 -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX") or "")')"
  [[ -n "$py_suffix" ]] || die 4 "无法读取 Python EXT_SUFFIX"
  py_ext="build/pycuvslam/pycuvslam${py_suffix}"
  [[ -f "$py_ext" ]] || die 4 "未生成 $py_ext"

  dest="build/cuvslam_py312/cuvslam"
  rm -rf build/cuvslam_py312
  mkdir -p "$dest"
  cp src/slam/cuVSLAM/python/__init__.py \
    src/slam/cuVSLAM/python/tracker.py \
    src/slam/cuVSLAM/python/utils.py \
    "$py_ext" \
    src/slam/cuVSLAM/build/bin/libcuvslam.so \
    "$dest/"
fi

cuda_major() {
  local release
  release="$(/usr/local/cuda/bin/nvcc --version | sed -n 's/.*release \([0-9][0-9]*\)\..*/\1/p' | head -n1)"
  [[ -n "$release" ]] || return 1
  printf '%s\n' "$release"
}

lookup_cudnn_so9() {
  ldconfig -p | awk '/libcudnn\.so\.9 / { print $NF; exit }'
}

# 只把 libcudnn*.so* 链到 /usr/local/cudnn/lib。不把来源目录写进 ld.so.conf。
stage_cudnn_from_dir() {
  local src_dir="$1"
  local src base nullglob_was
  local -a files=()
  [[ -d "$src_dir" ]] || return 1
  nullglob_was=0
  shopt -q nullglob && nullglob_was=1
  shopt -s nullglob
  files=("${src_dir}"/libcudnn*.so*)
  if [[ "$nullglob_was" -eq 0 ]]; then
    shopt -u nullglob
  fi
  [[ "${#files[@]}" -gt 0 ]] || return 1
  sudo mkdir -p /usr/local/cudnn/lib
  for src in "${files[@]}"; do
    base="$(basename "$src")"
    sudo ln -sfn "$src" "/usr/local/cudnn/lib/${base}"
  done
  if [[ ! -e /usr/local/cudnn/lib/libcudnn.so ]]; then
    sudo ln -sfn libcudnn.so.9 /usr/local/cudnn/lib/libcudnn.so
  fi
  printf '%s\n' /usr/local/cudnn/lib | sudo tee /etc/ld.so.conf.d/nvidia-cudnn.conf >/dev/null
  sudo ldconfig
}

# 目录可写时在原处补 libcudnn.so。只读挂载则把版本号库一起链到 /usr/local/cudnn/lib。
ensure_cudnn_soname() {
  local so9="$1"
  local dir
  dir="$(dirname "$so9")"
  if [[ -e "$dir/libcudnn.so" ]]; then
    return 0
  fi
  if [[ -w "$dir" ]]; then
    sudo ln -sfn "$(basename "$so9")" "$dir/libcudnn.so"
    return 0
  fi
  stage_cudnn_from_dir "$dir"
}

# nvblox 链接 -lcudnn，需要不带版本号的 libcudnn.so。
# 已有库或 /opt/host-cudnn 挂载优先。都没有时按 CUDA 主版本安装 PyPI 包。
ensure_cudnn_link_name() {
  local so9 major libdir
  so9="$(lookup_cudnn_so9)"
  if [[ -n "$so9" && -e "$so9" ]]; then
    ensure_cudnn_soname "$so9"
    return 0
  fi
  if compgen -G "/opt/host-cudnn/libcudnn.so.9*" >/dev/null; then
    echo "使用宿主机 cuDNN"
    stage_cudnn_from_dir /opt/host-cudnn \
      || die 2 "无法从 /opt/host-cudnn 链接 cuDNN"
    so9="$(lookup_cudnn_so9)"
    [[ -n "$so9" && -e "$so9" ]] || die 2 "挂载宿主机 cuDNN 后找不到 libcudnn.so.9。nvblox 要链接 -lcudnn。"
    return 0
  fi
  major="$(cuda_major)" || die 2 "无法从 nvcc 读取 CUDA 主版本，无法安装 cuDNN。"
  echo "容器里没有 libcudnn.so.9，正在安装 nvidia-cudnn-cu${major}"
  /usr/bin/python3 -m pip install --break-system-packages "nvidia-cudnn-cu${major}" \
    || die 2 "安装 nvidia-cudnn-cu${major} 失败"
  libdir="$(
    /usr/bin/python3 - <<'PY'
import pathlib
import sysconfig

candidates = []
paths = sysconfig.get_paths()
for key in ("purelib", "platlib"):
    value = paths.get(key)
    if value:
        candidates.append(pathlib.Path(value) / "nvidia" / "cudnn" / "lib")
version = f"python{sysconfig.get_python_version()}"
candidates.append(
    pathlib.Path.home() / ".local" / "lib" / version / "site-packages" / "nvidia" / "cudnn" / "lib"
)
seen = set()
for lib in candidates:
    if lib in seen:
        continue
    seen.add(lib)
    if any(lib.glob("libcudnn.so.9*")):
        print(lib)
        raise SystemExit(0)
raise SystemExit(1)
PY
  )" || die 2 "安装 nvidia-cudnn-cu${major} 后找不到 libcudnn.so.9"
  printf '%s\n' "$libdir" | sudo tee /etc/ld.so.conf.d/nvidia-cudnn.conf >/dev/null
  sudo ldconfig
  so9="$(lookup_cudnn_so9)"
  [[ -n "$so9" && -e "$so9" ]] || die 2 "找不到 libcudnn.so.9。nvblox 要链接 -lcudnn。"
  ensure_cudnn_soname "$so9"
}

install_torch_jetson() {
  local torch_url vision_url
  torch_url="https://pypi.jetson-ai-lab.io/jp6/cu129/+f/f36/0db283b1249b3/torch-2.8.0-cp312-cp312-linux_aarch64.whl#sha256=f360db283b1249b36a97b332bf8688917d9c7dbde4bc5120a03ae7a7e5a5d32c"
  vision_url="https://pypi.jetson-ai-lab.io/jp6/cu129/+f/255/341cb5beb4673/torchvision-0.23.0-cp312-cp312-linux_aarch64.whl#sha256=255341cb5beb4673f0f1a26061105623f17a2b32188478c68b3f2e1a897d49a2"
  /usr/bin/python3 -m pip install --break-system-packages \
    -i https://pypi.tuna.tsinghua.edu.cn/simple \
    "$torch_url" \
    || die 2 "下载或安装 torch 2.8.0 失败"
  /usr/bin/python3 -m pip install --break-system-packages \
    -i https://pypi.tuna.tsinghua.edu.cn/simple \
    "$vision_url" \
    || die 2 "下载或安装 torchvision 0.23.0 失败"
}

install_torch_from_index() {
  local index="$1"
  /usr/bin/python3 -m pip install --break-system-packages torch torchvision \
    --index-url "$index" \
    || die 2 "从 ${index} 安装 torch 失败。请设置 TORCH_INDEX_URL。"
}

# lerobot 要求 torch>=2.7。已能导入则跳过。
# TORCH_INDEX_URL 优先。否则 aarch64 用 Jetson AI Lab wheel，x86_64 按 CUDA 主版本选官方 index。
ensure_torch() {
  local major index
  if /usr/bin/python3 -c 'import importlib; importlib.import_module("torch")' >/dev/null 2>&1; then
    return 0
  fi
  if [[ -n "${TORCH_INDEX_URL:-}" ]]; then
    echo "系统 Python 3.12 没有 torch，正在从 ${TORCH_INDEX_URL} 安装"
    install_torch_from_index "$TORCH_INDEX_URL"
  elif [[ "$(uname -m)" == "aarch64" ]]; then
    echo "系统 Python 3.12 没有 torch，正在下载 torch 2.8.0 和 torchvision 0.23.0"
    install_torch_jetson
  elif [[ "$(uname -m)" == "x86_64" ]]; then
    major="$(cuda_major)" || die 2 "无法从 nvcc 读取 CUDA 主版本。请设置 TORCH_INDEX_URL。"
    case "$major" in
      13) index="https://download.pytorch.org/whl/cu130" ;;
      12) index="https://download.pytorch.org/whl/cu128" ;;
      *) die 2 "CUDA ${major} 没有对应的 PyTorch 官方 index。请设置 TORCH_INDEX_URL。" ;;
    esac
    echo "系统 Python 3.12 没有 torch，正在从 ${index} 安装"
    install_torch_from_index "$index"
  else
    die 2 "架构 $(uname -m) 没有默认的 torch 安装方式。请设置 TORCH_INDEX_URL。"
  fi
  /usr/bin/python3 -c 'import importlib; importlib.import_module("torch")' >/dev/null 2>&1 \
    || die 2 "torch 安装后仍无法导入"
}

step "编译并安装 nvblox"
if [[ "$SKIP_NVBLOX" -eq 1 ]]; then
  echo "skip"
else
  [[ -f src/slam/nvblox/CMakeLists.txt ]] || die 2 "缺少 src/slam/nvblox。先去掉 --skip-fetch，让 vcs import 拉下来。"
  export PATH="/usr/bin:${PATH}"
  ensure_cudnn_link_name
  command -v lsb_release >/dev/null 2>&1 || sudo apt-get install -y lsb-release
  cmake -S src/slam/nvblox -B src/slam/nvblox/build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CUDA_ARCHITECTURES="$CUDA_ARCH" \
    -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc \
    -DBUILD_PYTORCH_WRAPPER=OFF \
    -DBUILD_RENDERER=OFF \
    -DBUILD_TESTING=OFF
  cmake --build src/slam/nvblox/build -j"${NVBLOX_JOBS:-2}"
  cmake --install src/slam/nvblox/build --prefix "$ROOT/deps/nvblox"
  # 上游把包配置装到 share/nvblox/cmake。相对路径按 lib/cmake/nvblox 计算，复制过去才能被 find_package 用。
  mkdir -p "$ROOT/deps/nvblox/lib/cmake/nvblox"
  cp "$ROOT/deps/nvblox/share/nvblox/cmake/"nvblox*.cmake \
    "$ROOT/deps/nvblox/lib/cmake/nvblox/"
  # 模板代码会在调用方实例化 glog。静态库没有被 cmake --install 装出来。
  cp src/slam/nvblox/build/_deps/ext_glog-build/libglog.a \
    src/slam/nvblox/build/_deps/ext_gflags-build/libgflags_nothreads.a \
    "$ROOT/deps/nvblox/lib/"
  [[ -f "$ROOT/deps/nvblox/lib/libnvblox_lib.so" ]] || die 4 "未生成 deps/nvblox/lib/libnvblox_lib.so"
  [[ -f "$ROOT/deps/nvblox/lib/cmake/nvblox/nvbloxConfig.cmake" ]] || die 4 "未生成 deps/nvblox/lib/cmake/nvblox/nvbloxConfig.cmake"
fi

step "colcon 编译 ROS 包"
if [[ "$SKIP_COLCON" -eq 1 ]]; then
  echo "skip"
else
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
  PATH="/usr/bin:${PATH}" colcon build \
    --packages-up-to robot_sensor_bringup robot_slam_bringup nvblox_ros2 lekiwi_ros2 robot_navigation_bringup \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
fi

step "安装 ffmpeg、键盘遥控和 lerobot"
if [[ "$SKIP_LEROBOT" -eq 1 ]]; then
  echo "skip"
else
  [[ -f src/control/lerobot/pyproject.toml ]] || die 2 "缺少 src/control/lerobot"
  export PATH="/usr/bin:${PATH}"
  if ! dpkg -s ffmpeg >/dev/null 2>&1 \
      || ! dpkg -s ros-jazzy-teleop-twist-keyboard >/dev/null 2>&1 \
      || ! dpkg -s ros-jazzy-nav2-map-server >/dev/null 2>&1 \
      || ! dpkg -s ros-jazzy-nav2-lifecycle-manager >/dev/null 2>&1 \
      || ! dpkg -s ros-jazzy-nav2-bringup >/dev/null 2>&1; then
    sudo apt-get update
    dpkg -s ffmpeg >/dev/null 2>&1 || sudo apt-get install -y ffmpeg
    dpkg -s ros-jazzy-teleop-twist-keyboard >/dev/null 2>&1 \
      || sudo apt-get install -y ros-jazzy-teleop-twist-keyboard
    dpkg -s ros-jazzy-nav2-map-server >/dev/null 2>&1 \
      || sudo apt-get install -y ros-jazzy-nav2-map-server
    dpkg -s ros-jazzy-nav2-lifecycle-manager >/dev/null 2>&1 \
      || sudo apt-get install -y ros-jazzy-nav2-lifecycle-manager
    dpkg -s ros-jazzy-nav2-bringup >/dev/null 2>&1 \
      || sudo apt-get install -y ros-jazzy-nav2-bringup
  fi
  ensure_torch
  /usr/bin/python3 -m pip install --break-system-packages -e "src/control/lerobot[lekiwi]"
fi

step "固定 NumPy 1.26"
# cv_bridge 按 NumPy 1.x 编译。
# lerobot 的依赖会把 ~/.local 里的 NumPy 升到 2.x，图像桥接会段错误。
/usr/bin/python3 -m pip install --user --break-system-packages \
  -i https://pypi.tuna.tsinghua.edu.cn/simple \
  'numpy>=1.24,<1.27'

step "自检"
check_failed=0
if [[ "$SKIP_COLCON" -eq 1 ]]; then
  echo "skip: ROS 包检查"
else
  set +e
  (
    set -euo pipefail
    set +u
    # shellcheck disable=SC1091
    source "$ROOT/install/setup.bash"
    set -u
    for pkg in orbbec_camera ldlidar_stl_ros2 cartographer_ros robot_sensor_bringup robot_slam_bringup nvblox_ros2 robot_navigation_bringup; do
      ros2 pkg prefix "$pkg" >/dev/null
      echo "ok: $pkg"
    done
  )
  if [[ "$?" -ne 0 ]]; then
    echo "自检失败: ROS 包未安装完整" >&2
    check_failed=1
  fi
  set -e
fi

if [[ "$SKIP_NVBLOX" -eq 1 ]]; then
  echo "skip: nvblox 安装检查"
else
  if [[ -f "$ROOT/deps/nvblox/lib/libnvblox_lib.so" \
      && -f "$ROOT/deps/nvblox/lib/cmake/nvblox/nvbloxConfig.cmake" ]]; then
    echo "ok: deps/nvblox"
  else
    echo "自检失败: deps/nvblox 缺少库或 CMake 配置" >&2
    check_failed=1
  fi
  if ldconfig -p | grep -q 'libcudnn\.so\.9 '; then
    echo "ok: $(ldconfig -p | awk '/libcudnn\.so\.9 / { print; exit }')"
  else
    echo "自检失败: ldconfig 找不到 libcudnn.so.9" >&2
    check_failed=1
  fi
fi

if grep -qF 'mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu' /etc/apt/sources.list.d/ros2.list; then
  echo "ok: ROS apt 清华源"
else
  echo "自检失败: ROS apt 不是清华源" >&2
  check_failed=1
fi

if command -v tmux >/dev/null 2>&1; then
  echo "ok: tmux $(command -v tmux)"
else
  echo "自检失败: tmux 未安装" >&2
  check_failed=1
fi

if dpkg -s ros-jazzy-foxglove-bridge >/dev/null 2>&1; then
  echo "ok: ros-jazzy-foxglove-bridge"
else
  echo "自检失败: ros-jazzy-foxglove-bridge 未安装" >&2
  check_failed=1
fi

if [[ "$SKIP_LEROBOT" -eq 1 ]]; then
  echo "skip: lerobot 导入检查"
else
  set +e
  ffmpeg_line="$(ffmpeg -version | head -n 1)"
  lerobot_version="$(
    /usr/bin/python3 -c "import lerobot; print(lerobot.__version__)"
  )"
  rc=$?
  set -e
  if [[ "$rc" -ne 0 || -z "$ffmpeg_line" || -z "$lerobot_version" ]]; then
    echo "自检失败: ffmpeg 或 import lerobot" >&2
    check_failed=1
  else
    echo "ok: $ffmpeg_line"
    echo "ok: lerobot ${lerobot_version}"
  fi
fi

if [[ "$SKIP_CUVSLAM" -eq 1 ]]; then
  echo "skip: cuvslam 导入检查"
else
  set +e
  version="$(
    PYTHONPATH="$ROOT/build/cuvslam_py312${PYTHONPATH:+:$PYTHONPATH}" \
      LD_LIBRARY_PATH="$ROOT/build/cuvslam_py312/cuvslam:$ROOT/src/slam/cuVSLAM/build/bin${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
      /usr/bin/python3 -c "import cuvslam; print(cuvslam.get_version())"
  )"
  rc=$?
  set -e
  if [[ "$rc" -ne 0 || -z "$version" ]]; then
    echo "自检失败: import cuvslam" >&2
    check_failed=1
  else
    echo "ok: cuvslam ${version}"
  fi
fi

if [[ "$check_failed" -ne 0 ]]; then
  exit 4
fi

cat <<'EOF'

自检通过。下一步（容器内）:

  source install/setup.bash
  ros2 launch robot_sensor_bringup robot_sensor_bringup.launch.py
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml

宿主机上安装相机 udev 规则（设备节点权限由宿主机决定）:

  sudo bash deployment/host/install_orbbec_udev.sh
EOF
