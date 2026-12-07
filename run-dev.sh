#!/usr/bin/env bash
# 宿主机进入 run-dev。已在跑则 exec，否则 up -d 后再 exec。
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_ROOT"

if [[ ! -f .env ]]; then
  echo "缺少 .env。先执行: cp .env.example .env" >&2
  exit 1
fi

if [[ ! -e "${XAUTHORITY:-$HOME/.Xauthority}" ]]; then
  touch "${XAUTHORITY:-$HOME/.Xauthority}"
fi

# 宿主机 cuDNN 只读挂进容器。找不到时挂 CUDA 目录，初始化脚本再改用 pip。
host_cudnn_dir() {
  local arch dir
  case "$(uname -m)" in
    x86_64) arch="x86_64-linux-gnu" ;;
    aarch64) arch="aarch64-linux-gnu" ;;
    *) return 1 ;;
  esac
  for dir in "/usr/lib/${arch}" "/usr/lib/${arch}/nvidia"; do
    if compgen -G "${dir}/libcudnn.so.9*" >/dev/null; then
      printf '%s\n' "$dir"
      return 0
    fi
  done
  return 1
}

if HOST_CUDNN_DIR="$(host_cudnn_dir)"; then
  export HOST_CUDNN_DIR
else
  HOST_CUDNN_DIR=/usr/local/cuda
  export HOST_CUDNN_DIR
fi
echo "HOST_CUDNN_DIR=${HOST_CUDNN_DIR}"

docker compose -f docker-compose.dev.yaml up -d run-dev
exec docker compose -f docker-compose.dev.yaml exec run-dev bash
