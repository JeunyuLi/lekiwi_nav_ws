#!/bin/bash
# 用法:
#   ./set_active_map.sh MAP_FOLDER          # 将 active_map 指向 MAP_FOLDER
#   ./set_active_map.sh --list              # 列出可切换的地图目录
#   ./set_active_map.sh --show              # 显示当前 active_map 指向
#
# 例: ./set_active_map.sh myrobot_20261005
# 定位 launch 默认读 active_map/my_robot_map.pbstream，切换后不用改 launch。

set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
ACTIVE_LINK="${SCRIPT_DIR}/active_map"
MAP_STEM="my_robot_map"

usage() {
    echo "用法: $0 MAP_FOLDER"
    echo "      $0 --list"
    echo "      $0 --show"
    echo "      $0 -h|--help"
    echo ""
    echo "  MAP_FOLDER  相对 cartographer/ 的目录名，或绝对/相对路径"
    echo "  --list      列出含 ${MAP_STEM}.{pbstream,yaml,pgm} 的候选目录"
    echo "  --show      显示当前 active_map 状态"
}

show_active() {
    if [ -L "$ACTIVE_LINK" ]; then
        target=$(readlink "$ACTIVE_LINK")
        echo "active_map -> ${target}"
        if [ -d "${SCRIPT_DIR}/${target}" ] || [ -d "$target" ]; then
            echo "目标存在: 是"
        else
            echo "目标存在: 否（断链）"
        fi
    elif [ -d "$ACTIVE_LINK" ]; then
        echo "active_map 是真实目录（尚未改为符号链接）: ${ACTIVE_LINK}"
    elif [ -e "$ACTIVE_LINK" ]; then
        echo "active_map 存在但既非目录也非符号链接: ${ACTIVE_LINK}"
    else
        echo "active_map 不存在"
    fi
}

list_maps() {
    local found=0
    shopt -s nullglob
    for dir in "${SCRIPT_DIR}"/*/; do
        name=$(basename "$dir")
        if [ "$name" = "active_map" ] || [[ "$name" == active_map.bak_* ]]; then
            continue
        fi
        if [ -f "${dir}${MAP_STEM}.pbstream" ] \
            && [ -f "${dir}${MAP_STEM}.yaml" ] \
            && [ -f "${dir}${MAP_STEM}.pgm" ]; then
            marker=""
            if [ -L "$ACTIVE_LINK" ] && [ "$(readlink "$ACTIVE_LINK")" = "$name" ]; then
                marker="  (active)"
            fi
            echo "${name}${marker}"
            found=1
        fi
    done
    shopt -u nullglob
    if [ "$found" -eq 0 ]; then
        echo "未找到可用地图目录（需含 ${MAP_STEM}.{pbstream,yaml,pgm}）"
    fi
}

resolve_target_dir() {
    local arg="$1"
    if [ -d "$arg" ]; then
        (cd "$arg" && pwd)
    elif [ -d "${SCRIPT_DIR}/${arg}" ]; then
        echo "${SCRIPT_DIR}/${arg}"
    else
        echo ""
    fi
}

validate_map_dir() {
    local dir="$1"
    local missing=0
    for ext in pbstream yaml pgm; do
        if [ ! -f "${dir}/${MAP_STEM}.${ext}" ]; then
            echo "缺少: ${dir}/${MAP_STEM}.${ext}"
            missing=1
        fi
    done
    return "$missing"
}

fix_yaml_image() {
    local yaml="${1}/${MAP_STEM}.yaml"
    local current
    current=$(grep -E '^image:' "$yaml" | head -n1 | sed 's/^image:[[:space:]]*//')
    if [ "$current" != "${MAP_STEM}.pgm" ]; then
        sed -i "s|^image:.*|image: ${MAP_STEM}.pgm|" "$yaml"
        echo "已将 ${yaml} 的 image 改为相对路径: ${MAP_STEM}.pgm（原值: ${current}）"
    fi
}

set_active() {
    local arg="$1"
    local target_dir
    target_dir=$(resolve_target_dir "$arg")
    if [ -z "$target_dir" ]; then
        echo "错误: 找不到地图目录: $arg"
        exit 1
    fi

    if ! validate_map_dir "$target_dir"; then
        echo "错误: 目标目录地图文件不完整"
        exit 1
    fi

    fix_yaml_image "$target_dir"

    local target_name
    target_name=$(basename "$target_dir")

    case "$target_dir" in
        "${SCRIPT_DIR}"/*) ;;
        *)
            echo "错误: 目标目录必须位于 ${SCRIPT_DIR}/ 下"
            exit 1
            ;;
    esac

    if [ "$target_name" = "active_map" ]; then
        echo "错误: 不能将 active_map 指向自身"
        exit 1
    fi

    if [ -L "$ACTIVE_LINK" ]; then
        rm -f "$ACTIVE_LINK"
    elif [ -d "$ACTIVE_LINK" ]; then
        backup="${SCRIPT_DIR}/active_map.bak_$(date +%Y%m%d%H%M%S)"
        echo "active_map 为真实目录，备份为: ${backup}"
        mv "$ACTIVE_LINK" "$backup"
    elif [ -e "$ACTIVE_LINK" ]; then
        echo "错误: ${ACTIVE_LINK} 存在且无法安全替换"
        exit 1
    fi

    ln -s "$target_name" "$ACTIVE_LINK"
    echo "已更新: active_map -> ${target_name}"
    echo "路径: ${ACTIVE_LINK}"
    echo "定位可直接启动:"
    echo "  ros2 launch robot_slam_bringup cartographer_localization.launch.py"
}

if [[ $# -eq 0 ]]; then
    usage
    exit 1
fi

case "$1" in
    -h|--help)
        usage
        exit 0
        ;;
    --list)
        list_maps
        exit 0
        ;;
    --show)
        show_active
        exit 0
        ;;
    -*)
        echo "未知参数: $1"
        usage
        exit 1
        ;;
    *)
        set_active "$1"
        ;;
esac
