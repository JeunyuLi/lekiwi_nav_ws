#!/bin/bash
# 用法: ./generate_map.sh [--name MAP_NAME]
#   --name: 地图名称前缀，默认 myrobot。例: --name office
#
# 建图节点还在跑时执行。脚本把保存目录设成本脚本所在目录下的
# NAME_YYYYMMDD/，先调用 /nvblox/rebuild_map，再调用 /nvblox/save_map。
# 文件直接写在这个目录里，不读取节点原来的 save_dir。

set -euo pipefail

base_name="myrobot"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --name)
            base_name="$2"
            shift 2
            ;;
        --name=*)
            base_name="${1#*=}"
            shift
            ;;
        -h|--help)
            echo "用法: $0 [--name MAP_NAME]"
            echo "  --name: 地图名称前缀，默认 myrobot"
            echo ""
            echo "建图节点还在跑时执行。地图目录为 NAME_YYYYMMDD/，"
            echo "其中是 nvblox_map.pgm/.yaml/.nvblox。"
            exit 0
            ;;
        *)
            echo "未知参数: $1"
            echo "用法: $0 [--name MAP_NAME]"
            exit 1
            ;;
    esac
done

current_date=$(date +"%Y%m%d")
map_folder_name="${base_name}_${current_date}"
echo "map_folder_name=$map_folder_name"

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
map_dir="${SCRIPT_DIR}/${map_folder_name}"
echo "map_dir=$map_dir"
mkdir -p "$map_dir"
echo "已创建地图目录: $map_dir"

wait_for_node() {
    local node="$1"
    local attempt
    for attempt in $(seq 1 30); do
        if ros2 node list 2>/dev/null | grep -Fxq "$node"; then
            return 0
        fi
        sleep 0.5
    done
    echo "错误: 15 秒内没有发现节点 ${node}"
    echo "请确认 VINS-Fusion_slam.launch.py 已启动，并且和本脚本使用同一个 ROS_DOMAIN_ID。"
    exit 1
}

echo "正在等待建图节点..."
wait_for_node /vins_estimator
wait_for_node /vins_visual_odom
wait_for_node /nvblox_node

echo "正在把保存目录设为 ${map_dir}..."
ros2 param set /nvblox_node save_dir "$map_dir"
ros2 param set /nvblox_node save_name nvblox_map

echo "正在按回环轨迹重建 nvblox 地图..."
rebuild_response=$(ros2 service call /nvblox/rebuild_map std_srvs/srv/Trigger)
printf '%s\n' "$rebuild_response"
if ! printf '%s\n' "$rebuild_response" | grep -Eq 'success=(True|true)|success:[[:space:]]*true'; then
    echo "错误: /nvblox/rebuild_map 未成功"
    exit 1
fi

echo "正在保存 nvblox 栅格..."
nvblox_response=$(ros2 service call /nvblox/save_map std_srvs/srv/Trigger)
printf '%s\n' "$nvblox_response"
if ! printf '%s\n' "$nvblox_response" | grep -Eq 'success=(True|true)|success:[[:space:]]*true'; then
    echo "错误: /nvblox/save_map 未成功"
    exit 1
fi

for ext in pgm yaml nvblox; do
    if [ ! -s "${map_dir}/nvblox_map.${ext}" ]; then
        echo "错误: 未找到栅格文件 ${map_dir}/nvblox_map.${ext}"
        exit 1
    fi
done

sed -i 's|^image:.*|image: nvblox_map.pgm|' "${map_dir}/nvblox_map.yaml"

echo "地图生成成功!"
echo "地图文件位置:"
echo "  - ${map_dir}/nvblox_map.pgm"
echo "  - ${map_dir}/nvblox_map.yaml"
echo "  - ${map_dir}/nvblox_map.nvblox"
echo "脚本执行完成!"
