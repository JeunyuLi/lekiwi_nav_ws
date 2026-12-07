#!/bin/bash
# 用法: ./generate_map.sh [--name MAP_NAME]
#   --name: 地图名称前缀，默认 myrobot。例: --name office
#
# 建图节点还在跑时执行。地图写到本脚本所在目录下的 NAME_YYYYMMDD/。
# 容器内这条路径对应宿主机
#   lekiwi_nav_ws/src/slam/robot_maps/cartographer
# 定位使用其中的 my_robot_map.pbstream。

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
            echo "建图节点还在跑时执行。地图目录为 NAME_YYYYMMDD/，文件名是 my_robot_map.*"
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

# 脚本所在目录为地图根目录。文件夹内文件统一叫 my_robot_map.xxx。
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
map_dir="${SCRIPT_DIR}/${map_folder_name}"
echo "map_dir=$map_dir"

mkdir -p "$map_dir"
echo "已创建地图目录: $map_dir"

map_file_name="my_robot_map"
map_path="${map_dir}/${map_file_name}"
echo "地图Path: $map_path"

echo "正在完成轨迹..."
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"

echo "等待轨迹完成..."
sleep 2

echo "正在生成 pbstream 文件..."
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$map_path.pbstream', include_unfinished_submaps: true}"

echo "等待文件写入完成..."
sleep 3

if [ ! -f "$map_path.pbstream" ]; then
    echo "错误: pbstream 文件未生成成功"
    exit 1
fi

echo "正在将 pbstream 转换为地图文件..."
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
    -pbstream_filename="$map_path.pbstream" \
    -map_filestem="$map_path"

if [ -f "$map_path.pgm" ] && [ -f "$map_path.yaml" ]; then
    # map_server 按 yaml 所在目录解析相对 image，避免绝对路径绑死容器或主机。
    sed -i 's|^image:.*|image: my_robot_map.pgm|' "${map_path}.yaml"
    echo "地图生成成功!"
    echo "地图文件位置:"
    echo "  - $map_path.pgm"
    echo "  - $map_path.yaml"
    echo "  - $map_path.pbstream"
else
    echo "pbstream 已保存: $map_path.pbstream（可用于定位）。"
    echo "pgm/yaml 未生成时请排查 cartographer_pbstream_to_ros_map。"
fi

echo ""
echo "当前地图 active_map 未更改。检查通过后切换："
echo "  ${SCRIPT_DIR}/set_active_map.sh ${map_folder_name}"
echo "停掉建图节点后可直接定位，不必再填地图路径："
echo "  ros2 launch robot_slam_bringup cartographer_localization.launch.py"
echo "脚本执行完成!"
