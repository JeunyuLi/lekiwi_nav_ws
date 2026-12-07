# nvblox_ros2

lekiwi 上 Orbbec Gemini 335 的 nvblox 建图。节点是 C++ 可执行文件 `nvblox_node`，直接链接 `deps/nvblox` 里的 `nvblox::nvblox_lib`，不再依赖 `nvblox_torch` 或 torch。深度已对齐到彩色，所以订阅未压缩的 `/camera/depth/image_raw` 和 `/camera/color/image_raw`，外参帧是 `camera_color_optical_frame`。位姿来自 `/visual_odom`。

相机和 TF 用 `robot_sensor_bringup`，里程计用 `cuvslam_ros2`。`robot_slam_bringup` 的 `cuvslam_slam.launch.py` 会带上这里的 `nvblox_mapping.launch.py`。

## 编译

先用 `scripts/init_workspace.sh` 把 nvblox C++ 库装到 `deps/nvblox`。容器内，在 `/overlay_ws/lekiwi_nav_ws`：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-select nvblox_ros2 --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
source install/setup.bash
```

## 启动

cuVSLAM 已经在发 `/visual_odom` 之后：

```bash
ros2 launch nvblox_ros2 nvblox_mapping.launch.py
```

日志里应有 `Camera info received — ready to map`。移动相机后出现 `Integrated ... frames`。占据栅格在 `/nvblox/occupancy_grid`。

`integrate_on_keyframe` 为 true 时，在线地图只融合 `/visual_keyframe`。位姿用关键帧消息自带的位姿，不再按 `/visual_odom` 的 0.05 m / 约 3° 门槛逐帧融合。配图会等到深度时间戳不早于关键帧的图像到达，或最多等 3 s，再取 0.05 s 内时间最近的一对。`/nvblox/color_mesh` 仍按 0.5 Hz 检查，但只在上次发布后又有新关键帧融合时才发布。这个参数要求 `cache_frames_for_loop_rebuild` 同时为 true，否则退回 `/visual_odom`。

`cache_frames_for_loop_rebuild` 为 true 时，只在 `/visual_keyframe` 到达后缓存 0.05 s 内最近的深度图和彩色图。重建：

```bash
ros2 service call /nvblox/rebuild_map std_srvs/srv/Trigger
```

成功时消息是 `rebuilt keyframes=<N> fallback=<M>`。它按 `/visual_slam_path` 上同一时间戳的位姿重融，替换在线地图并发布 `/nvblox/color_mesh` 和占据栅格，不写文件。

保存当前地图：

```bash
ros2 service call /nvblox/save_map std_srvs/srv/Trigger
```

文件写到 `~/maps/nvblox_map.yaml`、`.pgm` 和 `.nvblox`。保存不触发重建。
