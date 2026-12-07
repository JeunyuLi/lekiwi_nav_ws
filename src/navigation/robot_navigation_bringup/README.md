# robot_navigation_bringup

lekiwi 的 Nav2。只启动导航栈。定位节点已经在发 `/map` 和 `map → odom → base_footprint`。本包不再起 `map_server`，也不启动相机、雷达、SLAM、nvblox 或底盘。

`slam:=cartographer` 时局部避障订阅 `/scan`。`slam:=cuvslam` 时局部避障订阅 `/nvblox/esdf_costmap`。

## 编译

容器内，在 `/overlay_ws/lekiwi_nav_ws`：

```bash
sudo apt-get install -y ros-jazzy-nav2-bringup
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-select robot_navigation_bringup \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

新增 `config/cartographer.yaml` 或 `config/cuvslam.yaml` 后需要再编一次，符号链接才会出现在 `install/`。改已有 yaml 的内容后重新启动 launch 即可。

## 启动顺序

1. `ros2 launch robot_sensor_bringup robot_sensor_bringup.launch.py`
2. `ros2 launch lekiwi_ros2 lekiwi_base.launch.py`
3. 定位，二选一：
   - `ros2 launch robot_slam_bringup cartographer_localization.launch.py`
   - `ros2 launch robot_slam_bringup cuvslam_localization.launch.py`，并且 nvblox 已在发 `/nvblox/esdf_costmap`
4. 本包，`slam` 必须和上面的定位一致：

```bash
ros2 launch robot_navigation_bringup navigation.launch.py slam:=cartographer
ros2 launch robot_navigation_bringup navigation.launch.py slam:=cuvslam
```

不写 `slam` 时默认 `cartographer`。其他取值会直接退出。

Cartographer 定位读 `src/slam/robot_maps/cartographer/active_map/my_robot_map.yaml`。cuVSLAM 定位读 `src/slam/robot_maps/cuvslam/active_map/nvblox_map.yaml`。

RViz 里用 2D Goal Pose。动作名是 `navigate_to_pose`。局部控制器是 MPPI（`nav2_mppi_controller::MPPIController`），插件 id 仍是 `FollowPath`。速度经过平滑后发到 `/cmd_vel`，线速度上限 0.4 m/s，角速度上限 1.57 rad/s。

## 代价地图

| 地图 | 层 | Cartographer | cuVSLAM |
|------|----|--------------|---------|
| 全局 | `static_layer` + `inflation_layer` | 定位 launch 的 `/map` | 定位 launch 的 `/map` |
| 局部 | 障碍层 + `inflation_layer` | `/scan` | `/nvblox/esdf_costmap` |

局部窗口 3 m × 3 m，分辨率 0.05 m，机器人半径 0.20 m，膨胀半径 0.30 m。Cartographer 的雷达障碍记入 0.12 m 到 2.5 m。
