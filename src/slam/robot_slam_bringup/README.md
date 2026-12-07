# robot_slam_bringup

lekiwi 的 2D Cartographer。只订阅 `/scan`，发布 `/map` 和 TF `map → odom → base_footprint`。

Lua 和 launch 都在这个包里。`src/slam/cartographer` 与 `src/slam/cartographer_ros` 保持上游原样，由 [`repos/slam.repos`](../../../repos/slam.repos) 固定 commit，不要在那两个目录里改代码。

先启动 `robot_sensor_bringup`，让 `/scan` 和 `base_footprint → base_link → base_laser` 已经在发。

## 编译

容器内，在 `/overlay_ws/lekiwi_nav_ws`：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-up-to robot_slam_bringup \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
source install/setup.bash
```

`--symlink-install` 让 `install/` 里的 launch、yaml、lua 指向源码。改 `config/` 之后重新启动对应 launch 即可，不必再编译。只有改 `CMakeLists.txt` 或 `package.xml` 时才需要再跑上面的 colcon。

`cartographer_ros` 从源码编出来，`ros2 pkg prefix cartographer_ros` 应指向 `install/cartographer_ros`，而不是 `/opt/ros/jazzy`。

上游 `7433452` 的 `cartographer_node` 一启动就退出：`collect_metrics` 等 gflags 在 `node_main.cpp` 和库里的 `offline_node.cpp` 各注册一次。`patches/0001-gflags-declare.patch` 把 `node_main.cpp` 改成 `DECLARE`（与 n1 仓库里的修复相同）。新 clone 之后、编译之前打上这个补丁：

```bash
git -C src/slam/cartographer_ros apply \
  "$PWD/src/slam/robot_slam_bringup/patches/0001-gflags-declare.patch"
```

已经打过会报错，忽略即可。

## 建图

```bash
ros2 launch robot_slam_bringup cartographer_slam.launch.py
```

使用 `config/cartographer/mapping.lua`。可选参数：

| 参数 | 默认 |
|------|------|
| `use_sim_time` | `false` |
| `scan_topic` | `/scan` |
| `configuration_directory` | 本包 `share/.../config/cartographer` |
| `resolution` | `0.05`（`/map` 栅格分辨率，米） |

日志里应有 `Added trajectory with ID '0'`。`/map` 大约 1 Hz。

建图节点还在跑时保存地图。脚本会结束轨迹 0，写出 pbstream，并尽量导出 pgm/yaml。目录在 `src/slam/robot_maps/cartographer/NAME_YYYYMMDD/`，文件名是 `my_robot_map.*`。

```bash
bash src/slam/robot_maps/cartographer/generate_map.sh --name myrobot
```

停掉建图节点后，把这份地图设为当前地图。`active_map` 是指向该日期目录的符号链接。

```bash
bash src/slam/robot_maps/cartographer/set_active_map.sh myrobot_YYYYMMDD
```

## cuVSLAM 建图

先启动 `robot_sensor_bringup`。RGBD 需要彩色、深度和 `base_link → camera_color_optical_frame`。双目+IMU 需要左右红外、`/camera/accel/sample`、`/camera/gyro/sample`，以及相机内部 TF。

```bash
ros2 launch robot_slam_bringup cuvslam_slam.launch.py
```

这个 launch 同时启动 `cuvslam_node` 和 `nvblox_node`。公共参数在 `config/cuvslam/base.yaml`。`slam.yaml` 的 `odometry_mode` 决定再加载 `modes/rgbd.yaml`、`modes/stereo.yaml` 或 `modes/stereo_imu.yaml`，最后用 `slam.yaml` 覆盖。这些 yaml 以及 Cartographer 的 lua 改完后重新启动 launch 即可，不必再编译。一种模式建的地图只能用同一模式定位。`enable_slam` 为 true，`auto_localize` 为 false，启动时不加载 `map_folder` 里已有的地图。看到 `Warmup complete` 后，`/visual_odom` 和 `map → odom` 开始发布。

nvblox 订阅 `/visual_odom` 和未压缩的 `/camera/color/image_raw`、`/camera/depth/image_raw`。`/nvblox/occupancy_grid` 是后续导航用的占据栅格，分辨率 0.05 m。`/nvblox/esdf_costmap` 是这一次建图过程中的避障代价图，节点停掉后不再更新。

建图节点还在跑时保存。脚本把这次的保存目录设为 `src/slam/robot_maps/cuvslam/NAME_YYYYMMDD/`，再调用 `/cuvslam/save_map` 和 `/nvblox/save_map`，文件直接写进这个目录。不会改 `active_map`。

```bash
bash src/slam/robot_maps/cuvslam/generate_map.sh --name myrobot
bash src/slam/robot_maps/cuvslam/set_active_map.sh myrobot_YYYYMMDD
```

停掉建图节点后定位。`localization.yaml` 的 `odometry_mode` 同样选择 `modes/rgbd.yaml`、`modes/stereo.yaml` 或 `modes/stereo_imu.yaml`，必须和建图时一致。公共参数仍读 `base.yaml`。不写地图路径时，节点读 `active_map` 里的 `data.mdb`。`enable_slam` 仍为 true，`auto_localize` 为 true。`map_server` 把 `active_map/nvblox_map.yaml` 发到 `/map`，`lifecycle_manager_localization` 负责把它拉起。这个 launch 不启动 nvblox。磁盘上的地图不会被改写，除非再调 `/cuvslam/save_map`。

```bash
ros2 launch robot_slam_bringup cuvslam_localization.launch.py
```

要换一份未激活的地图时，再传 `map_folder:=.../cuvslam/NAME_YYYYMMDD`。日志出现 `Relocalization SUCCESS!` 才算锁上。

## 定位

不写地图路径时，`map_server` 发布 `active_map/my_robot_map.yaml` 到 `/map`。定位不启动 `cartographer_occupancy_grid_node`，新轨迹的子图不会画成另一张地图。

```bash
ros2 launch robot_slam_bringup cartographer_localization.launch.py
```

要换一份未激活的地图时，再传 `load_state_filename:=...pbstream`。已加载的轨迹保持冻结（Cartographer 默认 `load_frozen_state=true`），新轨迹是 ID `1`。配置是 `config/cartographer/localization.lua`。

## 话题

| 话题 | 类型 |
|------|------|
| `/map` | `nav_msgs/OccupancyGrid` |
| `/submap_list` | `cartographer_ros_msgs/msg/SubmapList` |
| `/trajectory_node_list` | `visualization_msgs/msg/MarkerArray` |
| `/scan_matched_points2` | `sensor_msgs/msg/PointCloud2` |
| `/constraint_list` | `visualization_msgs/msg/MarkerArray` |
| `/landmark_poses_list` | `visualization_msgs/msg/MarkerArray` |

坐标系：`tracking_frame=camera_gyro_frame`，`published_frame=base_footprint`，`odom_frame=odom`，`map_frame=map`。跟踪系与 `base_link` 同向，位姿只保留航向。订阅 `/camera/imu`（`camera_imu_merger` 合成的 `sensor_msgs/Imu`，坐标系仍是 `camera_gyro_optical_frame`）。没有轮速里程计。
