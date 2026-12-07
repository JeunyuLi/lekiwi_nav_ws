# robot_sensor_bringup

用一份 YAML 配置启动 Orbbec Gemini 335 和 LD06，并带上 `lekiwi_description` 的机器人模型。`camera_imu_merger` 和 `static_tf_publisher` 是 C++ 节点。主 launch 不再启动 `static_tf_publisher`。`base_link` 到 `base_footprint`、`base_laser`、`camera_link` 以及三个轮子关节都由 `robot_state_publisher` 发布。改分辨率、开关结构光、启停某个传感器，都只改 `config/`，不用改 launch。

## 启动

容器内，工作目录是本工作空间：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-select robot_sensor_bringup \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch robot_sensor_bringup robot_sensor_bringup.launch.py
```

也可以只起其中一块：

```bash
ros2 launch robot_sensor_bringup robot_hardware_sensor_driver.launch.py
ros2 launch lekiwi_description description.launch.py
```

`robot_sensor_static_tf.launch.py` 还在，但默认配置里没有要发的边。传感器 launch 只有一个参数 `config_dir`。工作空间里有源码时，默认读 `src/sensor_driver/robot_sensor_bringup/config`。`--symlink-install` 让 `share/robot_sensor_bringup/config` 也指向这份源码。改已有 YAML 后重启 launch 即可，不用再编译。只有新增配置文件，或改 `CMakeLists.txt`、`package.xml` 时才需要再编译。

看模型：

```bash
rviz2 -d "$(ros2 pkg prefix --share lekiwi_description)/rviz/lekiwi_nav.rviz"
```

Fixed Frame 是 `base_link`。RobotModel 订阅 `/robot_description`，Durability 要是 Transient Local。轮子角度来自底盘节点的 `/joint_states`，只开这个 bringup 时轮子停在零位。

相机和雷达都会独占各自的设备。不要同时再跑 `orbbec_camera` 的 launch，也不要再跑 `ldlidar_stl_ros2` 的 `ld06.launch.py`。`ld06.launch.py` 自己还会发一条 `base_link -> base_laser`，和模型里的同一条边重复。

## 配置

| 文件 | 作用 |
|---|---|
| `config/cameras/orbbec/camera.yaml` | 相机是否启用、分辨率、帧率、`enable_laser`（结构光）、`enable_imu_merger`、安装外参、`camera_info` |
| `config/lidars/ld06.yaml` | 雷达是否启用、串口、`frame_id`、外参 |
| `config/static_tf/other_static_tf.yaml` | 额外静态 TF。`base_link -> base_footprint` 已改由模型发布，这里是空列表 |

`enabled: false` 的传感器不会启动，它的外参也不会发布。启用的条目里不能留 `<FILL_ME>`，否则 launch 立刻报错并带上文件路径。

相机的 `extrinsic.child_frame` 必须是 `<camera_name>_link`。雷达的 `extrinsic.child_frame` 必须等于 `driver.parameters.frame_id`。

`camera_info: {}` 表示内参由设备驱动发布，Orbbec 保持为空。以后的 USB 相机在这里填写 `width`、`height`、`fx`、`fy`、`cx`、`cy`、`distortion_model` 和 `distortion_coefficients`，缺任何一项 launch 都会报错。本包现在不根据这份内参发布 `camera_info`。

主 launch 不启动 `static_tf_publisher`。雷达和相机的 `extrinsic.publish_tf` 是 `false`，数值与 `lekiwi_description` 的 xacro 一致，只作对照。`camera_link` 以下的光学、红外和 IMU 坐标系由 Orbbec 驱动在 `driver.params.publish_tf: true` 时自己发布。

长度单位是 m，姿态角是 rad。`angle_crop_min` / `angle_crop_max` 按 LD06 驱动的原语义，单位是度。

## 默认话题和 TF

- `/camera/color/image_raw`、`/camera/color/camera_info`
- `/camera/depth/image_raw`、`/camera/depth/camera_info`
- `/camera/gyro/sample`、`/camera/accel/sample`（Orbbec 各自只填角速度或线加速度）
- `imu_topic`（默认 `/camera/imu`。`enable_imu_merger: true` 时，由 `camera_imu_merger` 合成的 `sensor_msgs/Imu`，同时带角速度和线加速度；姿态未知，`orientation_covariance[0] = -1`）
- `/scan`（`sensor_msgs/LaserScan`，frame 是 `base_laser`）
- `/robot_description`（`lekiwi_description` 的 `robot_state_publisher`）
- `base_link -> base_footprint`（z = -0.03294 m）
- `base_link -> base_laser`（x = 0.06 m，z = 0.12374928 m）
- `base_link -> camera_link`（x = 0.10571887 m，z = 0.082 m）
- `base_left_wheel`、`base_back_wheel`、`base_right_wheel` 的转角来自底盘 `/joint_states`
- `camera_link` 以下的光学、红外和 IMU 坐标系由 Orbbec 驱动发布
