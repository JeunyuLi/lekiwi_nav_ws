# lekiwi_ros2

LeKiwi 三轮全向底盘的 ROS 2 驱动。订阅 `/cmd_vel` 驱动三个 STS3215，用编码器发布 `/joint_states`、`/odom_raw`，`publish_tf` 为 `true` 时还发布 `odom → base_footprint`。

没有机械臂。正逆解直接调用 LeRobot 的 `LeKiwi._body_to_wheel_raw` 和 `LeKiwi._wheel_raw_to_body`，本包不另写一套。串口由本节点独占，不要同时跑 `lekiwi_host` 或 `test_base_drive.py`。

## 依赖

容器里需要已经装好 LeRobot（editable）和 `feetech-servo-sdk`。当前是装在 `~/.local`，不在镜像里。轮子 ID 要已经是左 7、后 8、右 9。

`base_footprint → base_link` 由 `robot_sensor_bringup` 发布。本节点只发 `odom → base_footprint`。

## 编译

容器内，在 `/overlay_ws/lekiwi_nav_ws`：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-select lekiwi_ros2 \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 启动

先把底盘架空，再：

```bash
ros2 launch lekiwi_ros2 lekiwi_base.launch.py
```

launch 只有一个参数 `config_dir`，默认是 `share/lekiwi_ros2/config`。`--symlink-install` 让这份安装目录指向源码。改已有的 `config/base/lekiwi.yaml` 后重新启动 launch 即可，不必再编译。`enabled: false` 时只打日志，不起节点。

## 配置

改串口、轮子 ID、轮径、限速、话题名和坐标系，只改 `config/base/lekiwi.yaml`。

| 键 | 默认 | 含义 |
|---|---|---|
| `port_name` | `/dev/ttyACM0` | 飞特总线串口 |
| `left_wheel_id` / `back_wheel_id` / `right_wheel_id` | 7 / 8 / 9 | STS3215 ID |
| `wheel_radius` | 0.05 m | 轮半径 |
| `base_radius` | 0.125 m | 底盘中心到轮子 |
| `max_wheel_raw` | 3000 | 单轮速度上限，超限时三轮等比缩放 |
| `max_linear_mps` | 0.4 | `linear.x`、`linear.y` 限幅 |
| `max_angular_radps` | 1.57 | `angular.z` 限幅 |
| `rate_hz` | 30 | 读编码器、写速度的频率 |
| `cmd_timeout_s` | 0.5 | 超过这个时间没有新的 `/cmd_vel` 就停车 |
| `cmd_vel_topic` | `cmd_vel` | 速度指令 |
| `joint_states_topic` | `joint_states` | 三个轮子的位置和速度 |
| `odom_topic` | `odom_raw` | 轮速计 |
| `odom_frame` | `odom` | 里程计父坐标系 |
| `base_frame` | `base_footprint` | 里程计子坐标系 |
| `publish_tf` | false | 是否发布 `odom → base_footprint` |

`/cmd_vel` 用 `linear.x`、`linear.y`（m/s）和 `angular.z`（rad/s）。`/joint_states` 的 `position` 是编码器累计角（rad，启动时为 0），`velocity` 是 rad/s。`/odom_raw` 的 `twist` 在 `base_footprint` 下。

全向轮打滑会让 `/odom_raw` 漂移。它表示轮子转过的距离。现在 `odom → base_footprint` 由 Cartographer 发布（`provide_odom_frame = true`），所以 `publish_tf` 默认是 `false`。单独跑底盘、没有 SLAM 时，可以改回 `true`。
