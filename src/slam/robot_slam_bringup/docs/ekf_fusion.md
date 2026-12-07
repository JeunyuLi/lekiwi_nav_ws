# 基于 EKF 的平面里程计与 nvblox 相机位姿

平面定位的 TF 链是 `map → odom → base_footprint`。Cartographer 发布 `map → odom`。`robot_localization` 的 EKF 融合轮速和视觉的平面增量，发布 `odom → base_footprint`。nvblox 的 6 自由度相机位姿不经过这个 EKF，而是在云台零点把 cuVSLAM 世界系对齐到 `map` 之后，直接使用完整的相机位姿。

当前代码还不是这个接法。`config/cartographer/base.lua` 里 `provide_odom_frame = true`，Cartographer 同时发布两条边。`cuvslam_node` 在 `publish_tf:=true` 时发布 `map → odom`。`lekiwi_base_node` 发布 `odom_raw`，并发布 `odom → base_footprint`。`nvblox_node` 订阅 `/visual_odom`，且只查一次 `base → camera`。

## TF 树

```text
map → odom → base_footprint → base_link → camera_color_optical_frame
```

| 边 | 发布者 | 内容 |
|---|---|---|
| `map → odom` | Cartographer | 平面全局修正。扫描匹配更新时重算，两次扫描之间保持不动 |
| `odom → base_footprint` | EKF | 轮速与视觉平面增量融合后的底盘里程计，只有 `x、y、yaw` |
| `base_footprint → base_link` | `robot_sensor_bringup` 静态 TF | 已有。EKF 不要再发到 `base_link` |
| `base_footprint → camera_color_optical_frame` | 云台在零点时的静态外参 | 只用于零点对齐和把相机位姿换成底盘位姿。云台离开零点后，nvblox 不再乘这一条 |

`odom → base_footprint` 只能有一个发布者。启用 EKF 时停掉 `lekiwi_base_node` 的这条 TF。cuVSLAM 不发布 `map → odom`，也不发布 `odom → base_footprint`。

车上没有机体 IMU。Cartographer 的 `tracking_frame` 保持 `base_link`，`use_imu_data` 保持 false。不要把 Gemini 的相机 IMU 姿态送进 EKF 或 Cartographer：云台转动时，这颗 IMU 的 yaw 不是底盘 yaw。重力只能给出相机相对水平面的滚转和俯仰，给不出云台水平转角。

## 视觉位姿怎么进 EKF

cuVSLAM 输出的是相机在它自己世界系里的 6 自由度位姿 `T_vslam_camera`。EKF 只融合底盘的 `x、y、yaw`。6 自由度不直接写入 EKF。

云台停在零点、外参等于该姿态的静态 TF 时，先换到机体坐标系，再投影到地面：

```text
T_vslam_base = T_base_camera(零点) · T_vslam_camera · T_base_camera(零点)⁻¹
```

投影只保留 `x、y、yaw`，发布为 `nav_msgs/Odometry`。相机原点有杆臂，云台还有转角，不能把相机位姿自身的 `x、y、yaw` 当作底盘位姿。

EKF 使用 `robot_localization`，要点如下：

| 项 | 值 |
|---|---|
| `frequency` | `50.0` |
| `two_d_mode` | `true` |
| `publish_tf` | `true` |
| `world_frame` | `odom` |
| `odom_frame` | `odom` |
| `base_link_frame` | `base_footprint` |
| 轮速 | `vx、vy、vyaw`。来源是底盘里程计（默认话题 `odom_raw`），不是一份尚不存在的 `/wheel/twist` |
| 视觉 | 只打开 `x、y、yaw`。`odom0_differential: true` |
| 相机 IMU | 不融合 |

`odom0_differential: true` 只表示用相邻两帧的差，不要求视觉坐标系原点和 `odom` 重合。帧间跳变仍会变成一个很大的增量。因此视觉消息只用 `odom_estimate`。`cuvslam_node` 在重定位成功后会改发 `slam_pose`，这段要关掉。跳变帧加大协方差，让 EKF 的马氏距离门限丢掉该帧。

云台离开零点后，零点外参不再成立，投出来的 `x、y、yaw` 里混有云台转动。这段时间停止把视觉里程计送进 EKF，`odom → base_footprint` 只由轮速积分。云台回到零点后再恢复视觉输入。

## Cartographer

定位配置：

| 选项 | 值 |
|---|---|
| `provide_odom_frame` | `false` |
| `published_frame` | `"odom"` |
| `use_pose_extrapolator` | `false` |
| `lookup_transform_timeout_sec` | `0` |
| `tracking_frame` | `"base_link"` |
| `publish_frame_projected_to_2d` | `true` |
| `use_odometry` | `true` |
| `use_imu_data` | `false` |

`provide_odom_frame = false` 且 `published_frame = "odom"` 时，Cartographer 只发布 `map → odom`。它要先查到 `odom → base_link`，所以 EKF 必须先在发 TF。

`use_odometry = true` 时订阅的话题名是 `odom`。EKF 默认发布 `odometry/filtered`，需要重映射到 `odom`。这只给扫描匹配提供平面先验，不决定谁发 TF。

`use_pose_extrapolator` 必须关掉。打开时发布戳是当前时刻、查询戳是扫描时刻，EKF 的里程计会从 `map → base` 里被消掉。`lookup_transform_timeout_sec = 0` 避免外源 TF 晚几毫秒把节点锁住。

Cartographer 定位一直运行，负责开机重定位和之后的 `x、y、yaw` 修正。当前 `localization.lua` 的全局搜索约 ±30°，得分阈值 0.55，开机仍要一个大致初始位姿。

## nvblox 的 6 自由度位姿

积分每一帧深度时，用的是该帧时间戳下 `camera_color_optical_frame` 在 `map` 里的位姿。深度已对齐到彩色。占据栅格和点云的 `frame_id` 与这个位姿的父坐标系一致。

云台在零点的一帧记下对齐：

```text
T_map_vslam = T_map_odom(t₀) · T_odom_base(t₀) · T_base_camera(零点) · T_vslam_camera(t₀)⁻¹
```

之后每一帧：

```text
T_map_camera(t) = T_map_vslam · T_vslam_camera(t)
```

`T_vslam_camera` 使用完整的 6 自由度 `odom_estimate`。底盘走动和云台转动都在这条轨迹里。不要再乘 EKF 位姿或零点外参，否则底盘运动会算两次。也不能把 cuVSLAM 位姿拆成 `x、y、yaw` 和其余分量，再把其余分量贴到零点外参上。机器人转弯时，世界系欧拉角会耦合，云台没动也会拆出假的俯仰。

`T_map_vslam` 会随视觉漂移变旧。云台回到零点且 Cartographer 跟踪正常时，用上面的对齐式重新计算。云台不在零点时，不能用零点外参做这次重对齐。

cuVSLAM 单独看不到底盘，不能自己维护 `base_footprint → camera`。现有 `_lookup_camera_tf` 只在启动时查一次并缓存。

## 启动顺序

1. `robot_sensor_bringup` 提供 `/scan`、`base_footprint → base_link`，以及云台零点的 `base_footprint → camera_color_optical_frame`。
2. 云台归零并停在该姿态。
3. 停掉底盘节点的 `odom → base_footprint`。轮速仍从 `odom_raw` 送给 EKF。
4. 启动 cuVSLAM（只发 `odom_estimate`）和 EKF，确认 `odom → base_footprint` 已在发。
5. 在零点记下 `T_map_vslam`，启动 nvblox。
6. 启动 Cartographer 定位，由它发布 `map → odom`。
