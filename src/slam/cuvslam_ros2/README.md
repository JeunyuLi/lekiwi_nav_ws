# cuvslam_ros2

lekiwi 上 Orbbec Gemini 335 的 cuVSLAM 里程计。`odometry_mode` 为 `rgbd` 时订阅彩色和深度；为 `stereo` 时只订阅左右红外，跟踪器使用 Multicamera，不用 IMU；为 `stereo_imu` 时订阅左右红外，并把 `/camera/accel/sample` 与 `/camera/gyro/sample` 合成一路 IMU。三种模式都看 `use_compressed`：`false` 订阅 `sensor_msgs/Image`，`true` 订阅 `sensor_msgs/CompressedImage`。话题名由参数给出，节点不会自动在后面加 `/compressed`。`cuvslam_ros2_ref` 保留作参考，目录里有 `COLCON_IGNORE`，不会被 colcon 编译。

先启动 `robot_sensor_bringup`。RGBD 需要彩色、深度和 `base_link → camera_color_optical_frame`。纯双目需要左右红外，以及 `camera_left_ir_optical_frame` 到右红外的 TF。双目+IMU 还需要加速度计、陀螺仪，以及到 `camera_gyro_optical_frame` 的 TF。

## 编译

容器内，在 `/overlay_ws/lekiwi_nav_ws`：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-select cuvslam_ros2 \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

cuVSLAM 的 Python 3.12 绑定在 `build/cuvslam_py312`。launch 会把它加进节点的 `PYTHONPATH`。

## 启动

```bash
ros2 launch cuvslam_ros2 cuvslam.launch.py
```

看到 `Warmup complete (30 frames). Tracking started.` 后，`/visual_odom` 和 `map → odom` 开始发布。`provide_odom_frame` 为 true 时，本节点直接发单位的 `odom → base_footprint`，不再查询这条 TF。为 false 时，先按图像时间戳查询；没有其他节点发布时再补单位变换。不会发布 `odom → base_link`。

| 参数 | 默认 |
|------|------|
| `odometry_mode` | `rgbd`（另两值为 `stereo`、`stereo_imu`） |
| `use_compressed` | `true`（`rgbd` 用压缩彩色和 compressedDepth；`stereo_imu` 在 `modes/stereo_imu.yaml` 里设为 `false`，订 `/camera/left_ir/image_raw` 与 `/camera/right_ir/image_raw`。改为 `true` 时话题换成 `/camera/left_ir/image_raw/compressed` 与 `/camera/right_ir/image_raw/compressed`） |
| `reliable_qos` | `true` |
| `publish_tf` | `true` |
| `provide_odom_frame` | `true`（直接发单位 `odom → base_footprint`，不等待外部 TF。`false` 时先按图像时间戳查询） |
| `warmup_frames` | `30` |
| `color_topic` | `/camera/color/image_raw/compressed` |
| `depth_topic` | `/camera/depth/image_raw/compressedDepth` |
| `camera_info_topic` | `/camera/color/camera_info` |
| `camera_optical_frame` | `camera_color_optical_frame` |

地图目录默认是 `~/cuvslam_maps`。没有已保存的地图时不会做重定位。
