# lekiwi_nav_ws

![Demo](assets/simulation.png)

基于isaacsim进行仿真：<https://www.bilibili.com/video/BV1cj1ez8E37>

真机运行：<https://www.bilibili.com/video/BV12Uk4zkEJK>

开发容器：ROS 2 Jazzy（系统 Python 3.12）、宿主机 `/usr/local/cuda`、Jetson 驱动由 NVIDIA Container Toolkit 挂入。Orbbec Gemini 335 的 ROS 驱动在 `src/sensor_driver/OrbbecSDK_ROS2`。PyCuVSLAM 用 `/opt/cuvslam-venv`（Python 3.10）跑 `src/slam/cuVSLAM/examples/orbbec/run_rgbd.py`。

本机访问 `registry-1.docker.io` 会 TLS 超时，镜像从 `docker.m.daocloud.io/library/ubuntu:24.04` 构建，并安装与官方 `osrf/ros:jazzy-ros-base` 相同的 `ros-jazzy-ros-base`。

`src/` 下的子仓库由 [`repos/`](repos/README.md) 里的 `*.repos` 管理，不提交进本工作空间。已有检出时 `vcs import` 会跳过。

```bash
vcs import < repos/sensor_driver.repos
vcs import < repos/slam.repos
vcs import < repos/control.repos
```
如果因为网络问题下载不顺利，只需要吧这些仓库手动下载到指定目录即可


## 进入容器

```bash
cp .env.example .env
docker compose -f docker-compose.dev.yaml build run-dev
./run-dev.sh
```

## 首次初始化

`./run-dev.sh` 进入容器后，在 `/overlay_ws/lekiwi_nav_ws` 执行一次：

```bash
bash scripts/init_workspace.sh
```

脚本会安装 `vcstool` 和 `git-lfs`，按 [`repos/`](repos/README.md) 拉取子仓库（已有目录跳过），打上已知修复（`cartographer_ros` 的 gflags 补丁、检查 `ldlidar` 的 `pthread.h`），源码编译 cuVSLAM 和 Python 3.12 绑定、编译 nvblox 并把 `nvblox_torch` 装进系统 Python 3.12，再 `colcon` 编译传感器和 SLAM 的 ROS 包。然后用 apt 安装 `ffmpeg`，并把 `lerobot[lekiwi]` 以可编辑方式装进系统 Python 3.12。可以重复执行。nvblox 的 PyTorch 封装要求 `torch<=2.9.1`。系统 Python 没有 torch 时，aarch64 从 Jetson AI Lab 安装 torch 2.8.0 和 torchvision 0.23.0，x86_64 按 CUDA 主版本从 PyTorch 官方 index 安装。设置 `TORCH_INDEX_URL` 时两种架构都用该地址。

如果因为网络等原因不成功，可以多试几次

跳过其中一段：

```bash
bash scripts/init_workspace.sh --skip-fetch
bash scripts/init_workspace.sh --skip-cuvslam
bash scripts/init_workspace.sh --skip-nvblox
bash scripts/init_workspace.sh --skip-colcon
bash scripts/init_workspace.sh --skip-lerobot
```

Orin Nano 内存不够时：`JOBS=4 bash scripts/init_workspace.sh`。nvblox 的 nvcc 默认只用 2 个并行（`NVBLOX_JOBS`）。CUDA 架构未设置时按 `nvidia-smi` 的 compute_cap 探测，可用 `CUDA_ARCH` 覆盖。

产物：

| 路径 | 内容 |
|------|------|
| `src/slam/cuVSLAM/build/bin/libcuvslam.so` | cuVSLAM 核心库 |
| `build/cuvslam_py312/cuvslam/` | 系统 Python 3.12 的绑定。容器入口会把它加进 `PYTHONPATH` |
| `build/nanobind_py/` | 编译绑定用的 nanobind |
| `build/pycuvslam/` | 绑定的 CMake 构建目录 |
| `src/slam/nvblox/build/nvblox/libnvblox_lib.so` | nvblox 核心库 |
| `src/slam/nvblox/build/nvblox_torch/cpp/libpy_nvblox.so` | nvblox 的 PyTorch 封装 |
| `install/` | colcon 安装前缀 |

相机的 udev 规则仍在宿主机执行：`sudo bash deployment/host/install_orbbec_udev.sh`。

## 仿真环境搭建

1. 下载对应的仿真环境：https://huggingface.co/datasets/spatialverse/InteriorAgent/tree/main/kujiale_0004

2. 放在指定目录下 src/simulation/assets/enviroments/InteriorAgent/kujiale_0004 。

## 传感器 bringup

`src/sensor_driver/robot_sensor_bringup` 用一份 YAML 启动 Orbbec Gemini 335 和 LD06，并发布静态 TF。分辨率、结构光（`enable_laser`）、某个传感器开不开、外参，都改 `config/`，不用改 launch。说明见 [`src/sensor_driver/robot_sensor_bringup/README.md`](src/sensor_driver/robot_sensor_bringup/README.md)。

容器内：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-select robot_sensor_bringup \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch robot_sensor_bringup robot_sensor_bringup.launch.py
```

`--symlink-install` 让本包 `install/` 里的 yaml 指向源码。改已有配置后重新启动 launch 即可，不必再编译。

这个 launch 会独占相机和 `/dev/ttyUSB0`。不要同时再跑下面的单独相机 launch，也不要再跑 `ld06.launch.py`。

## SLAM bringup

`src/slam/robot_slam_bringup` 用本包的 Lua 启动 2D Cartographer（只吃 `/scan`）。`cartographer` 和 `cartographer_ros` 由 `repos/slam.repos` 固定到上游 commit，不要改那两个目录。说明见 [`src/slam/robot_slam_bringup/README.md`](src/slam/robot_slam_bringup/README.md)。

```bash
vcs import < repos/slam.repos
git -C src/slam/cartographer_ros apply \
  "$PWD/src/slam/robot_slam_bringup/patches/0001-gflags-declare.patch"
```

上游 `cartographer_node` 会因 gflags 重复注册直接退出，这个补丁只改声明方式。已经打过就不用再打。

容器内（传感器 bringup 已经在跑）：

```bash
source /opt/ros/jazzy/setup.bash
PATH="/usr/bin:${PATH}" colcon build --packages-up-to robot_slam_bringup \
  --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch robot_slam_bringup cartographer_slam.launch.py
```

`--symlink-install` 让本包 `install/` 里的 yaml 和 lua 指向源码。改这些配置后重新启动 launch 即可，不必再编译。

建图节点还在跑时保存地图：

```bash
bash src/slam/robot_maps/cartographer/generate_map.sh --name myrobot
```

检查地图后设为当前地图，再启动定位。定位默认读 `active_map/my_robot_map.pbstream`：

```bash
bash src/slam/robot_maps/cartographer/set_active_map.sh myrobot_YYYYMMDD
ros2 launch robot_slam_bringup cartographer_localization.launch.py
```

## 相机

ROS 节点和 `run_rgbd.py` 都会独占这台 USB 相机，不要同时开。

```bash
sudo bash deployment/host/install_orbbec_udev.sh
```

容器内：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/sensor_driver/OrbbecSDK_ROS2 --packages-up-to orbbec_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch orbbec_camera gemini_330_series.launch.py
```

另开一个 shell：

```bash
ros2 topic echo --once /camera/color/image_raw
ros2 topic echo --once /camera/depth/image_raw
```

停掉 launch 之后：

```bash
cd src/slam/cuVSLAM/examples/orbbec
/opt/cuvslam-venv/bin/python run_rgbd.py
```
