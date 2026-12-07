# `repos/` — vcs 子仓库清单

`*.repos` 记录子仓库的地址和要跟踪的分支或标签。源码由 `vcs import` 拉到 `src/`，不提交进本工作空间。

| 文件 | 检出路径 | 版本 |
|------|----------|------|
| [`sensor_driver.repos`](sensor_driver.repos) | `src/sensor_driver/OrbbecSDK_ROS2` | 分支 `v2-main` |
| [`sensor_driver.repos`](sensor_driver.repos) | `src/sensor_driver/ldlidar_stl_ros2` | `bf668a89baf722a787dadc442860dcbf33a82f5a` |
| [`slam.repos`](slam.repos) | `src/slam/cuVSLAM` | 标签 `v17.0.0` |
| [`slam.repos`](slam.repos) | `src/slam/cartographer` | `1489fc933b6e0b1da936ca08af462abe559dd02e` |
| [`slam.repos`](slam.repos) | `src/slam/cartographer_ros` | `743345256b43a7fd95765d40c7332b6f31ab66bb` |
| [`slam.repos`](slam.repos) | `src/slam/nvblox` | `24eee4948768682fa1ffb969b881efee4fca29c2` |
| [`slam.repos`](slam.repos) | `src/slam/VINS-Fusion_ros2` | `80692fd1c47be173613707cd9e9ee323fb1232b3` |
| [`control.repos`](control.repos) | `src/control/lerobot` | `ff71cae1ae2d09fd035553c35da65888ed6c8304` |

在工作空间根目录：

```bash
sudo apt-get install python3-vcstool
vcs import < repos/sensor_driver.repos
vcs import < repos/slam.repos
```

目录已经存在时，`vcs import` 会跳过。要按清单更新已有检出，用 `vcs pull`。改清单里的分支或标签后，在对应目录里 `vcs custom --args checkout <version>`，或删掉该目录再 `vcs import`。
