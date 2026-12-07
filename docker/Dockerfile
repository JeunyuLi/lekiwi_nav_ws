# Docker Hub (registry-1.docker.io) 从本机 TLS 握手超时，拉不到 osrf/ros:jazzy-ros-base。
# 官方该标签就是 Ubuntu 24.04 + ros-jazzy-ros-base，这里用可达的 Ubuntu 镜像按同样的包装出来。
FROM docker.m.daocloud.io/library/ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy \
    CUDA_HOME=/usr/local/cuda \
    PATH=/usr/local/cuda/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    LD_LIBRARY_PATH=/usr/local/cuda/lib64

RUN sed -i \
      -e 's|http://archive.ubuntu.com/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
      -e 's|http://security.ubuntu.com/ubuntu|http://mirrors.tuna.tsinghua.edu.cn/ubuntu|g' \
      -e 's|http://ports.ubuntu.com/ubuntu-ports|http://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports|g' \
      /etc/apt/sources.list.d/ubuntu.sources \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      gnupg \
      sudo \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Jazzy apt（packages.ros.org 从本机可达）。密钥走 Ubuntu keyserver，不依赖 GitHub。
RUN set -eux; \
    key='C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654'; \
    export GNUPGHOME="$(mktemp -d)"; \
    gpg --batch --keyserver keyserver.ubuntu.com --recv-keys "$key"; \
    mkdir -p /usr/share/keyrings; \
    gpg --batch --export "$key" > /usr/share/keyrings/ros2-latest-archive-keyring.gpg; \
    gpgconf --kill all; \
    rm -rf "$GNUPGHOME"; \
    echo "deb [ signed-by=/usr/share/keyrings/ros2-latest-archive-keyring.gpg ] http://packages.ros.org/ros2/ubuntu noble main" \
      > /etc/apt/sources.list.d/ros2.list

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      tmux \
      pkg-config \
      python3-pip \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-argcomplete \
      python3-psutil \
      python3-tabulate \
      python3-yaml \
      software-properties-common \
      libgflags-dev \
      nlohmann-json3-dev \
      libdw-dev \
      libssl-dev \
      libgoogle-glog-dev \
      libeigen3-dev \
      libopencv-dev \
      libyaml-cpp-dev \
      libgl1-mesa-dev \
      libusb-1.0-0 \
      ros-jazzy-ros-base \
      ros-jazzy-image-transport \
      ros-jazzy-image-transport-plugins \
      ros-jazzy-compressed-image-transport \
      ros-jazzy-image-publisher \
      ros-jazzy-camera-info-manager \
      ros-jazzy-diagnostic-updater \
      ros-jazzy-diagnostic-msgs \
      ros-jazzy-statistics-msgs \
      ros-jazzy-xacro \
      ros-jazzy-backward-ros \
      ros-jazzy-cv-bridge \
      ros-jazzy-message-filters \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-sensor-msgs \
      ros-jazzy-tf2-eigen \
      ros-jazzy-pcl-conversions \
      ros-jazzy-urdf \
      ros-jazzy-rosbag2-cpp \
      ros-jazzy-rosbag2-storage \
      ros-jazzy-robot-state-publisher \
      libabsl-dev \
      libceres-dev \
      liblua5.2-dev \
      libprotobuf-dev \
      protobuf-compiler \
      libcairo2-dev \
      libboost-iostreams-dev \
      libpcl-dev \
      libgmock-dev \
      libgtest-dev \
      python3-sphinx \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init || true \
    && rosdep update --rosdistro jazzy || true

# Rerun Viewer 在运行时 dlopen X11 / EGL，ros-base 镜像里没有这些库。
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
      libx11-6 \
      libx11-xcb1 \
      libxcursor1 \
      libxi6 \
      libxrandr2 \
      libxkbcommon0 \
      libxkbcommon-x11-0 \
      libegl1 \
      libgl1 \
      libwayland-client0 \
      libwayland-egl1 \
    && rm -rf /var/lib/apt/lists/*

RUN if id -u 1000 >/dev/null 2>&1; then \
      existing="$(getent passwd 1000 | cut -d: -f1)"; \
      userdel -r "$existing" || userdel "$existing"; \
    fi \
    && getent group 1000 >/dev/null || groupadd -g 1000 devuser \
    && getent group render >/dev/null || groupadd -o -g 104 render \
    && groupadd -f video \
    && useradd --create-home --uid 1000 --gid 1000 --groups video,sudo --shell /bin/bash devuser \
    && echo 'devuser ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/devuser \
    && chmod 0440 /etc/sudoers.d/devuser \
    && mkdir -p /overlay_ws/lekiwi_nav_ws \
    && chown -R devuser:devuser /overlay_ws/lekiwi_nav_ws

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
    && printf '\n# lekiwi_nav_ws\n. /opt/ros/jazzy/setup.bash\n[ -f /overlay_ws/lekiwi_nav_ws/install/setup.bash ] && . /overlay_ws/lekiwi_nav_ws/install/setup.bash\n' \
      >> /home/devuser/.bashrc \
    && chown devuser:devuser /home/devuser/.bashrc

ENV PYTHONUNBUFFERED=1

WORKDIR /overlay_ws/lekiwi_nav_ws
USER devuser
ENTRYPOINT ["/entrypoint.sh"]
