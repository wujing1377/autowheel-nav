FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    ROS_DISTRO=jazzy \
    TZ=Asia/Shanghai

# The base image has no CA bundle, so the first download stays on plain HTTP.
# After ca-certificates is in, Ubuntu packages come from Aliyun (much faster here).
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates \
    && rm -rf /var/lib/apt/lists/* \
    && sed -i \
      -e 's|http://archive.ubuntu.com/ubuntu|https://mirrors.aliyun.com/ubuntu|g' \
      -e 's|http://security.ubuntu.com/ubuntu|https://mirrors.aliyun.com/ubuntu|g' \
      /etc/apt/sources.list.d/ubuntu.sources

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        gnupg \
        locales \
        git \
        build-essential \
        cmake \
        pkg-config \
        python3-dev \
        python3-numpy \
        python3-matplotlib \
        libeigen3-dev \
        libpcl-dev \
        libomp-dev \
        libgl1 \
        libglx-mesa0 \
        libglu1-mesa \
        mesa-utils \
    && locale-gen en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

COPY ros.key /usr/share/keyrings/ros-archive-keyring.gpg
RUN echo "4a91c49af0d6f0016108b93698782b596c27ccd836937e18e0e36c3347dc602f  /usr/share/keyrings/ros-archive-keyring.gpg" | sha256sum -c - \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu noble main" \
        > /etc/apt/sources.list.d/ros2.list

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-base \
        ros-jazzy-rviz2 \
        ros-jazzy-rviz-default-plugins \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-xacro \
        ros-jazzy-ros-gz \
        ros-jazzy-nav2-bringup \
        ros-jazzy-pointcloud-to-laserscan \
        ros-jazzy-octomap-server \
        ros-jazzy-octomap-msgs \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-tf2-ros \
        ros-jazzy-tf2-geometry-msgs \
        ros-jazzy-pcl-ros \
        ros-jazzy-pcl-conversions \
        ros-jazzy-sensor-msgs-py \
        ros-jazzy-laser-filters \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-robot-localization \
        ros-jazzy-rosbridge-suite \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /workspace
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
