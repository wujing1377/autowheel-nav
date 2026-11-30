#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  printf 'Usage: ./setup-native.sh [--dependencies-only]\n'
  exit 0
fi
mode="${1:-}"
[[ $# -le 1 && ( -z "$mode" || "$mode" == --dependencies-only ) ]] || { printf 'Unexpected arguments\n' >&2; exit 1; }
if (( EUID == 0 )) && [[ "$mode" != --dependencies-only ]]; then
  printf 'Build the workspace as the deployment user.\n' >&2
  exit 1
fi
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 ]] || { printf 'Ubuntu 24.04 is required\n' >&2; exit 1; }
export LANG=C.UTF-8
printf '4a91c49af0d6f0016108b93698782b596c27ccd836937e18e0e36c3347dc602f  %s/scripts/ros.key\n' "$ROOT" | sha256sum -c -
admin=()
if (( EUID != 0 )); then
  sudo -v
  admin=(sudo -n)
fi
"${admin[@]}" install -m 0644 "$ROOT/scripts/ros.key" /usr/share/keyrings/autowheel-ros-archive-keyring.gpg
printf 'deb [arch=%s signed-by=/usr/share/keyrings/autowheel-ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu noble main\n' "$(dpkg --print-architecture)" | "${admin[@]}" tee /etc/apt/sources.list.d/autowheel-ros2.list >/dev/null
"${admin[@]}" apt-get update
"${admin[@]}" apt-get install -y --no-install-recommends \
  ca-certificates curl gnupg build-essential cmake pkg-config \
  python3-dev python3-numpy python3-matplotlib python3-colcon-common-extensions \
  python3-serial python3-yaml socat \
  libeigen3-dev libpcl-dev libpcap-dev libomp-dev libgl1 libglx-mesa0 libglu1-mesa mesa-utils \
  ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-rviz-default-plugins \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro \
  ros-jazzy-ros-gz ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-octomap-server ros-jazzy-octomap-msgs ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions ros-jazzy-sensor-msgs-py ros-jazzy-laser-filters \
  ros-jazzy-robot-localization ros-jazzy-rosbridge-suite ros-jazzy-tf-transformations \
  ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-mcap
if [[ "$mode" == --dependencies-only ]]; then exit 0; fi
if [[ -d "$ROOT/install" ]] && grep -q /workspace "$ROOT/install/setup.bash"; then
  printf 'Container build artifacts detected; move build/install aside before native compilation.\n' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
colcon build --base-paths "$ROOT/src" --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
printf '\nNative setup complete.\n'
