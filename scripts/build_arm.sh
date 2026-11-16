#!/usr/bin/env bash
# Build KYBOT arm/polish and orchestration packages without launching.
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# ROS setup scripts can read unset variables.
set +u
source /opt/ros/humble/setup.bash
KYBOT_WS="${KYBOT_WS:-/home/nvidia/kybot_ws}"
if [[ -f "$KYBOT_WS/install/setup.bash" ]]; then source "$KYBOT_WS/install/setup.bash"; fi
set -u
cd "$project_dir/ros2_ws"
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
export MAKEFLAGS=${MAKEFLAGS:--j2}
colcon build --symlink-install --executor sequential --packages-up-to \
  elite_polish_app kybot_grasp kybot_brain robot_patrol kybot_nav2 \
  --event-handlers console_cohesion+ status- \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DDISTRO_ROS=humble \
  -DBUILD_TESTING=OFF -DPOINT_TYPE=XYZIRT -DDISABLE_PCAP_PARSE=ON -DWITH_LIVOX=OFF \
  "$@"
