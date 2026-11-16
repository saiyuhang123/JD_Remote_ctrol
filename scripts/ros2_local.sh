#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
KYBOT_WS="${KYBOT_WS:-/home/nvidia/kybot_ws}"
if [[ -f "$KYBOT_WS/install/setup.bash" ]]; then source "$KYBOT_WS/install/setup.bash"; fi
source "$PROJECT_ROOT/ros2_ws/install/setup.bash"
source "$PROJECT_ROOT/config/ros_domain.sh"
exec ros2 "$@"
