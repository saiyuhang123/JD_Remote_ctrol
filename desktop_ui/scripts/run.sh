#!/usr/bin/env bash
set -euo pipefail
DESKTOP_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_ROOT="${ROBOT_PROJECT_ROOT:-$(cd -- "$DESKTOP_ROOT/.." && pwd)}"
BUILD_DIR="${DESKTOP_BUILD_DIR:-$DESKTOP_ROOT/build}"
if [[ ! -x "$BUILD_DIR/robot_desktop" ]]; then
  echo "请先运行：$DESKTOP_ROOT/scripts/build.sh" >&2
  exit 1
fi
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
set +u
source /opt/ros/humble/setup.bash
KYBOT_WS="${KYBOT_WS:-/home/nvidia/kybot_ws}"
if [[ -f "$KYBOT_WS/install/setup.bash" ]]; then source "$KYBOT_WS/install/setup.bash"; fi
if [[ -f "$PROJECT_ROOT/ros2_ws/install/setup.bash" ]]; then source "$PROJECT_ROOT/ros2_ws/install/setup.bash"; fi
set -u
export ROBOT_PROJECT_ROOT="$PROJECT_ROOT"
source "$PROJECT_ROOT/config/ros_domain.sh"

offline=0
for argument in "$@"; do
  if [[ "$argument" == "--offline" || "$argument" == "--smoke-test" ]]; then offline=1; fi
done
voice_chain_pid=""
if [[ "${ENABLE_VOICE:-1}" == "1" && "$offline" == "0" ]]; then
  if voice_nodes=$(timeout --kill-after=1s 5s ros2 node list --no-daemon --spin-time 0.5 2>/dev/null); then
    start_brain=true
    start_voice=true
    start_speaker=true
    while IFS= read -r node_name; do
      case "$node_name" in
        /brain_node) start_brain=false ;;
        /voice_client) start_voice=false ;;
        /tts_node) start_speaker=false ;;
      esac
    done <<< "$voice_nodes"
    if [[ "$start_brain" == "true" || "$start_voice" == "true" || "$start_speaker" == "true" ]]; then
      voice_key_file="${VOICE_API_KEY_FILE:-$HOME/.config/deepseek/api_key}"
      setsid ros2 launch voice_client voice_deepseek.launch.py \
        "start_brain:=$start_brain" "start_voice:=$start_voice" "start_speaker:=$start_speaker" \
        "api_key_file:=$voice_key_file" "device:=${VOICE_DEVICE:-pulse}" \
        "max_record_seconds:=${VOICE_MAX_RECORD_SECONDS:-60.0}" \
        "deepseek_voice_id:=${VOICE_TTS_VOICE_ID:-stella}" \
        "end_effector_mode:=${END_EFFECTOR_MODE:-twofinger}" &
      voice_chain_pid=$!
    fi
  else
    echo "语音节点检测未完成，本次跳过语音自动启动。" >&2
  fi
fi

cleanup() {
  if [[ -n "$voice_chain_pid" ]]; then
    kill -- "-$voice_chain_pid" 2>/dev/null || true
    wait "$voice_chain_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$BUILD_DIR/robot_desktop" --resource-dir "$DESKTOP_ROOT" --project-root "$PROJECT_ROOT" "$@"
