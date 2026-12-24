#!/usr/bin/env bash
# 默认启动 BR。DT35_MODEL=tr 复现旧测试，TRACKER_RVIZ=true 打开跟踪器 RViz。
set -e
workspace=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
model=${DT35_MODEL:-br}
rviz=${TRACKER_RVIZ:-false}
delay=${STARTUP_DELAY:-3}
case "$model" in br|tr) ;; *) echo 'DT35_MODEL 只能为 br 或 tr' >&2; exit 2 ;; esac
case "$rviz" in true|false) ;; *) echo 'TRACKER_RVIZ 只能为 true 或 false' >&2; exit 2 ;; esac
cd "$workspace"
source /opt/ros/humble/setup.bash
source "$HOME/livox_ws/install/setup.bash"
source "$workspace/install/setup.bash"
for pkg in livox_ros_driver2 point_lio "${model}_dt35_pointlio" opponent_tracker; do
  ros2 pkg prefix "$pkg" >/dev/null || exit 1
done

# 无图形界面时，四个节点各自写日志，当前终端显示监视器。
if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] && command -v gnome-terminal >/dev/null; then
  graphical=true
else
  graphical=false
  rviz=false
  logs="$HOME/ros2_logs/$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$logs"
  echo "无图形终端，节点日志在 $logs，按 Ctrl+C 停止全部"
  pids=()
  stop_localization_stack() {
    trap - EXIT INT TERM
    if (( ${#pids[@]} )); then
      kill -TERM "${pids[@]}" 2>/dev/null || true
      wait || true
    fi
  }
  trap stop_localization_stack EXIT
  trap 'exit 130' INT TERM
fi

start_robot_terminal() {
  local title=$1
  shift
  echo "启动 $title"
  if $graphical; then
    gnome-terminal --title="$title" -- bash -c '
      cd "$1" || exit 1
      source /opt/ros/humble/setup.bash && source "$HOME/livox_ws/install/setup.bash" && source install/setup.bash || exit 1
      shift
      "$@"
      echo "[$0] 已退出，按回车关闭"
      read -r
    ' "$title" "$workspace" "$@"
  elif [[ $title == localization_monitor ]]; then
    "$@" &
    pids+=("$!")
    wait "$!"
  else
    "$@" >"$logs/$title.log" 2>&1 &
    pids+=("$!")
  fi
}

start_robot_terminal livox_driver ros2 launch livox_ros_driver2 msg_MID360_launch.py
sleep "$delay"
start_robot_terminal point_lio ros2 launch point_lio mapping_mid360.launch.py rviz:=false
sleep "$delay"
start_robot_terminal "${model}_dt35" ros2 launch "${model}_dt35_pointlio" "${model}_dt35_bringup.launch.py"
start_robot_terminal opponent_tracker ros2 launch opponent_tracker tracker.launch.py "rviz:=$rviz" \
  "params_file:=$workspace/src/opponent_tracker/config/tracker.yaml"
start_robot_terminal localization_monitor python3 "$workspace/src/opponent_tracker/tools/localization_monitor.py" "$model"
