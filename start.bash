#!/usr/bin/env bash
# 默认启动 BR。DT35_MODEL=tr 复现旧测试，TRACKER_RVIZ=true 打开跟踪器 RViz。
# 启动后在本终端输入 stop，可停止所有节点并关闭其它启动终端。
set -e
workspace=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
model=${DT35_MODEL:-br}
rviz=${TRACKER_RVIZ:-true}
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

pids=()
stopping=false
session_dir=$(mktemp -d "${TMPDIR:-/tmp}/point_lio_start.XXXXXX")
export START_SESSION_DIR="$session_dir"

# 统一停止函数。图形模式先通知每个终端里的包装 shell，包装 shell 会关闭 ros2 launch，
# 随后自身退出，所以 gnome-terminal 窗口也会自动关闭。
stop_all() {
  if [[ "$stopping" == true ]]; then
    return
  fi
  stopping=true
  trap - EXIT INT TERM
  touch "$session_dir/stop"
  if (( ${#pids[@]} )); then
    kill -INT "${pids[@]}" 2>/dev/null || true
    sleep 1
    kill -TERM "${pids[@]}" 2>/dev/null || true
    wait || true
  fi
  rm -rf "$session_dir"
  echo "全部节点已停止。"
}
trap stop_all EXIT
trap 'exit 130' INT TERM

# 无图形界面时，四个节点各自写日志，当前终端显示定位监视器。
if [[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] && command -v gnome-terminal >/dev/null; then
  graphical=true
else
  graphical=false
  rviz=false
  logs="$HOME/ros2_logs/$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$logs"
  echo "无图形终端，节点日志在 $logs"
fi

start_robot_terminal() {
  local title=$1
  shift
  echo "启动 $title"
  if $graphical; then
    # --wait 让父脚本能够等到窗口真正关闭。命令本身在包装 shell 中后台运行，
    # 这样包装 shell 可以监听 stop 文件并向对应的 ros2 launch 发送中断信号。
    gnome-terminal --wait --title="$title" -- bash -c '
      title=$0
      root=$1
      shift
      keep_terminal() {
        echo
        echo "[$title] 启动准备失败，窗口暂时保留。"
        echo "返回主终端输入 stop 可关闭全部窗口。"
        bash -i &
        shell_pid=$!
        while kill -0 "$shell_pid" 2>/dev/null; do
          if [[ -f "$START_SESSION_DIR/stop" ]]; then
            kill -TERM "$shell_pid" 2>/dev/null || true
            break
          fi
          sleep 0.2
        done
        wait "$shell_pid" 2>/dev/null || true
      }
      if ! cd "$root"; then
        echo "[$title] 无法进入工作区: $root"
        keep_terminal
        exit 1
      fi
      if ! source /opt/ros/humble/setup.bash || ! source "$HOME/livox_ws/install/setup.bash" || ! source install/setup.bash; then
        echo "[$title] ROS 环境加载失败"
        keep_terminal
        exit 1
      fi
      "$@" &
      command_pid=$!
      echo "$command_pid" > "$START_SESSION_DIR/$title.pid"
      stop_command() {
        kill -INT "$command_pid" 2>/dev/null || true
        for _ in 1 2 3 4 5; do
          kill -0 "$command_pid" 2>/dev/null || return
          sleep 1
        done
        kill -TERM "$command_pid" 2>/dev/null || true
      }
      while kill -0 "$command_pid" 2>/dev/null; do
        if [[ -f "$START_SESSION_DIR/stop" ]]; then
          stop_command
          break
        fi
        sleep 0.2
      done
      command_status=0
      wait "$command_pid" 2>/dev/null || command_status=$?
      rm -f "$START_SESSION_DIR/$title.pid"
      # 节点异常退出时保留窗口，避免错误一闪而过。主终端输入 stop 时关闭这个交互 shell。
      if [[ ! -f "$START_SESSION_DIR/stop" ]]; then
        echo
        echo "[$title] 命令已退出，状态码: $command_status"
        echo "窗口暂时保留，检查上面的错误信息。返回主终端输入 stop 可关闭全部窗口。"
        bash -i &
        shell_pid=$!
        while kill -0 "$shell_pid" 2>/dev/null; do
          [[ -f "$START_SESSION_DIR/stop" ]] && kill -TERM "$shell_pid" 2>/dev/null || true
          sleep 0.2
        done
        wait "$shell_pid" 2>/dev/null || true
      fi
    ' "$title" "$workspace" "$@" &
    pids+=("$!")
  else
    if [[ $title == localization_monitor ]]; then
      "$@" &
      pids+=("$!")
    else
      "$@" >"$logs/$title.log" 2>&1 &
      pids+=("$!")
    fi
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

echo
echo "全部启动完成。输入 stop 后回车，可停止所有节点并关闭其它终端。"
echo "当前模式：${model^^}，跟踪器 RViz：$rviz"
while IFS= read -r command; do
  case "${command,,}" in
    stop|exit|quit) break ;;
    '') ;;
    *) echo "请输入 stop 停止全部节点。" ;;
  esac
done
