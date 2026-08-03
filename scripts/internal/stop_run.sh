#!/usr/bin/env bash
# run.sh 内部使用：只停止正式导航、完整任务或视觉专项，不匹配标定/建图会话。
# 只清理有本项目归属证据的进程，并在退出前发布一次零速度。

set -eo pipefail
source /opt/ros/noetic/setup.bash
set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

process_belongs_to_workspace() {
  local pid="$1"
  local cwd command_line prefix first_prefix
  # 叠加工作空间可能同时出现在环境变量后部；只认第一个 overlay，避免把
  # restaurant_2026_ws_copy 误归属到它所叠加的正式工作空间。
  if [[ -r "/proc/${pid}/environ" ]]; then
    prefix="$(tr '\0' '\n' 2>/dev/null <"/proc/${pid}/environ" |
      sed -n 's/^CMAKE_PREFIX_PATH=//p' | head -n 1)"
    first_prefix="${prefix%%:*}"
    [[ "$first_prefix" == "$WORKSPACE_ROOT/devel" ]] && return 0
    [[ "$first_prefix" == */restaurant_2026_ws*/devel ]] && return 1

    prefix="$(tr '\0' '\n' 2>/dev/null <"/proc/${pid}/environ" |
      sed -n 's/^ROS_PACKAGE_PATH=//p' | head -n 1)"
    first_prefix="${prefix%%:*}"
    [[ "$first_prefix" == "$WORKSPACE_ROOT/src" ]] && return 0
    [[ "$first_prefix" == */restaurant_2026_ws*/src ]] && return 1
  fi
  if [[ -r "/proc/${pid}/cmdline" ]]; then
    command_line="$(tr '\0' ' ' 2>/dev/null <"/proc/${pid}/cmdline" || true)"
    [[ "$command_line" == *"$WORKSPACE_ROOT/"* ]] && return 0
  fi
  cwd="$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)"
  [[ "$cwd" == "$WORKSPACE_ROOT" || "$cwd" == "$WORKSPACE_ROOT/"* ]] && return 0
  return 1
}

launch_pids=()
while IFS= read -r pid; do
  [[ -n "$pid" ]] || continue
  process_belongs_to_workspace "$pid" && launch_pids+=("$pid")
done < <(pgrep -f '[/]opt/ros/noetic/bin/[r]oslaunch .*restaurant_(navigation_only|2026|vision_guided_pick)\.launch( |$)' || true)

if ((${#launch_pids[@]} == 0)); then
  echo "未发现属于当前工作空间 ${WORKSPACE_ROOT} 的餐厅运行会话；其他副本不会被处理。"
  exit 0
fi

# 只有确认当前工作空间确有 launch 后，才向共享 ROS master 发布一次零速度。
if rosnode list >/dev/null 2>&1; then
  rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}' >/dev/null 2>&1 || true
fi

if ((${#launch_pids[@]} > 0)); then
  echo "正在停止餐厅 roslaunch：${launch_pids[*]}"
  # roslaunch 可能因终端作业控制收到 SIGTSTP 而处于 T 状态。停止态进程无法
  # 处理 SIGINT；先恢复它再发送中断，避免主进程和子节点永久残留。
  kill -CONT "${launch_pids[@]}" 2>/dev/null || true
  kill -INT "${launch_pids[@]}" 2>/dev/null || true
fi

for _ in {1..50}; do
  remaining=0
  for pid in "${launch_pids[@]}"; do
    if kill -0 "${pid}" 2>/dev/null; then
      remaining=1
      break
    fi
  done
  ((remaining == 0)) && break
  sleep 0.2
done

for pid in "${launch_pids[@]}"; do
  if kill -0 "${pid}" 2>/dev/null; then
    echo "导航会话未在 10 秒内退出，请检查 PID ${pid}。" >&2
    exit 1
  fi
done

# 不按全局 ROS 节点名清理，因为另一个用户副本可能使用相同节点名。只报告
# 仍能由 /proc 环境或路径证明属于当前工作空间的残留进程。
scoped_residual=""
while IFS= read -r line; do
  [[ -n "$line" ]] || continue
  pid="${line%% *}"
  if process_belongs_to_workspace "$pid"; then
    scoped_residual+="${line}"$'\n'
  fi
done < <(pgrep -af '[r]estaurant_navigation_only_node|[r]estaurant_2026_node|[r]estaurant_vision_guided_pick|[r]estaurant_field_frame_(aligner|publisher)\.py|[r]estaurant_run_logger\.py|[m]ove_base(/move_base|.*__name:=move_base)' || true)
if [[ -n "$scoped_residual" ]]; then
  echo "当前工作空间仍有导航进程残留；为避免误伤其他副本，本脚本没有按全局节点名强杀：" >&2
  printf '%s' "$scoped_residual" >&2
  exit 1
fi

echo "餐厅运行会话已停止。"
