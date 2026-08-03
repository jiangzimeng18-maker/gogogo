#!/usr/bin/env bash
# mapping.sh 若因关闭终端、SIGHUP 或异常崩溃而消失，本看门狗只关闭该次
# 建图 roslaunch 的独立进程组，避免 GMapping、RViz 和 rosbag 变成孤儿进程。

set -Eeuo pipefail

OWNER_PID=""
LAUNCH_PID=""
COMPLETION_MARKER=""
LOG_FILE=""
OWNED_PID_FILE=""

die() {
  echo "错误：$*" >&2
  exit 2
}

while (($# > 0)); do
  case "$1" in
    --owner-pid)
      (($# >= 2)) || die "--owner-pid 缺少数值"
      OWNER_PID="$2"
      shift 2
      ;;
    --launch-pid)
      (($# >= 2)) || die "--launch-pid 缺少数值"
      LAUNCH_PID="$2"
      shift 2
      ;;
    --completion-marker)
      (($# >= 2)) || die "--completion-marker 缺少路径"
      COMPLETION_MARKER="$2"
      shift 2
      ;;
    --log-file)
      (($# >= 2)) || die "--log-file 缺少路径"
      LOG_FILE="$2"
      shift 2
      ;;
    --owned-pid-file)
      (($# >= 2)) || die "--owned-pid-file 缺少路径"
      OWNED_PID_FILE="$2"
      shift 2
      ;;
    *)
      die "未知参数：$1"
      ;;
  esac
done

[[ "$OWNER_PID" =~ ^[0-9]+$ ]] || die "owner PID 无效"
[[ "$LAUNCH_PID" =~ ^[0-9]+$ ]] || die "launch PID 无效"
[[ -n "$COMPLETION_MARKER" && -n "$LOG_FILE" && -n "$OWNED_PID_FILE" ]] || \
  die "缺少标记、日志或受控 PID 文件路径"

mkdir -p -- "$(dirname -- "$LOG_FILE")"
touch -- "$LOG_FILE"

process_start_ticks() {
  local pid="$1"
  [[ -r "/proc/$pid/stat" ]] || return 1
  # /proc/<pid>/stat 的命令名可能含空格，先移除最后一个右括号之前的字段。
  local stat_tail
  stat_tail="$(sed 's/^.*) //' "/proc/$pid/stat")" || return 1
  awk '{print $20}' <<<"$stat_tail"
}

OWNER_START_TICKS="$(process_start_ticks "$OWNER_PID")" || die "主脚本 PID 已不存在"
LAUNCH_START_TICKS="$(process_start_ticks "$LAUNCH_PID")" || die "roslaunch PID 已不存在"

same_process() {
  local pid="$1"
  local expected_ticks="$2"
  local current_ticks
  current_ticks="$(process_start_ticks "$pid" 2>/dev/null || true)"
  [[ -n "$current_ticks" && "$current_ticks" == "$expected_ticks" ]]
}

log_line() {
  printf '%s %s\n' "$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)" "$*" >>"$LOG_FILE"
}

stop_auxiliary_role() {
  local wanted_role="$1"
  [[ -r "$OWNED_PID_FILE" ]] || return 0
  local role pid start_ticks command_line
  while IFS=, read -r role pid start_ticks; do
    [[ "$role" == "$wanted_role" && "$pid" =~ ^[0-9]+$ &&
       "$start_ticks" =~ ^[0-9]+$ ]] || continue
    same_process "$pid" "$start_ticks" || continue
    command_line="$(tr '\0' ' ' <"/proc/$pid/cmdline" 2>/dev/null || true)"
    case "$role:$command_line" in
      teleop:*mapping_teleop.py*)
        kill -INT "$pid" 2>/dev/null || true
        sleep 0.3
        kill -TERM "$pid" 2>/dev/null || true
        ;;
      teleop_terminal:*gnome-terminal*|teleop_terminal:*x-terminal-emulator*|teleop_terminal:*xterm*)
        kill -TERM "$pid" 2>/dev/null || true
        ;;
      console_tail:*tail*diagnostics_console.log*)
        kill -TERM "$pid" 2>/dev/null || true
        ;;
      *)
        log_line "拒绝停止不符合角色 $role 的 PID=$pid：$command_line"
        ;;
    esac
  done <"$OWNED_PID_FILE"
}

stop_owned_launch() {
  same_process "$LAUNCH_PID" "$LAUNCH_START_TICKS" || return 0
  local pgid
  pgid="$(ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d '[:space:]')"
  if [[ "$pgid" == "$LAUNCH_PID" ]]; then
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  else
    log_line "roslaunch PGID=$pgid 与 PID 不同，只停止已核验的 PID=$LAUNCH_PID"
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
  fi
  for _ in {1..20}; do
    same_process "$LAUNCH_PID" "$LAUNCH_START_TICKS" || return 0
    sleep 0.25
  done
  if [[ "$pgid" == "$LAUNCH_PID" ]]; then
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
  else
    kill -TERM "$LAUNCH_PID" 2>/dev/null || true
  fi
  for _ in {1..12}; do
    same_process "$LAUNCH_PID" "$LAUNCH_START_TICKS" || return 0
    sleep 0.25
  done
  if [[ "$pgid" == "$LAUNCH_PID" ]]; then
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
  else
    kill -KILL "$LAUNCH_PID" 2>/dev/null || true
  fi
}

log_line "看门狗启动：owner=$OWNER_PID launch=$LAUNCH_PID"
while same_process "$OWNER_PID" "$OWNER_START_TICKS"; do
  [[ ! -e "$COMPLETION_MARKER" ]] || exit 0
  sleep 0.5
done

if [[ -e "$COMPLETION_MARKER" ]]; then
  exit 0
fi

log_line "主脚本异常消失，开始关闭本次建图 roslaunch"
# 先停遥控，尽量让其退出处理器发布零速；再关闭终端包装器和 ROS 资源根。
stop_auxiliary_role teleop
stop_auxiliary_role teleop_terminal
stop_owned_launch
stop_auxiliary_role console_tail
log_line "看门狗清理完成"
