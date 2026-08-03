#!/usr/bin/env bash
# 2026 餐厅赛项建图、场地标定与只读预览入口。
# 在本脚本终端输入 q，保存地图并结束本次会话。

set -Eeuo pipefail

# 与运行入口使用同一 UTF-8 环境，避免 ROS/C++ 中文诊断被替换成问号。
export LANG=C.UTF-8
export LC_ALL=C.UTF-8
export PYTHONIOENCODING=UTF-8
export PYTHONUTF8=1

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

entry_usage() {
  cat <<'EOF'
用法：
  bash scripts/mapping.sh map --map-name <名称> [建图参数]
  bash scripts/mapping.sh calibrate
  bash scripts/mapping.sh preview
  bash scripts/mapping.sh manual-map [--check]

子命令：
  map         启动 GMapping、RViz、持久诊断和键盘遥控
  calibrate   人工搬车后执行四点雷达重定位标定
  preview     只读打开正式地图与 field 坐标 RViz
  manual-map  生成正式 1cm 手工地图；--check 只读校验
EOF
}

ENTRY_MODE="${1:-}"
case "$ENTRY_MODE" in
  map)
    shift
    ;;
  calibrate)
    shift
    exec bash "${SCRIPT_DIR}/internal/calibrate_field.sh" "$@"
    ;;
  preview)
    shift
    exec bash "${SCRIPT_DIR}/internal/preview_field.sh" "$@"
    ;;
  manual-map)
    shift
    MANUAL_MAP_GENERATOR="${REPO_ROOT}/src/restaurant_3d_clean/scripts/generate_manual_field_map.py"
    [[ -f "$MANUAL_MAP_GENERATOR" ]] || {
      echo "错误：找不到手工地图生成器：$MANUAL_MAP_GENERATOR" >&2
      exit 1
    }
    if (($# == 1)) && [[ "$1" == "--check" ]]; then
      exec python3 "$MANUAL_MAP_GENERATOR" --check
    fi
    (($# == 0)) || {
      echo "错误：manual-map 只接受可选的 --check" >&2
      exit 1
    }
    command -v flock >/dev/null 2>&1 || {
      echo "错误：找不到 flock，无法安全生成正式地图" >&2
      exit 1
    }
    mkdir -p "${REPO_ROOT}/.deployments"
    exec 8>"${REPO_ROOT}/.deployments/build.lock"
    flock -n 8 || {
      echo "错误：另一个构建或部署事务正在使用该工作空间" >&2
      exit 1
    }
    [[ ! -d "${REPO_ROOT}/.deployments/active.lock" ]] || {
      echo "错误：当前仍有部署事务，拒绝生成正式地图" >&2
      exit 1
    }
    ACTIVE_WORK="$(pgrep -af '[c]atkin_make|[c]atkin build|(^|/)[m]ake( |$)|[c]make --build|[r]oslaunch|[m]ove_base|[s]lam_gmapping' || true)"
    [[ -z "$ACTIVE_WORK" ]] || {
      echo "错误：检测到构建或 ROS 进程，拒绝生成正式地图：$ACTIVE_WORK" >&2
      exit 1
    }
    python3 "$MANUAL_MAP_GENERATOR"
    python3 "$MANUAL_MAP_GENERATOR" --check
    flock -u 8
    exec 8>&-
    exit 0
    ;;
  -h|--help)
    entry_usage
    exit 0
    ;;
  "")
    entry_usage >&2
    exit 1
    ;;
  *)
    echo "错误：未知子命令 $ENTRY_MODE" >&2
    entry_usage >&2
    exit 1
    ;;
esac

if [[ ! -d "${REPO_ROOT}/src/upros_message" || ! -d "${REPO_ROOT}/src/restaurant_3d_clean" ]]; then
  echo "错误：当前目录不是完整的 restaurant_2026_ws 工作区：$REPO_ROOT" >&2
  exit 1
fi
TELEOP_SCRIPT="${SCRIPT_DIR}/internal/mapping_teleop.py"
WATCHDOG_SCRIPT="${SCRIPT_DIR}/internal/mapping_watchdog.sh"
FIELD_VALIDATOR="${REPO_ROOT}/src/restaurant_3d_clean/scripts/field_asset_validator.py"
FIELD_ALIGNMENT_CONFIG="${REPO_ROOT}/src/restaurant_3d_clean/config/field_frame_alignment.yaml"
NOETIC_SETUP="/opt/ros/noetic/setup.bash"

MAP_NAME=""
FORCE=false
LINEAR_SPEED="0.06"
ANGULAR_SPEED="0.15"
SPIN_ANGULAR_SPEED="0.35"
LAUNCH_PID=""
TELEOP_TERMINAL_PID=""
CONSOLE_TAIL_PID=""
WATCHDOG_PID=""
TELEOP_PID_FILE=""
SESSION_LOG_DIR=""
CLEANUP_MARKER=""
WATCHDOG_OWNED_PID_FILE=""
MAP_YAML_BACKUP=""
MAP_PGM_BACKUP=""
FIELD_ALIGNMENT_BACKUP=""
CLEANUP_DONE=false

usage() {
  cat <<'EOF'
用法：
  bash scripts/mapping.sh map --map-name <地图名称> [选项]

启动内容：
  建图必需的 W2A 底盘/雷达/IMU/TF、GMapping、RViz 和独立键盘操控终端。

主终端操作：
  建图完成后，在本脚本所在终端输入 q 并回车：保存地图并退出本次会话。

参数：
  --map-name <name>     保存到 upros_navigation/maps/<name>.yaml/.pgm（必选）
  --force               允许覆盖同名地图
  --linear <m/s>        直行/弧线线速度，默认 0.06
  --angular <rad/s>     弧线角速度，默认 0.15
  --spin-angular <rad/s> j/l 原地旋转角速度，默认 0.35
  -h, --help            显示帮助

示例：
  bash scripts/mapping.sh map --map-name restaurant_field
  bash scripts/mapping.sh map --map-name restaurant_field --linear 0.06 --angular 0.15 --spin-angular 0.35
EOF
}

die() {
  echo "错误：$*" >&2
  exit 1
}

archive_failed_map() {
  local reason="$1"
  local archive_root="$REPO_ROOT/logs/calibration"
  local archive_dir="$archive_root/field_needs_review_$(date -u +%Y%m%dT%H%M%SZ)_${MAP_NAME}"
  if ! mkdir -p -- "$archive_dir"; then
    echo "警告：无法创建失败地图归档目录：$archive_dir" >&2
    return 0
  fi
  [[ ! -f "$MAP_YAML" ]] || cp -p -- "$MAP_YAML" "$archive_dir/" || true
  [[ ! -f "$MAP_PGM" ]] || cp -p -- "$MAP_PGM" "$archive_dir/" || true
  [[ ! -f "$FIELD_ALIGNMENT_REPORT" ]] || \
    cp -p -- "$FIELD_ALIGNMENT_REPORT" "$archive_dir/" || true
  [[ -z "$SESSION_LOG_DIR" || ! -f "$SESSION_LOG_DIR/roslaunch.log" ]] || \
    cp -p -- "$SESSION_LOG_DIR/roslaunch.log" "$archive_dir/" || true
  printf '%s\n' "$reason" >"$archive_dir/reason.txt" || true
  echo "未通过验收的地图诊断副本已保留：$archive_dir" >&2
}

is_positive_bounded_number() {
  local value="$1"
  local upper="$2"
  [[ "$value" =~ ^[0-9]+([.][0-9]+)?$ ]] &&
    awk -v value="$value" -v upper="$upper" 'BEGIN { exit !(value > 0 && value <= upper) }'
}

while (($# > 0)); do
  case "$1" in
    --map-name)
      (($# >= 2)) || die "--map-name 需要一个名称"
      MAP_NAME="$2"
      shift 2
      ;;
    --force)
      FORCE=true
      shift
      ;;
    --linear)
      (($# >= 2)) || die "--linear 需要一个数值"
      LINEAR_SPEED="$2"
      shift 2
      ;;
    --angular)
      (($# >= 2)) || die "--angular 需要一个数值"
      ANGULAR_SPEED="$2"
      shift 2
      ;;
    --spin-angular)
      (($# >= 2)) || die "--spin-angular 需要一个数值"
      SPIN_ANGULAR_SPEED="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "未知参数：$1（使用 --help 查看用法）"
      ;;
  esac
done

[[ -n "$MAP_NAME" ]] || die "必须指定 --map-name"
[[ "$MAP_NAME" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || die "地图名称只允许字母、数字、点、下划线和短横线，且必须以字母或数字开头"
[[ "$MAP_NAME" != *.yaml && "$MAP_NAME" != *.pgm ]] || die "地图名称不要包含 .yaml 或 .pgm 后缀"
is_positive_bounded_number "$LINEAR_SPEED" 0.50 || die "--linear 必须大于 0 且不超过 0.50 m/s"
is_positive_bounded_number "$ANGULAR_SPEED" 1.50 || die "--angular 必须大于 0 且不超过 1.50 rad/s"
is_positive_bounded_number "$SPIN_ANGULAR_SPEED" 1.50 || die "--spin-angular 必须大于 0 且不超过 1.50 rad/s"
[[ -d "$REPO_ROOT/src/upros_message" ]] || die "找不到赛项依赖：$REPO_ROOT/src/upros_message"
[[ -d "$REPO_ROOT/src/restaurant_3d_clean" ]] || die "找不到赛项包：$REPO_ROOT/src/restaurant_3d_clean"
[[ -f "$NOETIC_SETUP" ]] || die "找不到 ROS Noetic：$NOETIC_SETUP"
[[ -f "$REPO_ROOT/devel/setup.bash" ]] || die "工作区尚未编译：$REPO_ROOT/devel/setup.bash"
[[ -f "$TELEOP_SCRIPT" ]] || die "找不到操控脚本：$TELEOP_SCRIPT"
[[ -x "$WATCHDOG_SCRIPT" ]] || die "找不到可执行的建图看门狗：$WATCHDOG_SCRIPT"
[[ -f "$FIELD_VALIDATOR" ]] || die "找不到 field 资产验证器：$FIELD_VALIDATOR"
[[ -f "$FIELD_ALIGNMENT_CONFIG" ]] || die "找不到自动建系配置：$FIELD_ALIGNMENT_CONFIG"
[[ -n "${DISPLAY:-}" ]] || die "当前没有图形桌面 DISPLAY，无法打开 RViz 和操控终端"

MAP_DIR="$REPO_ROOT/src/upros_navigation/maps"
mkdir -p "$MAP_DIR"
MAP_PREFIX="$MAP_DIR/$MAP_NAME"
MAP_YAML="${MAP_PREFIX}.yaml"
MAP_PGM="${MAP_PREFIX}.pgm"
FIELD_ALIGNMENT_REPORT="${MAP_PREFIX}.field.yaml"
if [[ "$FORCE" != true && ( -e "$MAP_YAML" || -e "$MAP_PGM" || -e "$FIELD_ALIGNMENT_REPORT" ) ]]; then
  die "目标地图或坐标报告已存在；如需覆盖请加 --force：$MAP_PREFIX"
fi

set +u
# shellcheck disable=SC1091
source "$NOETIC_SETUP"
# shellcheck disable=SC1091
source "$REPO_ROOT/devel/setup.bash"
set -u

command -v roslaunch >/dev/null 2>&1 || die "找不到 roslaunch"
command -v rosrun >/dev/null 2>&1 || die "找不到 rosrun"
command -v rosnode >/dev/null 2>&1 || die "找不到 rosnode"
command -v rosservice >/dev/null 2>&1 || die "找不到 rosservice"
command -v rospack >/dev/null 2>&1 || die "找不到 rospack"
command -v rostopic >/dev/null 2>&1 || die "找不到 rostopic"
command -v setsid >/dev/null 2>&1 || die "找不到 setsid"
command -v timeout >/dev/null 2>&1 || die "找不到 timeout"
command -v tail >/dev/null 2>&1 || die "找不到 tail"
rospack find map_server >/dev/null 2>&1 || die "找不到 map_server ROS 包"
rospack find rosbag >/dev/null 2>&1 || die "找不到 rosbag ROS 包"

# 如果两个里程计/IMU Python 节点不可执行，必须在启动硬件前失败。
# 它们属于建图输入链；缺少任一节点都可能生成视觉上像地图、物理上却无效的结果。
IMU_PACKAGE_DIR="$(rospack find handsfree_ros_imu 2>/dev/null)" || die "找不到 handsfree_ros_imu ROS 包"
ODOM_PACKAGE_DIR="$(rospack find upros_odometry 2>/dev/null)" || die "找不到 upros_odometry ROS 包"
IMU_NODE_SCRIPT="$IMU_PACKAGE_DIR/scripts/hfi_b9_ros.py"
ODOM_EKF_SCRIPT="$ODOM_PACKAGE_DIR/scripts/odom_ekf.py"
[[ -x "$IMU_NODE_SCRIPT" ]] || die "IMU 节点不可执行：$IMU_NODE_SCRIPT（请 chmod +x）"
[[ -x "$ODOM_EKF_SCRIPT" ]] || die "里程计融合节点不可执行：$ODOM_EKF_SCRIPT（请 chmod +x）"

if command -v gnome-terminal >/dev/null 2>&1; then
  TERMINAL_KIND="gnome-terminal"
elif command -v x-terminal-emulator >/dev/null 2>&1; then
  TERMINAL_KIND="x-terminal-emulator"
elif command -v xterm >/dev/null 2>&1; then
  TERMINAL_KIND="xterm"
else
  die "找不到 gnome-terminal、x-terminal-emulator 或 xterm"
fi

SESSION_LOG_ROOT="$REPO_ROOT/logs/mapping_sessions"
mkdir -p -- "$SESSION_LOG_ROOT"
SESSION_LOG_DIR="$SESSION_LOG_ROOT/mapping_$(date -u +%Y%m%dT%H%M%S.%NZ)_${MAP_NAME}_$$"
mkdir -m 700 -- "$SESSION_LOG_DIR"
TELEOP_PID_FILE="$SESSION_LOG_DIR/teleop.pid"
CLEANUP_MARKER="$SESSION_LOG_DIR/cleanup.complete"
WATCHDOG_OWNED_PID_FILE="$SESSION_LOG_DIR/watchdog_owned_pids.csv"
touch -- "$WATCHDOG_OWNED_PID_FILE"

# 保存本次参数和关键配置快照。日志目录属于运行产物并已被 Git 忽略。
GIT_COMMIT="$(git -C "$REPO_ROOT" rev-parse HEAD 2>/dev/null || printf 'unknown')"
{
  printf 'started_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
  printf 'started_local=%s\n' "$(date +%Y-%m-%dT%H:%M:%S.%N%:z)"
  printf 'map_name=%s\n' "$MAP_NAME"
  printf 'map_prefix=%s\n' "$MAP_PREFIX"
  printf 'linear_speed_mps=%s\n' "$LINEAR_SPEED"
  printf 'arc_angular_speed_radps=%s\n' "$ANGULAR_SPEED"
  printf 'spin_angular_speed_radps=%s\n' "$SPIN_ANGULAR_SPEED"
  printf 'hostname=%s\n' "$(hostname)"
  printf 'kernel=%s\n' "$(uname -srmo)"
  printf 'cpu_count=%s\n' "$(getconf _NPROCESSORS_ONLN 2>/dev/null || printf 'unknown')"
  printf 'git_commit=%s\n' "$GIT_COMMIT"
} >"$SESSION_LOG_DIR/session_metadata.txt"
mkdir -- "$SESSION_LOG_DIR/config_snapshot"
cp -p -- "$REPO_ROOT/src/upros_navigation/launch/gmapping.launch" \
  "$REPO_ROOT/src/restaurant_3d_clean/launch/mapping_session.launch" \
  "$REPO_ROOT/src/restaurant_3d_clean/config/field_frame_alignment.yaml" \
  "$REPO_ROOT/src/restaurant_3d_clean/rviz/mapping_diagnostics.rviz" \
  "$REPO_ROOT/src/restaurant_3d_clean/scripts/mapping_diagnostics_logger.py" \
  "$REPO_ROOT/scripts/mapping.sh" \
  "$REPO_ROOT/scripts/internal/mapping_watchdog.sh" \
  "$REPO_ROOT/scripts/internal/mapping_teleop.py" \
  "$SESSION_LOG_DIR/config_snapshot/"
if command -v sha256sum >/dev/null 2>&1; then
  (cd "$SESSION_LOG_DIR/config_snapshot" && sha256sum -- * >SHA256SUMS)
fi
touch "$SESSION_LOG_DIR/diagnostics_console.log"
if [[ "$FORCE" == true ]]; then
  if [[ -f "$MAP_YAML" ]]; then
    MAP_YAML_BACKUP="$SESSION_LOG_DIR/map.yaml.backup"
    cp -p "$MAP_YAML" "$MAP_YAML_BACKUP"
  fi
  if [[ -f "$MAP_PGM" ]]; then
    MAP_PGM_BACKUP="$SESSION_LOG_DIR/map.pgm.backup"
    cp -p "$MAP_PGM" "$MAP_PGM_BACKUP"
  fi
  if [[ -f "$FIELD_ALIGNMENT_REPORT" ]]; then
    FIELD_ALIGNMENT_BACKUP="$SESSION_LOG_DIR/map.field.yaml.backup"
    cp -p "$FIELD_ALIGNMENT_REPORT" "$FIELD_ALIGNMENT_BACKUP"
  fi
fi

process_start_ticks() {
  local pid="$1"
  [[ -r "/proc/$pid/stat" ]] || return 1
  local stat_tail
  stat_tail="$(sed 's/^.*) //' "/proc/$pid/stat")" || return 1
  awk '{print $20}' <<<"$stat_tail"
}

record_watchdog_process() {
  local role="$1"
  local pid="$2"
  [[ "$role" =~ ^(console_tail|teleop_terminal|teleop)$ && "$pid" =~ ^[0-9]+$ ]] || \
    return 1
  local start_ticks
  start_ticks="$(process_start_ticks "$pid")" || return 1
  printf '%s,%s,%s\n' "$role" "$pid" "$start_ticks" >>"$WATCHDOG_OWNED_PID_FILE"
}

stop_mapping_launch() {
  [[ -n "$LAUNCH_PID" ]] || return 0
  kill -0 "$LAUNCH_PID" 2>/dev/null || {
    wait "$LAUNCH_PID" 2>/dev/null || true
    return 0
  }

  local launch_pgid
  launch_pgid="$(ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d '[:space:]')"
  if [[ "$launch_pgid" == "$LAUNCH_PID" ]]; then
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  else
    echo "警告：roslaunch PGID=$launch_pgid 与 PID=$LAUNCH_PID 不同，只停止已记录 PID。" >&2
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
  fi
  for _ in {1..25}; do
    kill -0 "$LAUNCH_PID" 2>/dev/null || break
    sleep 0.2
  done
  if kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "roslaunch 5 秒内未退出，升级为 SIGTERM……" >&2
    if [[ "$launch_pgid" == "$LAUNCH_PID" ]]; then
      kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
    else
      kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    fi
    for _ in {1..15}; do
      kill -0 "$LAUNCH_PID" 2>/dev/null || break
      sleep 0.2
    done
  fi
  if kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "roslaunch 仍未退出，只对本次独立进程组使用 SIGKILL。" >&2
    if [[ "$launch_pgid" == "$LAUNCH_PID" ]]; then
      kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
    else
      kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi
  fi
  wait "$LAUNCH_PID" 2>/dev/null || true
}

cleanup() {
  local exit_code=$?
  [[ "$CLEANUP_DONE" == true ]] && return
  CLEANUP_DONE=true
  # EXIT 只执行一次；忽略后续终端 HUP/INT/TERM，保证有界清理不会被二次打断。
  trap - EXIT
  trap '' HUP INT TERM
  echo
  echo "正在关闭本次建图会话……"

  if [[ -n "$SESSION_LOG_DIR" && -d "$SESSION_LOG_DIR" ]]; then
    {
      printf 'cleanup_started_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
      printf 'cleanup_started_local=%s\n' "$(date +%Y-%m-%dT%H:%M:%S.%N%:z)"
    } >>"$SESSION_LOG_DIR/session_metadata.txt"
  fi

  # 先结束遥控并额外发布一次零速；不能为了收集日志让底盘继续保持旧命令。
  if [[ -f "$TELEOP_PID_FILE" ]]; then
    teleop_pid="$(cat "$TELEOP_PID_FILE" 2>/dev/null || true)"
    if [[ "$teleop_pid" =~ ^[0-9]+$ ]]; then
      kill -INT "$teleop_pid" 2>/dev/null || true
      sleep 0.3
      kill -TERM "$teleop_pid" 2>/dev/null || true
    fi
  fi
  timeout 2 rostopic pub -1 /cmd_vel geometry_msgs/Twist \
    '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
    >/dev/null 2>&1 || true

  if [[ -n "$SESSION_LOG_DIR" && -d "$SESSION_LOG_DIR" ]]; then
    # 必须在关闭本次 roscore 前采集；每项都设硬超时，Master 异常时也能继续退出。
    timeout 4 rosparam dump "$SESSION_LOG_DIR/rosparams_end.yaml" 2>/dev/null || true
    timeout 4 rosnode list >"$SESSION_LOG_DIR/rosnodes_end.txt" 2>/dev/null || true
    timeout 4 rostopic list >"$SESSION_LOG_DIR/rostopics_end.txt" 2>/dev/null || true
  fi

  # roslaunch 是本会话的资源根，必须在处理图形终端包装进程之前关闭。
  stop_mapping_launch

  # teleop Python 结束后，gnome-terminal --wait 通常会自行退出；只在超时后补 TERM。
  if [[ -n "$TELEOP_TERMINAL_PID" ]]; then
    for _ in {1..10}; do
      kill -0 "$TELEOP_TERMINAL_PID" 2>/dev/null || break
      sleep 0.2
    done
    kill -TERM "$TELEOP_TERMINAL_PID" 2>/dev/null || true
    wait "$TELEOP_TERMINAL_PID" 2>/dev/null || true
  fi

  # roslaunch 已让诊断节点和 rosbag 正常落盘，再结束只属于本会话的 tail。
  if [[ -n "$CONSOLE_TAIL_PID" ]]; then
    kill -TERM "$CONSOLE_TAIL_PID" 2>/dev/null || true
    wait "$CONSOLE_TAIL_PID" 2>/dev/null || true
  fi

  if [[ -n "$SESSION_LOG_DIR" && -d "$SESSION_LOG_DIR" ]]; then
    {
      printf 'ended_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)"
      printf 'ended_local=%s\n' "$(date +%Y-%m-%dT%H:%M:%S.%N%:z)"
      printf 'exit_code=%s\n' "$exit_code"
    } >>"$SESSION_LOG_DIR/session_metadata.txt"
    touch -- "$CLEANUP_MARKER"
  fi

  if [[ -n "$WATCHDOG_PID" ]]; then
    for _ in {1..10}; do
      kill -0 "$WATCHDOG_PID" 2>/dev/null || break
      sleep 0.1
    done
    kill -TERM "$WATCHDOG_PID" 2>/dev/null || true
    wait "$WATCHDOG_PID" 2>/dev/null || true
  fi

  echo "持久化建图日志已保留：$SESSION_LOG_DIR"
  echo "本次建图会话已退出。"
  return "$exit_code"
}

trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT TERM

echo "建图日志目录：$SESSION_LOG_DIR"
echo "终端会持续显示时间对齐后的建图诊断；完整 CSV 与 rosbag 都保存在该目录。"
echo "启动 W2A 建图传感器、GMapping 和 RViz……"
setsid roslaunch restaurant_3d_clean mapping_session.launch \
  map_name:="$MAP_NAME" alignment_report_name:="$MAP_NAME.field.yaml" \
  diagnostics_log_dir:="$SESSION_LOG_DIR" \
  >"$SESSION_LOG_DIR/roslaunch.log" 2>&1 &
LAUNCH_PID=$!

# 只把诊断摘要同步到主终端；完整 roslaunch 输出仍单独保存，避免刷屏。
tail -n +1 -F -s 0.2 "$SESSION_LOG_DIR/diagnostics_console.log" &
CONSOLE_TAIL_PID=$!
record_watchdog_process console_tail "$CONSOLE_TAIL_PID" || \
  die "无法记录诊断 tail 的 PID 所有权"

# 看门狗运行在独立会话中；即使主终端被直接关闭，它也能按 PID/启动时钟核验后
# 关闭本次 roslaunch，并从动态 PID 清单中收掉遥控、终端包装器和诊断 tail。
setsid "$WATCHDOG_SCRIPT" \
  --owner-pid "$$" \
  --launch-pid "$LAUNCH_PID" \
  --completion-marker "$CLEANUP_MARKER" \
  --log-file "$SESSION_LOG_DIR/watchdog.log" \
  --owned-pid-file "$WATCHDOG_OWNED_PID_FILE" \
  </dev/null >/dev/null 2>&1 &
WATCHDOG_PID=$!

sleep 2
if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
  echo "ROS launch 启动失败，日志：$SESSION_LOG_DIR/roslaunch.log" >&2
  cat "$SESSION_LOG_DIR/roslaunch.log" >&2 || true
  exit 1
fi

echo "等待 GMapping 节点就绪……"
MAPPING_READY=false
for _ in {1..60}; do
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "ROS launch 异常退出，日志：$SESSION_LOG_DIR/roslaunch.log" >&2
    cat "$SESSION_LOG_DIR/roslaunch.log" >&2 || true
    exit 1
  fi
  if rosnode list 2>/dev/null | grep -qx '/slam_gmapping'; then
    MAPPING_READY=true
    break
  fi
  sleep 1
done
[[ "$MAPPING_READY" == true ]] || die "60 秒内未发现 /slam_gmapping，请查看 $SESSION_LOG_DIR/roslaunch.log"

echo "等待自动 field 坐标服务就绪……"
FIELD_ALIGNMENT_READY=false
for _ in {1..60}; do
  if rosservice list 2>/dev/null | grep -qx '/restaurant_field_frame_aligner/recalculate' && \
     rosservice list 2>/dev/null | grep -qx '/restaurant_field_frame_aligner/save_report'; then
    FIELD_ALIGNMENT_READY=true
    break
  fi
  sleep 1
done
[[ "$FIELD_ALIGNMENT_READY" == true ]] || die "60 秒内自动 field 坐标服务未就绪"

echo "等待 IMU 和里程计融合节点就绪……"
IMU_READY=false
ODOM_READY=false
POSE_EKF_READY=false
for _ in {1..60}; do
  rosnode list 2>/dev/null | grep -qx '/imu' && IMU_READY=true || true
  rosnode list 2>/dev/null | grep -qx '/odom_ekf' && ODOM_READY=true || true
  rosnode list 2>/dev/null | grep -qx '/robot_pose_ekf' && POSE_EKF_READY=true || true
  [[ "$IMU_READY" == true && "$ODOM_READY" == true && "$POSE_EKF_READY" == true ]] && break
  sleep 1
done
[[ "$IMU_READY" == true ]] || die "60 秒内未发现 /imu，拒绝在无 IMU 时建图"
[[ "$ODOM_READY" == true ]] || die "60 秒内未发现 /odom_ekf，拒绝使用不完整里程计链建图"
[[ "$POSE_EKF_READY" == true ]] || die "60 秒内未发现 /robot_pose_ekf，拒绝使用不完整里程计链建图"
timeout 8 rostopic echo -n 1 /imu/data >/dev/null 2>&1 || die "/imu/data 没有有效消息，拒绝开始建图"
timeout 8 rostopic echo -n 1 /wheel_odom >/dev/null 2>&1 || die "/wheel_odom 没有有效消息，拒绝开始建图"
timeout 8 rostopic echo -n 1 /robot_pose_ekf/odom_combined >/dev/null 2>&1 || die "EKF 没有发布 /robot_pose_ekf/odom_combined，拒绝开始建图"
timeout 8 rostopic echo -n 1 /odom >/dev/null 2>&1 || die "融合后的 /odom 没有有效消息，拒绝开始建图"
timeout 8 rostopic echo -n 1 /scan_filtered >/dev/null 2>&1 || die "/scan_filtered 没有有效消息，拒绝开始建图"

# 记录 ROS 图与全部启动参数，便于把异常秒点还原到准确配置。
rosparam dump "$SESSION_LOG_DIR/rosparams_start.yaml"
rosnode list >"$SESSION_LOG_DIR/rosnodes_start.txt"
rostopic list >"$SESSION_LOG_DIR/rostopics_start.txt"
rosservice list >"$SESSION_LOG_DIR/rosservices_start.txt"

teleop_shell="source $(printf '%q' "$NOETIC_SETUP"); source $(printf '%q' "$REPO_ROOT/devel/setup.bash"); echo \$\$ > $(printf '%q' "$TELEOP_PID_FILE"); exec python3 $(printf '%q' "$TELEOP_SCRIPT") --linear $(printf '%q' "$LINEAR_SPEED") --angular $(printf '%q' "$ANGULAR_SPEED") --spin-angular $(printf '%q' "$SPIN_ANGULAR_SPEED") --event-log $(printf '%q' "$SESSION_LOG_DIR/teleop_events.csv")"
case "$TERMINAL_KIND" in
  gnome-terminal)
    gnome-terminal --wait --title="W2A 键盘操控" -- bash -lc "$teleop_shell" &
    TELEOP_TERMINAL_PID=$!
    ;;
  x-terminal-emulator)
    x-terminal-emulator -T "W2A 键盘操控" -e bash -lc "$teleop_shell" &
    TELEOP_TERMINAL_PID=$!
    ;;
  xterm)
    xterm -T "W2A 键盘操控" -e bash -lc "$teleop_shell" &
    TELEOP_TERMINAL_PID=$!
    ;;
esac
record_watchdog_process teleop_terminal "$TELEOP_TERMINAL_PID" || \
  die "无法记录操控终端 PID 所有权"
for _ in {1..20}; do
  [[ -s "$TELEOP_PID_FILE" ]] && break
  sleep 0.1
done
teleop_pid="$(cat "$TELEOP_PID_FILE" 2>/dev/null || true)"
if [[ "$teleop_pid" =~ ^[0-9]+$ ]]; then
  record_watchdog_process teleop "$teleop_pid" || \
    echo "警告：无法记录键盘遥控 PID；正常退出仍会按 PID 文件清理。" >&2
else
  echo "警告：2 秒内未取得键盘遥控 PID；若操控窗口未打开，请停止本次建图。" >&2
fi

echo
echo "键盘操控终端已打开。"
echo "在操控窗口使用 i/j/k/l 或 u/o/m/. 移动，k/空格停止。"
echo "建图完成后回到本窗口输入 q 并回车，脚本会保存："
echo "  $MAP_YAML"
echo "  $MAP_PGM"

while true; do
  if IFS= read -r -t 1 answer; then
    case "${answer,,}" in
      q)
        echo "收到 q，开始保存地图……"
        if rosrun map_server map_saver -f "$MAP_PREFIX" &&
           [[ -s "$MAP_YAML" && -s "$MAP_PGM" ]]; then
          echo "地图保存成功，正在固化自动正交坐标……"
          alignment_response="$(rosservice call /restaurant_field_frame_aligner/recalculate 2>&1 || true)"
          printf '%s\n' "$alignment_response"
          if ! grep -q 'success: True' <<<"$alignment_response"; then
            echo "自动 field 坐标质量检查未通过，拒绝交付未建系地图。" >&2
            diagnostic_save_response="$(rosservice call /restaurant_field_frame_aligner/save_report 2>&1 || true)"
            printf '%s\n' "$diagnostic_save_response"
            archive_failed_map "$alignment_response
$diagnostic_save_response"
            if [[ "$FORCE" == true ]]; then
              rm -f -- "$MAP_YAML" "$MAP_PGM" "$FIELD_ALIGNMENT_REPORT"
              [[ -n "$MAP_YAML_BACKUP" ]] && cp -p "$MAP_YAML_BACKUP" "$MAP_YAML"
              [[ -n "$MAP_PGM_BACKUP" ]] && cp -p "$MAP_PGM_BACKUP" "$MAP_PGM"
              [[ -n "$FIELD_ALIGNMENT_BACKUP" ]] && cp -p "$FIELD_ALIGNMENT_BACKUP" "$FIELD_ALIGNMENT_REPORT"
            else
              rm -f -- "$MAP_YAML" "$MAP_PGM" "$FIELD_ALIGNMENT_REPORT"
            fi
            exit 1
          fi
          save_response="$(rosservice call /restaurant_field_frame_aligner/save_report 2>&1 || true)"
          printf '%s\n' "$save_response"
          if ! grep -q 'success: True' <<<"$save_response" || [[ ! -s "$FIELD_ALIGNMENT_REPORT" ]] ||
             ! python3 "$FIELD_VALIDATOR" --map "$MAP_YAML" --report "$FIELD_ALIGNMENT_REPORT" \
                 --alignment-config "$FIELD_ALIGNMENT_CONFIG"; then
            echo "地图已保存，但自动 field 坐标报告写入失败。" >&2
            archive_failed_map "$save_response"
            if [[ "$FORCE" == true ]]; then
              rm -f -- "$MAP_YAML" "$MAP_PGM" "$FIELD_ALIGNMENT_REPORT"
              [[ -n "$MAP_YAML_BACKUP" ]] && cp -p "$MAP_YAML_BACKUP" "$MAP_YAML"
              [[ -n "$MAP_PGM_BACKUP" ]] && cp -p "$MAP_PGM_BACKUP" "$MAP_PGM"
              [[ -n "$FIELD_ALIGNMENT_BACKUP" ]] && cp -p "$FIELD_ALIGNMENT_BACKUP" "$FIELD_ALIGNMENT_REPORT"
            else
              rm -f -- "$MAP_YAML" "$MAP_PGM" "$FIELD_ALIGNMENT_REPORT"
            fi
            exit 1
          fi
          echo "地图和自动坐标报告保存成功："
          echo "  $MAP_YAML"
          echo "  $MAP_PGM"
          echo "  $FIELD_ALIGNMENT_REPORT"
        else
          if [[ "$FORCE" == true ]]; then
            rm -f -- "$MAP_YAML" "$MAP_PGM" "$FIELD_ALIGNMENT_REPORT"
            [[ -n "$MAP_YAML_BACKUP" ]] && cp -p "$MAP_YAML_BACKUP" "$MAP_YAML"
            [[ -n "$MAP_PGM_BACKUP" ]] && cp -p "$MAP_PGM_BACKUP" "$MAP_PGM"
            [[ -n "$FIELD_ALIGNMENT_BACKUP" ]] && cp -p "$FIELD_ALIGNMENT_BACKUP" "$FIELD_ALIGNMENT_REPORT"
          else
            rm -f -- "$MAP_YAML" "$MAP_PGM" "$FIELD_ALIGNMENT_REPORT"
          fi
          echo "地图保存失败，请查看 ROS 日志；仍将关闭本次会话。" >&2
          exit 1
        fi
        exit 0
        ;;
      *)
        echo "请输入 q 并回车保存地图，或继续操控后再试。"
        ;;
    esac
  elif ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "ROS launch 异常退出，日志：$SESSION_LOG_DIR/roslaunch.log" >&2
    cat "$SESSION_LOG_DIR/roslaunch.log" >&2 || true
    exit 1
  fi
done
