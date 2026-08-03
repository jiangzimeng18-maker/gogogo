#!/usr/bin/env bash
# 2026 餐厅 3D 清洁统一运行入口。
# 第一个参数固定为 navigation、navigation-arm、full 或 vision-arm。

set -Eeuo pipefail

# 机器人默认 POSIX locale 会让 roslaunch/Python 把 C++ 中文日志替换成问号。
# C.UTF-8 已在正式小车上验证存在；统一继承给 ROS、C++ 与 Python 子进程。
export LANG=C.UTF-8
export LC_ALL=C.UTF-8
export PYTHONIOENCODING=UTF-8
export PYTHONUTF8=1

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
if [[ ! -d "${REPO_ROOT}/src/upros_message" || ! -d "${REPO_ROOT}/src/restaurant_3d_clean" ]]; then
  echo "错误：当前目录不是完整的 restaurant_2026_ws 工作区：$REPO_ROOT" >&2
  exit 1
fi
NOETIC_SETUP="/opt/ros/noetic/setup.bash"
FIELD_VALIDATOR="$REPO_ROOT/src/restaurant_3d_clean/scripts/field_asset_validator.py"
FIELD_ALIGNMENT_CONFIG="$REPO_ROOT/src/restaurant_3d_clean/config/field_frame_alignment.yaml"
ROUTE_CONFIG="$REPO_ROOT/src/restaurant_3d_clean/config/navigation_route_2026.yaml"
MAP_ROOT="$REPO_ROOT/src/upros_navigation/maps"
MISPLACED_MAP_ROOT="$REPO_ROOT/src/upros_navigation/rviz/maps"
DEPLOYMENT_ROOT="$REPO_ROOT/.deployments"
BUILD_LOCK="$DEPLOYMENT_ROOT/build.lock"

# 从 Windows 复制工作空间时可能丢失可执行位；递归恢复入口及内部助手。
find "${SCRIPT_DIR}" -maxdepth 2 -type f \( -name '*.sh' -o -name '*.py' \) \
  -exec chmod +x {} +
chmod +x \
  "${REPO_ROOT}/src/restaurant_3d_clean/scripts/"*.py \
  "${REPO_ROOT}/src/upros_hardware/handsfree_ros_imu/scripts/hfi_b9_ros.py" \
  "${REPO_ROOT}/src/upros_odometry/scripts/odom_ekf.py"

MAP_NAME="restaurant_2026.yaml"
FIELD_ALIGNMENT_REPORT_NAME=""
INITIAL_POSE_X=""
INITIAL_POSE_Y=""
INITIAL_POSE_YAW=""
CAMERA_NAME="/camera/color"
IMAGE_TOPIC="image_rect_color"
START_STACK=true
START_ARM=false
# 完整比赛默认启用相机、图像校正、AprilTag 和车辆视觉二次对准。
# 仅导航模式会在参数解析结束后统一强制关闭这四项，避免选项顺序造成误启动。
START_CAMERA=true
START_APRILTAG=true
START_IMAGE_PROC=true
USE_VISION_ALIGNMENT=true
SKIP_DEPS=false
SKIP_BUILD=false
BUILD_ONLY=false
NAVIGATION_ONLY=false
VISION_ONLY=false
CONFIRM_ROUTE=false
START_RVIZ=true
SEGMENT_TEST=false
SEGMENT_SPEED_PROFILE="C"
SEGMENT_SPEED_PROFILE_SET=false
# 默认不向 make 传入 -j/-l，由系统自行调度；需要限制负载时显式指定正整数。
JOBS="auto"
ORIGINAL_ARGS=("$@")
LAUNCHER_LOG=""

usage() {
  cat <<'EOF'
用法：
  bash scripts/run.sh <模式> [选项]

模式（四选一）：
  navigation            只导航，不启动机械臂、相机或 AprilTag
  navigation-arm        只导航，同时启动机械臂服务供联合调试
  full                  完整比赛：导航、机械臂、相机、AprilTag 与视觉对准
  vision-arm            无雷达视觉专项：识别 Tag 1/2，微调、伸臂后退出

运行选项：
  --map <name>          地图文件名，默认 restaurant_2026.yaml
  --confirm-route       确认已在当前地图复核全部导航点（三种导航模式均必选）
  --stop                只停止当前工作空间的导航/完整/视觉专项运行；必须单独使用
  --no-rviz             不启动 field 坐标导航 RViz
  --no-stack            不启动 W2A 底盘、传感器和导航（复用已运行节点）
  --with-vision         兼容旧命令：保持完整比赛默认视觉链开启
  --no-vision           排障模式：关闭相机、图像校正、AprilTag 和车辆视觉对准
  --no-apriltag         --no-vision 的兼容别名
  --camera-name <name>  AprilTag 相机命名空间，默认 /camera/color
  --image-topic <name>  AprilTag 校正图像 topic，默认 image_rect_color
  --segment-test        只执行正式路线标签 5.3 → 6.1，默认跳过全部机械臂动作
  --speed-profile <A|B|C>
                        专项速度方案；仅与 --segment-test 同用，默认 C

构建选项：
  --skip-deps           跳过 rosdepc/rosdep 依赖安装
  --skip-build          导航模式检查任务二进制；视觉专项检查已有 Python 包装器
  --build-only          完成依赖安装和编译后退出，不启动任务
  --jobs <auto|n>       默认 auto；也可用 1、2 等正整数限制并行度
  -h, --help            显示帮助

示例：
  bash scripts/run.sh navigation --confirm-route --skip-build
  bash scripts/run.sh navigation --confirm-route --segment-test --speed-profile C --skip-build
  bash scripts/run.sh navigation-arm --confirm-route --skip-build
  bash scripts/run.sh full --confirm-route --skip-build
  bash scripts/run.sh vision-arm --skip-build
  bash scripts/run.sh full --jobs 1 --build-only
  bash scripts/run.sh navigation --stop
EOF
}

die() {
  echo "错误：$*" >&2
  exit 1
}

process_belongs_to_workspace() {
  local pid="$1"
  local cwd command_line prefix first_prefix
  if [[ -r "/proc/${pid}/environ" ]]; then
    prefix="$(tr '\0' '\n' 2>/dev/null <"/proc/${pid}/environ" |
      sed -n 's/^CMAKE_PREFIX_PATH=//p' | head -n 1)"
    first_prefix="${prefix%%:*}"
    [[ "$first_prefix" == "$REPO_ROOT/devel" ]] && return 0
    [[ "$first_prefix" == */restaurant_2026_ws*/devel ]] && return 1
    prefix="$(tr '\0' '\n' 2>/dev/null <"/proc/${pid}/environ" |
      sed -n 's/^ROS_PACKAGE_PATH=//p' | head -n 1)"
    first_prefix="${prefix%%:*}"
    [[ "$first_prefix" == "$REPO_ROOT/src" ]] && return 0
    [[ "$first_prefix" == */restaurant_2026_ws*/src ]] && return 1
  fi
  if [[ -r "/proc/${pid}/cmdline" ]]; then
    command_line="$(tr '\0' ' ' 2>/dev/null <"/proc/${pid}/cmdline" || true)"
    [[ "$command_line" == *"$REPO_ROOT/"* ]] && return 0
  fi
  cwd="$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)"
  [[ "$cwd" == "$REPO_ROOT" || "$cwd" == "$REPO_ROOT/"* ]]
}

scoped_processes() {
  local pattern="$1"
  local line pid
  while IFS= read -r line; do
    [[ -n "$line" ]] || continue
    pid="${line%% *}"
    process_belongs_to_workspace "$pid" && printf '%s\n' "$line"
  done < <(pgrep -af "$pattern" || true)
}

restore_misplaced_map_directory_if_safe() {
  local map_name="$1"
  local expected_map="${MAP_ROOT}/${map_name}"
  local misplaced_map="${MISPLACED_MAP_ROOT}/${map_name}"
  [[ ! -f "$expected_map" && -f "$misplaced_map" ]] || return 0
  [[ ! -e "$MAP_ROOT" ]] || die \
    "正确地图目录与误放目录同时存在，拒绝自动合并：${MAP_ROOT}、${MISPLACED_MAP_ROOT}"
  [[ -d "$MISPLACED_MAP_ROOT" && ! -L "$MISPLACED_MAP_ROOT" ]] || die \
    "误放地图路径不是普通目录：${MISPLACED_MAP_ROOT}"
  command -v flock >/dev/null 2>&1 || die "找不到 flock，无法安全恢复地图目录"

  mkdir -p "$DEPLOYMENT_ROOT"
  local map_lock_fd
  exec {map_lock_fd}>"$BUILD_LOCK"
  flock -n "$map_lock_fd" || die "另一个构建或部署事务正在使用该工作空间"
  [[ ! -e "$MAP_ROOT" && -f "$misplaced_map" ]] || die "取得锁后地图目录状态已变化"
  [[ ! -d "${DEPLOYMENT_ROOT}/active.lock" ]] || die "当前仍有部署事务，拒绝移动地图目录"

  local runtime_processes build_processes
  runtime_processes="$(scoped_processes '[r]un\.sh|[m]apping\.sh|[c]alibrate_field\.sh|[p]review_field\.sh|[r]estaurant_navigation_only\.launch|[r]estaurant_navigation_only_node|[r]estaurant_2026\.launch|[r]estaurant_2026_node|[m]apping_session\.launch|[s]lam_gmapping|[m]ove_base(/move_base|.*__name:=move_base)')"
  [[ -z "$runtime_processes" ]] || die "检测到本项目 ROS/建图/导航进程，拒绝移动地图目录：$runtime_processes"
  build_processes="$(pgrep -af '[c]atkin_make|[c]atkin build|(^|/)[m]ake( |$)|[c]make --build' || true)"
  [[ -z "$build_processes" ]] || die "检测到构建进程，拒绝移动地图目录：$build_processes"
  if find "$MISPLACED_MAP_ROOT" -mindepth 1 -type l -print -quit | grep -q .; then
    die "误放地图目录内含符号链接，拒绝自动恢复"
  fi

  local repair_id repair_state
  repair_id="map_layout_repair_$(date -u +%Y%m%dT%H%M%SZ)_$$"
  repair_state="${DEPLOYMENT_ROOT}/${repair_id}"
  mkdir -p "$repair_state"
  (cd "$MISPLACED_MAP_ROOT" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) \
    >"${repair_state}/before.sha256"
  [[ -s "${repair_state}/before.sha256" ]] || die "误放地图目录为空，拒绝自动恢复"
  if ! mv -- "$MISPLACED_MAP_ROOT" "$MAP_ROOT"; then
    printf 'FAILED_MOVE\n' >"${repair_state}/status"
    die "地图目录恢复失败"
  fi
  if ! (cd "$MAP_ROOT" && sha256sum -c "${repair_state}/before.sha256") \
      >"${repair_state}/verify.log" 2>&1; then
    mv -- "$MAP_ROOT" "$MISPLACED_MAP_ROOT" || true
    printf 'FAILED_HASH_ROLLED_BACK\n' >"${repair_state}/status"
    die "地图恢复后的 SHA-256 校验失败，已尝试回滚"
  fi
  printf 'SUCCESS\n' >"${repair_state}/status"
  echo "检测到地图目录被误放，已安全恢复：${MISPLACED_MAP_ROOT} -> ${MAP_ROOT}"
  flock -u "$map_lock_fd"
  exec {map_lock_fd}>&-
}

MODE="${1:-}"
case "$MODE" in
  navigation)
    NAVIGATION_ONLY=true
    START_ARM=false
    ;;
  navigation-arm)
    NAVIGATION_ONLY=true
    START_ARM=true
    ;;
  full)
    NAVIGATION_ONLY=false
    START_ARM=false
    ;;
  vision-arm)
    VISION_ONLY=true
    START_ARM=true
    START_RVIZ=false
    MAP_NAME=""
    ;;
  -h|--help)
    usage
    exit 0
    ;;
  "")
    usage >&2
    exit 1
    ;;
  *)
    die "未知模式：$MODE；只接受 navigation、navigation-arm、full 或 vision-arm"
    ;;
esac
shift

if (($# == 1)) && [[ "$1" == "--stop" ]]; then
  exec bash "${SCRIPT_DIR}/internal/stop_run.sh"
fi
for argument in "$@"; do
  [[ "$argument" != "--stop" ]] || die "--stop 必须在模式后单独使用"
done

while (($# > 0)); do
  case "$1" in
    --map)
      (($# >= 2)) || die "--map 需要一个地图文件名"
      MAP_NAME="$2"
      shift 2
      ;;
    --no-stack)
      START_STACK=false
      shift
      ;;
    --confirm-route)
      CONFIRM_ROUTE=true
      shift
      ;;
    --no-rviz)
      START_RVIZ=false
      shift
      ;;
    --no-vision|--no-apriltag)
      START_CAMERA=false
      START_APRILTAG=false
      START_IMAGE_PROC=false
      USE_VISION_ALIGNMENT=false
      shift
      ;;
    --with-vision)
      START_CAMERA=true
      START_APRILTAG=true
      START_IMAGE_PROC=true
      USE_VISION_ALIGNMENT=true
      shift
      ;;
    --camera-name)
      (($# >= 2)) || die "--camera-name 需要一个值"
      CAMERA_NAME="$2"
      shift 2
      ;;
    --image-topic)
      (($# >= 2)) || die "--image-topic 需要一个值"
      IMAGE_TOPIC="$2"
      shift 2
      ;;
    --segment-test)
      SEGMENT_TEST=true
      shift
      ;;
    --speed-profile)
      (($# >= 2)) || die "--speed-profile 需要 A、B 或 C"
      SEGMENT_SPEED_PROFILE="$2"
      SEGMENT_SPEED_PROFILE_SET=true
      [[ "$SEGMENT_SPEED_PROFILE" == "A" || "$SEGMENT_SPEED_PROFILE" == "B" || \
         "$SEGMENT_SPEED_PROFILE" == "C" ]] || die "--speed-profile 只接受 A、B 或 C"
      shift 2
      ;;
    --skip-deps)
      SKIP_DEPS=true
      shift
      ;;
    --skip-build)
      SKIP_BUILD=true
      shift
      ;;
    --build-only)
      BUILD_ONLY=true
      shift
      ;;
    --jobs)
      (($# >= 2)) || die "--jobs 需要 auto 或正整数"
      JOBS="$2"
      [[ "$JOBS" == "auto" || "$JOBS" =~ ^[1-9][0-9]*$ ]] || \
        die "--jobs 只接受 auto 或正整数"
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

# navigation 与 navigation-arm 永远不需要相机、AprilTag 或视觉抓取。
# 放在参数解析后覆盖，防止兼容参数意外启动视觉硬件。
if [[ "$NAVIGATION_ONLY" == true ]]; then
  START_CAMERA=false
  START_APRILTAG=false
  START_IMAGE_PROC=false
  USE_VISION_ALIGNMENT=false
fi
if [[ "$VISION_ONLY" == true ]]; then
  [[ "$START_STACK" == true ]] || die "vision-arm 不支持 --no-stack；专项模式必须独占硬件节点"
  [[ "$START_CAMERA" == true && "$START_APRILTAG" == true && \
      "$START_IMAGE_PROC" == true && "$USE_VISION_ALIGNMENT" == true ]] || \
    die "vision-arm 必须启用相机、图像校正和 AprilTag，不能使用 --no-vision"
  START_RVIZ=false
  MAP_NAME=""
fi
if [[ "$SEGMENT_TEST" == true ]]; then
  [[ "$NAVIGATION_ONLY" == true && "$START_ARM" == false ]] || \
    die "--segment-test 只允许与 navigation 模式同用，不能启动机械臂"
elif [[ "$SEGMENT_SPEED_PROFILE_SET" == true ]]; then
  die "--speed-profile 只能与 --segment-test 同用"
fi

LOG_ROOT="${REPO_ROOT}/logs/restaurant_2026_runs"
mkdir -p -- "$LOG_ROOT"

# 在 roslaunch 前分配本次唯一目录，让事件 CSV、定位/CPU 摘要和原始 rosbag
# 从第一帧起写进同一个运行目录；不再依赖节点间启动先后去猜 LATEST。
allocate_run_log_directory() {
  local mode base suffix candidate
  mode="full_task"
  if [[ "$VISION_ONLY" == true ]]; then
    mode="vision_arm"
  elif [[ "$NAVIGATION_ONLY" == true ]]; then
    if [[ "$SEGMENT_TEST" == true ]]; then
      mode="segment_5_3_6_1_${SEGMENT_SPEED_PROFILE}"
    else
      mode="navigation_only"
      [[ "$START_ARM" != true ]] || mode="navigation_arm"
    fi
  fi
  base="$(date -u +%Y%m%dT%H%M%S.%NZ)_${mode}_$$"
  for suffix in $(seq 0 99); do
    candidate="${LOG_ROOT}/${base}"
    [[ "$suffix" == 0 ]] || candidate="${candidate}_${suffix}"
    if mkdir -- "$candidate" 2>/dev/null; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  die "无法在日志目录中分配唯一运行目录"
}

LAUNCHER_TIMESTAMP="$(date -u +%Y%m%dT%H%M%S.%NZ)"
LAUNCHER_LOG="${LOG_ROOT}/launcher_${LAUNCHER_TIMESTAMP}_$$.log"
touch -- "$LAUNCHER_LOG"
exec > >(tee -a -- "$LAUNCHER_LOG") 2>&1
echo "持久化 launcher 日志：$LAUNCHER_LOG"
printf '命令：'
printf ' %q' "$0" "${ORIGINAL_ARGS[@]}"
printf '\n'

[[ "$SKIP_BUILD" != true || "$BUILD_ONLY" != true ]] || die "--skip-build 与 --build-only 不能同时使用"
[[ "$VISION_ONLY" == true || "$BUILD_ONLY" == true || "$CONFIRM_ROUTE" == true ]] || \
  die "导航任务必须显式添加 --confirm-route，表示已在当前地图复核全部点位"
[[ "$VISION_ONLY" == true || -n "$MAP_NAME" ]] || die "地图文件名不能为空"
[[ "$BUILD_ONLY" == true || "$START_RVIZ" != true || -n "${DISPLAY:-}" ]] || \
  die "当前没有 DISPLAY；请进入图形桌面或添加 --no-rviz"
[[ -d "$REPO_ROOT/src/upros_message" ]] || die "找不到 upros_message：$REPO_ROOT/src/upros_message"
[[ -d "$REPO_ROOT/src/restaurant_3d_clean" ]] || die "找不到赛项包：$REPO_ROOT/src/restaurant_3d_clean"

if [[ "$VISION_ONLY" != true && -n "$MAP_NAME" ]]; then
  [[ "$MAP_NAME" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*\.yaml$ ]] || die "--map 只接受安全的 .yaml 文件名"
  [[ "$MAP_NAME" == *.yaml ]] || die "--map 必须是 .yaml 地图文件"
  restore_misplaced_map_directory_if_safe "$MAP_NAME"
  MAP_FILE="$REPO_ROOT/src/upros_navigation/maps/$MAP_NAME"
  [[ -f "$MAP_FILE" ]] || die "地图不存在：$MAP_FILE（请先把正式地图放进该目录）"
  FIELD_ALIGNMENT_REPORT_NAME="${MAP_NAME%.yaml}.field.yaml"
  FIELD_ALIGNMENT_REPORT_FILE="$REPO_ROOT/src/upros_navigation/maps/$FIELD_ALIGNMENT_REPORT_NAME"
  [[ -f "$FIELD_ALIGNMENT_REPORT_FILE" ]] || die "地图缺少自动坐标报告：$FIELD_ALIGNMENT_REPORT_FILE"
  [[ -f "$FIELD_VALIDATOR" ]] || die "找不到 field 资产验证器：$FIELD_VALIDATOR"
  [[ -f "$FIELD_ALIGNMENT_CONFIG" ]] || die "找不到自动建系配置：$FIELD_ALIGNMENT_CONFIG"
  [[ -f "$ROUTE_CONFIG" ]] || die "找不到路线配置：$ROUTE_CONFIG"
  command -v python3 >/dev/null 2>&1 || die "找不到 python3，无法验证地图与 field 报告"
  FIELD_VALIDATOR_MODE_ARGS=()
  if [[ "$NAVIGATION_ONLY" == true ]]; then
    # 兼容既有验证器参数；完整与仅导航都允许任意合法 do，其他安全检查相同。
    FIELD_VALIDATOR_MODE_ARGS+=(--navigation-only)
  fi
  INITIAL_POSE_OUTPUT="$(python3 "$FIELD_VALIDATOR" \
    --map "$MAP_FILE" \
    --report "$FIELD_ALIGNMENT_REPORT_FILE" \
    --alignment-config "$FIELD_ALIGNMENT_CONFIG" \
    --route-config "$ROUTE_CONFIG" \
    --print-initial-pose \
    "${FIELD_VALIDATOR_MODE_ARGS[@]}")" || die "地图、field 报告或路线起点一致性验证失败"
  read -r INITIAL_POSE_X INITIAL_POSE_Y INITIAL_POSE_YAW <<<"$INITIAL_POSE_OUTPUT"
  [[ -n "$INITIAL_POSE_X" && -n "$INITIAL_POSE_Y" && -n "$INITIAL_POSE_YAW" ]] || \
    die "field 验证器没有返回完整 AMCL 初始位姿"
fi

[[ -f "$NOETIC_SETUP" ]] || die "找不到 ROS Noetic：$NOETIC_SETUP"
# ROS 环境脚本可能引用未定义变量，因此加载时暂时关闭 nounset。
set +u
# shellcheck disable=SC1091
source "$NOETIC_SETUP"
set -u
[[ "${ROS_DISTRO:-}" == noetic ]] || die "当前 ROS_DISTRO 不是 noetic：${ROS_DISTRO:-未设置}"
command -v catkin_make >/dev/null 2>&1 || die "找不到 catkin_make，请确认 ROS Noetic 环境已加载"
command -v roslaunch >/dev/null 2>&1 || die "找不到 roslaunch，请确认 ROS Noetic 环境已加载"

echo "项目根目录：$REPO_ROOT"
echo "工作区布局：单一 restaurant_2026_ws"
echo "地图：${MAP_NAME:-（编译阶段不需要）}"
[[ -z "$FIELD_ALIGNMENT_REPORT_NAME" ]] || echo "自动坐标：$FIELD_ALIGNMENT_REPORT_NAME"
[[ -z "$INITIAL_POSE_X" ]] || echo "AMCL 初始位姿（由已验证 sidecar 计算）：$INITIAL_POSE_X $INITIAL_POSE_Y $INITIAL_POSE_YAW"
if [[ "$VISION_ONLY" == true ]]; then
  echo "模式：视觉专项一次性任务；不启动雷达、地图、AMCL、move_base、路线或 RViz。"
  echo "目标：连续识别单一 Tag 1（水杯）或 Tag 2（垃圾），完成底盘微调和机械臂动作后退出。"
  echo "安全边界：仅保留轮式里程计与累计运动包络；请人工清空底盘微调范围并守在急停旁。"
elif [[ "$NAVIGATION_ONLY" == true ]]; then
  echo "模式：仅导航；底盘/导航启动：$START_STACK；机械臂服务：$START_ARM；RViz 启动：$START_RVIZ"
else
  echo "模式：完整任务；底盘/导航启动：$START_STACK；相机：$START_CAMERA；图像校正：$START_IMAGE_PROC；AprilTag：$START_APRILTAG；视觉修正：$USE_VISION_ALIGNMENT"
fi

install_dependencies() {
  if [[ "$SKIP_DEPS" == true ]]; then
    echo "跳过依赖安装。"
    return
  fi

  local installer=""
  if command -v rosdepc >/dev/null 2>&1; then
    installer="rosdepc"
  elif command -v rosdep >/dev/null 2>&1; then
    installer="rosdep"
  else
    die "找不到 rosdepc 或 rosdep；请先安装 ROS 依赖工具，或使用 --skip-deps"
  fi

  echo "使用 $installer 安装单一工作区依赖。"
  (cd "$REPO_ROOT" && "$installer" install --from-paths src --ignore-src --rosdistro=noetic -r -y)
}

catkin_make_args=()
if [[ "$JOBS" != "auto" ]]; then
  catkin_make_args=("-j$JOBS" "-l$JOBS")
fi

check_skipped_build_freshness() {
  if [[ "$SKIP_BUILD" != true ]]; then
    return 0
  fi

  if [[ "$VISION_ONLY" == true ]]; then
    local vision_wrapper vision_source arm_common
    vision_wrapper="$REPO_ROOT/devel/lib/restaurant_3d_clean/vision_guided_pick.py"
    vision_source="$REPO_ROOT/src/restaurant_3d_clean/scripts/vision_guided_pick.py"
    arm_common="$REPO_ROOT/src/restaurant_3d_clean/scripts/arm_sequence_common.py"
    [[ -x "$vision_wrapper" ]] || die \
      "--skip-build 找不到视觉节点包装器：$vision_wrapper；请先完成一次工作空间构建"
    [[ -f "$vision_source" && -f "$arm_common" ]] || die \
      "视觉专项源码不完整，缺少 vision_guided_pick.py 或 arm_sequence_common.py"
    echo "视觉专项使用已有 Catkin 包装器直接运行当前 Python 源码；已确认包装器和共用机械臂实现存在。"
    return 0
  fi

  local binary source_file
  if [[ "$NAVIGATION_ONLY" == true ]]; then
    binary="$REPO_ROOT/devel/lib/restaurant_3d_clean/restaurant_navigation_only_node"
    source_file="$REPO_ROOT/src/restaurant_3d_clean/src/restaurant_navigation_only.cpp"
  else
    binary="$REPO_ROOT/devel/lib/restaurant_3d_clean/restaurant_2026_node"
    source_file="$REPO_ROOT/src/restaurant_3d_clean/src/restaurant_2026.cpp"
  fi
  [[ -x "$binary" ]] || \
    die "--skip-build 找不到可执行文件：$binary；请先运行 build 或删除 --skip-build"
  if [[ "$SEGMENT_TEST" == true ]]; then
    local segment_wrapper segment_source
    segment_wrapper="$REPO_ROOT/devel/lib/restaurant_3d_clean/segment_test_logger.py"
    segment_source="$REPO_ROOT/src/restaurant_3d_clean/scripts/segment_test_logger.py"
    [[ -x "$segment_wrapper" && -f "$segment_source" ]] || die \
      "--skip-build 找不到专项日志器包装器；请先完成一次工作空间构建"
  fi

  local -a compiled_inputs=(
    "$source_file"
    "$REPO_ROOT/src/restaurant_3d_clean/include/restaurant_3d_clean/localization_matcher.hpp"
    "$REPO_ROOT/src/restaurant_3d_clean/include/restaurant_3d_clean/localization_recovery.hpp"
    "$REPO_ROOT/src/restaurant_3d_clean/include/restaurant_3d_clean/navigation_safety.hpp"
    "$REPO_ROOT/src/restaurant_3d_clean/include/restaurant_3d_clean/route_config.hpp"
    "$REPO_ROOT/src/restaurant_3d_clean/CMakeLists.txt"
    "$REPO_ROOT/src/restaurant_3d_clean/package.xml"
    "$REPO_ROOT/src/upros_message/CMakeLists.txt"
    "$REPO_ROOT/src/upros_message/package.xml"
  )
  if [[ "$NAVIGATION_ONLY" != true ]]; then
    compiled_inputs+=(
      "$REPO_ROOT/src/restaurant_3d_clean/include/restaurant_3d_clean/arm_sequence.hpp"
      "$REPO_ROOT/src/restaurant_3d_clean/include/restaurant_3d_clean/trash_drop_region.hpp"
    )
  fi
  local directory input newer
  for directory in "$REPO_ROOT/src/upros_message/msg" "$REPO_ROOT/src/upros_message/srv"; do
    [[ -d "$directory" ]] || continue
    while IFS= read -r -d '' input; do
      compiled_inputs+=("$input")
    done < <(find "$directory" -type f -print0)
  done

  local -a newer_inputs=()
  for input in "${compiled_inputs[@]}"; do
    [[ -f "$input" ]] || die "编译输入不存在：$input"
    if [[ "$input" -nt "$binary" ]]; then
      newer_inputs+=("$input")
    fi
  done
  if ((${#newer_inputs[@]} > 0)); then
    echo "检测到以下编译输入比任务二进制更新：" >&2
    for newer in "${newer_inputs[@]}"; do
      printf '  %s\n' "${newer#"$REPO_ROOT/"}" >&2
    done
    die "禁止 --skip-build 启动旧二进制；请运行 bash scripts/run.sh $MODE --jobs 1 --build-only，或删除 --skip-build 让本入口编译"
  fi
  echo "跳过编译前已确认任务二进制不旧于其 C++、头文件和消息定义。"
}

build_workspaces() {
  if [[ "$SKIP_BUILD" == true ]]; then
    echo "跳过编译。"
    return
  fi

  # 同一个工作空间只允许一个构建事务。这里限制的是“构建进程数量”，
  # 不限制单次 make 内部由 --jobs/系统调度决定的线程数。
  command -v flock >/dev/null 2>&1 || die "找不到 flock，无法建立构建互斥锁"
  mkdir -p -- "$REPO_ROOT/.deployments"
  exec 9>"$REPO_ROOT/.deployments/build.lock"
  flock -n 9 || die "另一个构建或部署事务正在使用该工作空间，拒绝并发构建"
  local existing_builds
  existing_builds="$(pgrep -af '[c]atkin_make|[c]atkin build|(^|/)[m]ake( |$)|[c]make --build' || true)"
  if [[ -n "$existing_builds" ]]; then
    printf '检测到工作空间外的现有构建进程：\n%s\n' "$existing_builds" >&2
    die "拒绝与现有构建并发运行"
  fi

  if [[ "$JOBS" == "auto" ]]; then
    echo "编译单一工作区：先编译 upros_message，再编译全部赛项模块；并行度由系统调度。"
  else
    echo "编译单一工作区：先编译 upros_message，再编译全部赛项模块；限制为 -j$JOBS -l$JOBS。"
  fi
  (cd "$REPO_ROOT" && catkin_make --pkg upros_message "${catkin_make_args[@]}")
  (cd "$REPO_ROOT" && catkin_make "${catkin_make_args[@]}")
  flock -u 9
  exec 9>&-
  set +u
  # shellcheck disable=SC1091
  source "$REPO_ROOT/devel/setup.bash"
  set -u
}

check_skipped_build_freshness
install_dependencies
build_workspaces

if [[ "$BUILD_ONLY" == true ]]; then
  echo "编译完成，按 --build-only 要求退出。"
  exit 0
fi

[[ "$VISION_ONLY" == true || -n "$MAP_NAME" ]] || die "启动导航任务必须指定 --map"
RUN_LOG_DIR="$(allocate_run_log_directory)"
echo "本次运行日志目录：$RUN_LOG_DIR"

set +u
# shellcheck disable=SC1091
source "$REPO_ROOT/devel/setup.bash"
set -u

if [[ "$VISION_ONLY" == true ]]; then
  [[ ! -d "${DEPLOYMENT_ROOT}/active.lock" ]] || die "当前存在部署事务，拒绝启动视觉专项"
  VISION_CONFLICTS="$(pgrep -af \
    '[c]atkin_make|[c]atkin build|[c]make --build|(^|/)[m]ake( |$)|[r]oslaunch|[o]rbbec_camera_node|[a]priltag_ros_continuous_node|[i]mage_proc|[z]oo_driver|[u]pros_arm_control|[m]ove_base(/move_base|.*__name:=move_base)|[s]lam_gmapping|[r]estaurant_2026_node|[r]estaurant_navigation_only_node|[r]estaurant_vision_guided_pick' || true)"
  [[ -z "$VISION_CONFLICTS" ]] || die \
    "检测到构建或 ROS 硬件进程，视觉专项必须独占运行：$VISION_CONFLICTS"
  echo "启动无雷达视觉专项。请清空底盘微调范围、只让一个目标二维码入镜，并守在急停旁。"
  echo "Tag 1 自动执行水杯路径；Tag 2 自动执行垃圾路径；两种编号同时出现时保持零速等待。"
  echo "任务成功或失败后会发送零速度、写入 summary.yaml，并自动关闭本次 roslaunch。"
  exec roslaunch restaurant_3d_clean vision_guided_pick.launch \
    "object_type:=auto" \
    "tag_id:=0" \
    "auto_detect_object:=true" \
    "one_shot:=true" \
    "auto_start:=true" \
    "arm_only:=false" \
    "camera_name:=$CAMERA_NAME" \
    "image_topic:=$IMAGE_TOPIC" \
    "output_dir:=$RUN_LOG_DIR"
fi

if [[ "$NAVIGATION_ONLY" == true ]]; then
  NAV_RUN_MODE="navigation_only"
  if [[ "$SEGMENT_TEST" == true ]]; then
    NAV_RUN_MODE="segment_test"
    echo "启动 5.3 → 6.1 专项测试（速度方案 $SEGMENT_SPEED_PROFILE，机械臂动作禁用）。"
    echo "节点会用正式路线标签解析点位，预检通过后不会自行移动。"
  else
    echo "启动仅导航流程。节点预检通过后不会自行移动。"
  fi
  echo "听到比赛开始信号后，在另一终端执行："
  echo "  rosservice call /restaurant_navigation/start"
  exec roslaunch restaurant_3d_clean restaurant_navigation_only.launch \
    "map_name:=$MAP_NAME" \
    "field_alignment_report_name:=$FIELD_ALIGNMENT_REPORT_NAME" \
    "initial_pose_x:=$INITIAL_POSE_X" \
    "initial_pose_y:=$INITIAL_POSE_Y" \
    "initial_pose_yaw:=$INITIAL_POSE_YAW" \
    "start_stack:=$START_STACK" \
    "start_arm:=$START_ARM" \
    "start_rviz:=$START_RVIZ" \
    "run_log_dir:=$RUN_LOG_DIR" \
    "confirm_route:=$CONFIRM_ROUTE" \
    "segment_test:=$SEGMENT_TEST" \
    "segment_speed_profile:=$SEGMENT_SPEED_PROFILE" \
    "run_mode:=$NAV_RUN_MODE" \
    "auto_start:=false"
fi

echo "启动 2026 餐厅三维清洁完整任务。按 Ctrl-C 停止。"
echo "节点会完成预检并保持静止；裁判吹哨后在另一终端执行："
echo "  rosservice call /restaurant_2026/start"
exec roslaunch restaurant_3d_clean restaurant_2026.launch \
  "map_name:=$MAP_NAME" \
  "field_alignment_report_name:=$FIELD_ALIGNMENT_REPORT_NAME" \
  "initial_pose_x:=$INITIAL_POSE_X" \
  "initial_pose_y:=$INITIAL_POSE_Y" \
  "initial_pose_yaw:=$INITIAL_POSE_YAW" \
  "start_stack:=$START_STACK" \
  "start_camera:=$START_CAMERA" \
  "start_apriltag:=$START_APRILTAG" \
  "start_image_proc:=$START_IMAGE_PROC" \
  "use_vision_alignment:=$USE_VISION_ALIGNMENT" \
  "start_rviz:=$START_RVIZ" \
  "camera_name:=$CAMERA_NAME" \
  "image_topic:=$IMAGE_TOPIC" \
  "run_log_dir:=$RUN_LOG_DIR" \
  "confirm_route:=$CONFIRM_ROUTE" \
  "auto_start:=false"
