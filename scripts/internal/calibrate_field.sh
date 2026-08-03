#!/usr/bin/env bash
# mapping.sh 内部使用：以正式 restaurant_2026.yaml 启动四点场地标定。
# 每次人工搬车后，采集器会先执行 AMCL 雷达全局重定位和静止更新。

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
NOETIC_SETUP="/opt/ros/noetic/setup.bash"
MAP_NAME="restaurant_2026.yaml"
MAP_FILE="${REPO_ROOT}/src/upros_navigation/maps/${MAP_NAME}"
REPORT_NAME="${MAP_NAME%.yaml}.field.yaml"
REPORT_FILE="${REPO_ROOT}/src/upros_navigation/maps/${REPORT_NAME}"
ALIGNMENT_CONFIG="${REPO_ROOT}/src/restaurant_3d_clean/config/field_frame_alignment.yaml"
ROUTE_CONFIG="${REPO_ROOT}/src/restaurant_3d_clean/config/navigation_route_2026.yaml"
FIELD_VALIDATOR="${REPO_ROOT}/src/restaurant_3d_clean/scripts/field_asset_validator.py"
CALIBRATOR="${REPO_ROOT}/src/restaurant_3d_clean/scripts/navigation_field_calibrator.py"

LAUNCH_PID=""
CLEANUP_DONE=false
SESSION_LOG_DIR=""

usage() {
  cat <<'EOF'
用法：
  bash scripts/mapping.sh calibrate

固定地图：
  restaurant_2026.yaml

流程：
  1. 启动 W2A 底盘、雷达、地图服务器、AMCL 和 RViz，不启动导航。
  2. 依次把底盘中心放到右下、左下、右上、左上参考点。
  3. 每个点按回车后自动执行雷达全局重定位和静止更新。
  4. 自动质量检查通过并在 RViz 确认雷达与墙体重合后，再按回车采集。

本脚本不会编译工作空间，不会发布 /cmd_vel，也不会启动 move_base。
EOF
}

die() {
  echo "错误：$*" >&2
  exit 1
}

if (($# > 0)); then
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "本脚本不接受地图参数；固定使用 ${MAP_NAME}（使用 --help 查看说明）"
      ;;
  esac
fi

[[ -d "${REPO_ROOT}/src/upros_message" ]] || die "当前目录不是完整的 restaurant_2026_ws：${REPO_ROOT}"
[[ -f "$NOETIC_SETUP" ]] || die "找不到 ROS Noetic：$NOETIC_SETUP"
[[ -f "${REPO_ROOT}/devel/setup.bash" ]] || die "工作空间尚未编译：${REPO_ROOT}/devel/setup.bash"
[[ -f "$MAP_FILE" ]] || die "固定地图不存在：$MAP_FILE"
[[ -f "$REPORT_FILE" ]] || die "固定地图缺少 field sidecar：$REPORT_FILE"
[[ -f "$ALIGNMENT_CONFIG" ]] || die "找不到 field 建系配置：$ALIGNMENT_CONFIG"
[[ -f "$ROUTE_CONFIG" ]] || die "找不到路线配置：$ROUTE_CONFIG"
[[ -f "$FIELD_VALIDATOR" ]] || die "找不到 field 资产验证器：$FIELD_VALIDATOR"
[[ -f "$CALIBRATOR" ]] || die "找不到标定器：$CALIBRATOR"
[[ -n "${DISPLAY:-}" ]] || die "当前没有图形桌面 DISPLAY，无法打开 RViz 完成雷达重合复核"

MAP_IMAGE_REF="$(sed -n 's/^[[:space:]]*image:[[:space:]]*//p' "$MAP_FILE" | head -n 1)"
MAP_IMAGE_REF="${MAP_IMAGE_REF%$'\r'}"
MAP_IMAGE_REF="${MAP_IMAGE_REF#\"}"
MAP_IMAGE_REF="${MAP_IMAGE_REF%\"}"
[[ -n "$MAP_IMAGE_REF" ]] || die "地图 YAML 没有 image 字段：$MAP_FILE"
if [[ "$MAP_IMAGE_REF" = /* ]]; then
  MAP_IMAGE_FILE="$MAP_IMAGE_REF"
else
  MAP_IMAGE_FILE="$(dirname "$MAP_FILE")/$MAP_IMAGE_REF"
fi
[[ -f "$MAP_IMAGE_FILE" ]] || die "地图图像不存在：$MAP_IMAGE_FILE"

set +u
# shellcheck disable=SC1091
source "$NOETIC_SETUP"
# shellcheck disable=SC1091
source "${REPO_ROOT}/devel/setup.bash"
set -u

command -v roslaunch >/dev/null 2>&1 || die "找不到 roslaunch"
command -v rosrun >/dev/null 2>&1 || die "找不到 rosrun"
command -v rosnode >/dev/null 2>&1 || die "找不到 rosnode"
command -v rosservice >/dev/null 2>&1 || die "找不到 rosservice"
command -v rostopic >/dev/null 2>&1 || die "找不到 rostopic"
command -v setsid >/dev/null 2>&1 || die "找不到 setsid"
command -v timeout >/dev/null 2>&1 || die "找不到 timeout"
command -v python3 >/dev/null 2>&1 || die "找不到 python3，无法验证地图和 field sidecar"

# 与正式导航使用同一条验证链计算 AMCL 初值，禁止回退到 map=(0,0,0)。
INITIAL_POSE_OUTPUT="$(python3 "$FIELD_VALIDATOR" \
  --map "$MAP_FILE" \
  --report "$REPORT_FILE" \
  --alignment-config "$ALIGNMENT_CONFIG" \
  --route-config "$ROUTE_CONFIG" \
  --print-initial-pose \
  --navigation-only)" || die "地图、field sidecar 或路线起点一致性验证失败"
read -r INITIAL_POSE_X INITIAL_POSE_Y INITIAL_POSE_YAW <<<"$INITIAL_POSE_OUTPUT"
[[ -n "$INITIAL_POSE_X" && -n "$INITIAL_POSE_Y" && -n "$INITIAL_POSE_YAW" ]] || \
  die "field 验证器没有返回完整 AMCL 初始位姿"

# 避免用同名节点顶掉其他人的定位或比赛进程。
EXISTING_NODES="$(rosnode list 2>/dev/null | grep -v '^/rosout$' || true)"
if [[ -n "$EXISTING_NODES" ]]; then
  echo "检测到正在运行的 ROS 节点：" >&2
  printf '%s\n' "$EXISTING_NODES" >&2
  die "请先正常结束现有 ROS 会话，再启动四点标定；本脚本不会清理他人的进程"
fi

chmod +x "$CALIBRATOR"
mkdir -p "${REPO_ROOT}/logs/calibration"
SESSION_LOG_DIR="${REPO_ROOT}/logs/calibration/session_$(date +%Y%m%dT%H%M%S)"
mkdir -p "$SESSION_LOG_DIR"
exec > >(tee -a "${SESSION_LOG_DIR}/launcher.log") 2>&1

cleanup() {
  local exit_code=$?
  [[ "$CLEANUP_DONE" == true ]] && return
  CLEANUP_DONE=true
  trap - EXIT INT TERM
  echo
  echo "正在关闭本次标定会话……"
  if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -INT -- "-$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null || true
    for _ in {1..20}; do
      kill -0 "$LAUNCH_PID" 2>/dev/null || break
      sleep 0.2
    done
    kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || kill -TERM "$LAUNCH_PID" 2>/dev/null || true
  fi
  echo "标定日志目录：$SESSION_LOG_DIR"
  return "$exit_code"
}

trap cleanup EXIT
trap 'exit 130' INT TERM

echo "固定地图：$MAP_FILE"
echo "固定 field sidecar：$REPORT_FILE"
echo "AMCL 初始位姿：map=($INITIAL_POSE_X, $INITIAL_POSE_Y, yaw=$INITIAL_POSE_YAW rad)"
echo "标定日志目录：$SESSION_LOG_DIR"
echo "启动底盘、雷达、地图服务器、AMCL 和 RViz……"
setsid roslaunch restaurant_3d_clean navigation_calibration.launch \
  map_name:="$MAP_NAME" \
  field_alignment_report_name:="$REPORT_NAME" \
  initial_pose_x:="$INITIAL_POSE_X" \
  initial_pose_y:="$INITIAL_POSE_Y" \
  initial_pose_yaw:="$INITIAL_POSE_YAW" \
  >"${SESSION_LOG_DIR}/roslaunch.log" 2>&1 &
LAUNCH_PID=$!

sleep 2
if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
  cat "${SESSION_LOG_DIR}/roslaunch.log" >&2 || true
  die "ROS 标定 launch 启动失败"
fi

echo "等待 AMCL、地图和雷达链就绪……"
STACK_READY=false
for _ in {1..60}; do
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    cat "${SESSION_LOG_DIR}/roslaunch.log" >&2 || true
    die "ROS 标定 launch 异常退出"
  fi
  NODES="$(rosnode list 2>/dev/null || true)"
  SERVICES="$(rosservice list 2>/dev/null || true)"
  if grep -qx '/amcl' <<<"$NODES" && \
     grep -qx '/map_server' <<<"$NODES" && \
     grep -qx '/blob_lidar_filter' <<<"$NODES" && \
     grep -qx '/restaurant_field_frame_publisher' <<<"$NODES" && \
     grep -qx '/global_localization' <<<"$SERVICES" && \
     grep -qx '/request_nomotion_update' <<<"$SERVICES"; then
    STACK_READY=true
    break
  fi
  sleep 1
done
[[ "$STACK_READY" == true ]] || die "60 秒内 AMCL/地图/雷达服务未就绪，请查看 ${SESSION_LOG_DIR}/roslaunch.log"

timeout 8 rostopic echo -n 1 /map >/dev/null 2>&1 || die "/map 没有有效消息"
timeout 8 rostopic echo -n 1 /scan_filtered >/dev/null 2>&1 || die "/scan_filtered 没有有效消息"

echo
echo "系统已就绪。搬车时保持底盘断开驱动动作，放稳后再按标定终端提示操作。"
echo "雷达全局定位通过数值门槛后，仍要在 RViz 确认雷达点与地图墙体重合。"
echo

rosrun restaurant_3d_clean navigation_field_calibrator.py --radar-relocalize

echo
echo "四点标定流程结束；报告保存在工作空间 logs/calibration/。"
