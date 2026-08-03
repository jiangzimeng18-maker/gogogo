#!/usr/bin/env bash
# mapping.sh 内部使用：启动正式地图、已验收 field sidecar 和只读 RViz 预览。

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
NOETIC_SETUP="/opt/ros/noetic/setup.bash"
MAP_NAME="restaurant_2026.yaml"
REPORT_NAME="restaurant_2026.field.yaml"

die() {
  echo "错误：$*" >&2
  exit 1
}

usage() {
  cat <<'EOF'
用法：
  bash scripts/mapping.sh preview

固定使用正式地图 restaurant_2026.yaml，只启动：
  - map_server
  - 与正式运行相同的 field sidecar 发布器
  - 以 field 为 Fixed Frame、分度 0.5m 的 RViz

不会启动底盘、move_base、AMCL、机械臂，也不会发布 /cmd_vel。
按 Ctrl-C 关闭本次预览。
EOF
}

if (($# > 0)); then
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "本脚本不接受地图参数；固定使用 ${MAP_NAME}"
      ;;
  esac
fi

[[ -f "$NOETIC_SETUP" ]] || die "找不到 ROS Noetic：$NOETIC_SETUP"
[[ -f "$REPO_ROOT/devel/setup.bash" ]] || die "工作空间尚未编译"
[[ -f "$REPO_ROOT/src/upros_navigation/maps/$MAP_NAME" ]] || die "找不到正式地图 $MAP_NAME"
[[ -n "${DISPLAY:-}" ]] || die "当前没有 DISPLAY，无法打开 RViz"

set +u
# shellcheck disable=SC1091
source "$NOETIC_SETUP"
# shellcheck disable=SC1091
source "$REPO_ROOT/devel/setup.bash"
set -u

command -v roslaunch >/dev/null 2>&1 || die "找不到 roslaunch"
command -v rosnode >/dev/null 2>&1 || die "找不到 rosnode"

existing_nodes="$(rosnode list 2>/dev/null | grep -v '^/rosout$' || true)"
if [[ -n "$existing_nodes" ]]; then
  echo "检测到现有 ROS 节点：" >&2
  printf '%s\n' "$existing_nodes" >&2
  die "请先结束现有 ROS 会话；预览脚本不会清理其他进程"
fi

echo "启动正式坐标只读预览：地图=$MAP_NAME，Grid=0.5m，Fixed Frame=field"
echo "本次只读取并验证报告，不会在线重算或覆盖：$REPO_ROOT/src/upros_navigation/maps/$REPORT_NAME"
exec roslaunch restaurant_3d_clean field_frame_preview.launch \
  map_name:="$MAP_NAME" alignment_report_name:="$REPORT_NAME"
