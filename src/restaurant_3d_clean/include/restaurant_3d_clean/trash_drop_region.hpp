#ifndef RESTAURANT_3D_CLEAN_TRASH_DROP_REGION_HPP
#define RESTAURANT_3D_CLEAN_TRASH_DROP_REGION_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <sstream>
#include <string>

namespace restaurant_trash_drop {

// ArmPosition 服务坐标单位统一为 mm：x 向车体右侧、y 向前、z 向上。
struct ArmPoint {
  double x;
  double y;
  double z;
};

struct RegionConfig {
  // 垃圾中心允许落入的桶内安全圆半径，不是桶的实体半径。
  double safe_drop_radius_mm;
  // 桶内候选点搜索分度。
  double candidate_step_mm;
  // 优先选择的机械臂水平工作半径；用于避开 330mm 附近的极限伸展。
  double preferred_arm_radius_mm;
};

struct DropPlan {
  bool valid;
  ArmPoint drop_pose;
  double bin_offset_left_mm;
  double bin_offset_forward_mm;
  double score;

  DropPlan()
      : valid(false),
        drop_pose{0.0, 0.0, 0.0},
        bin_offset_left_mm(0.0),
        bin_offset_forward_mm(0.0),
        score(std::numeric_limits<double>::infinity()) {}
};

using CandidateValidator =
    std::function<bool(double, double, std::string&)>;

inline bool finitePoint(const ArmPoint& point) {
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

// 在桶内安全圆中搜索投放点。机械臂动作本身由通用动作表解释；候选回调按
// 相同平面偏移解析整张动作表，因此 move 只查终点、path 才查真实插值轨迹。
inline bool findDropPlan(
    double bin_x_right_mm, double bin_forward_mm,
    const ArmPoint& nominal_drop_pose, const RegionConfig& config,
    const CandidateValidator& candidate_validator, DropPlan& output,
    std::string& error) {
  output = DropPlan();
  if (!std::isfinite(bin_x_right_mm) || !std::isfinite(bin_forward_mm) ||
      !finitePoint(nominal_drop_pose) ||
      !(config.safe_drop_radius_mm > 0.0) ||
      !(config.candidate_step_mm > 0.0) ||
      !(config.preferred_arm_radius_mm > 0.0) || !candidate_validator) {
    error = "垃圾桶区域选点输入无效";
    return false;
  }

  const int grid_radius = static_cast<int>(
      std::ceil(config.safe_drop_radius_mm / config.candidate_step_mm));
  std::size_t inside_candidates = 0;
  std::size_t sequence_rejections = 0;
  std::string last_rejection;

  for (int ix = -grid_radius; ix <= grid_radius; ++ix) {
    for (int iy = -grid_radius; iy <= grid_radius; ++iy) {
      const double offset_x_right = ix * config.candidate_step_mm;
      const double offset_forward = iy * config.candidate_step_mm;
      const double offset_radius = std::hypot(offset_x_right, offset_forward);
      if (offset_radius > config.safe_drop_radius_mm + 1e-9) {
        continue;
      }
      ++inside_candidates;

      const ArmPoint candidate{
          bin_x_right_mm + offset_x_right,
          bin_forward_mm + offset_forward,
          nominal_drop_pose.z};
      const double shift_x = candidate.x - nominal_drop_pose.x;
      const double shift_y = candidate.y - nominal_drop_pose.y;
      std::string sequence_error;
      if (!candidate_validator(shift_x, shift_y, sequence_error)) {
        ++sequence_rejections;
        last_rejection = sequence_error;
        continue;
      }

      const double arm_radius = std::hypot(candidate.x, candidate.y);
      // 舒适工作半径是主目标；其次减少底座横摆，再略微偏好桶心。
      const double score =
          10.0 * std::fabs(arm_radius - config.preferred_arm_radius_mm) +
          0.25 * std::fabs(candidate.x) + 0.05 * offset_radius;
      if (!output.valid || score < output.score) {
        output.valid = true;
        output.drop_pose = candidate;
        // 对外日志继续按 ROS/车体“左正”报告桶内偏移；机械臂点本身为右正。
        output.bin_offset_left_mm = -offset_x_right;
        output.bin_offset_forward_mm = offset_forward;
        output.score = score;
      }
    }
  }

  if (!output.valid) {
    std::ostringstream stream;
    stream << "桶内 " << inside_candidates
           << " 个候选均不能执行配置的 drop_trash 动作表；动作表拒绝="
           << sequence_rejections;
    if (!last_rejection.empty()) {
      stream << "；最后原因=" << last_rejection;
    }
    error = stream.str();
    return false;
  }
  error.clear();
  return true;
}

}  // namespace restaurant_trash_drop

#endif  // RESTAURANT_3D_CLEAN_TRASH_DROP_REGION_HPP
