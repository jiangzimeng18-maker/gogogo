#ifndef RESTAURANT_3D_CLEAN_NAVIGATION_SAFETY_HPP_
#define RESTAURANT_3D_CLEAN_NAVIGATION_SAFETY_HPP_

#include <nav_msgs/OccupancyGrid.h>
#include <sensor_msgs/LaserScan.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

namespace restaurant_navigation_safety {

struct FootprintSpec {
  double radius_m;
  double safety_margin_m;
};

inline double normalizeYaw(double yaw) {
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

template <typename PoseType>
bool footprintIsClear(const nav_msgs::OccupancyGrid& map,
                      const PoseType& map_pose,
                      const FootprintSpec& footprint,
                      int occupied_threshold,
                      std::string& reason) {
  const nav_msgs::MapMetaData& info = map.info;
  if (!(info.resolution > 0.0f) || info.width == 0 || info.height == 0 ||
      map.data.size() != static_cast<std::size_t>(info.width) * info.height) {
    reason = "地图元数据无效";
    return false;
  }
  const double map_origin_yaw = tf2::getYaw(info.origin.orientation);
  if (!std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y) ||
      !std::isfinite(map_origin_yaw) || !std::isfinite(map_pose.x) ||
      !std::isfinite(map_pose.y) || !std::isfinite(map_pose.yaw) ||
      occupied_threshold < 1 || occupied_threshold > 100) {
    reason = "地图原点、待检位姿或占用阈值无效";
    return false;
  }

  const double radius = footprint.radius_m + footprint.safety_margin_m;
  if (!std::isfinite(footprint.radius_m) ||
      !std::isfinite(footprint.safety_margin_m) ||
      footprint.safety_margin_m < 0.0 ||
      !std::isfinite(radius) || !(radius > 0.0)) {
    reason = "圆形 footprint 半径无效";
    return false;
  }

  const double origin_cosine = std::cos(map_origin_yaw);
  const double origin_sine = std::sin(map_origin_yaw);
  const double delta_x = map_pose.x - info.origin.position.x;
  const double delta_y = map_pose.y - info.origin.position.y;
  const double center_x = origin_cosine * delta_x + origin_sine * delta_y;
  const double center_y = -origin_sine * delta_x + origin_cosine * delta_y;

  const double resolution = static_cast<double>(info.resolution);
  const int minimum_cell_x = static_cast<int>(std::floor((center_x - radius) / resolution));
  const int maximum_cell_x = static_cast<int>(std::floor((center_x + radius) / resolution));
  const int minimum_cell_y = static_cast<int>(std::floor((center_y - radius) / resolution));
  const int maximum_cell_y = static_cast<int>(std::floor((center_y + radius) / resolution));
  const double radius_squared = radius * radius;

  for (int cell_y = minimum_cell_y; cell_y <= maximum_cell_y; ++cell_y) {
    for (int cell_x = minimum_cell_x; cell_x <= maximum_cell_x; ++cell_x) {
      const double local_cell_x = static_cast<double>(cell_x) * resolution;
      const double local_cell_y = static_cast<double>(cell_y) * resolution;
      const double nearest_x =
          std::max(local_cell_x, std::min(center_x, local_cell_x + resolution));
      const double nearest_y =
          std::max(local_cell_y, std::min(center_y, local_cell_y + resolution));
      const double nearest_delta_x = center_x - nearest_x;
      const double nearest_delta_y = center_y - nearest_y;
      if (nearest_delta_x * nearest_delta_x + nearest_delta_y * nearest_delta_y >
          radius_squared + 1e-12) {
        continue;
      }
      if (cell_x < 0 || cell_y < 0 || cell_x >= static_cast<int>(info.width) ||
          cell_y >= static_cast<int>(info.height)) {
        reason = "完整圆形 footprint 超出地图边界";
        return false;
      }
      const std::size_t data_index =
          static_cast<std::size_t>(cell_y) * info.width + static_cast<std::size_t>(cell_x);
      const int occupancy = static_cast<int>(map.data[data_index]);
      if (occupancy < 0 || occupancy >= occupied_threshold) {
        std::ostringstream stream;
        stream << "完整圆形 footprint 与栅格 (" << cell_x << ", " << cell_y
               << ") 相交，occupancy=" << occupancy;
        reason = stream.str();
        return false;
      }
    }
  }
  reason.clear();
  return true;
}

template <typename PoseType>
bool straightPathIsClear(const nav_msgs::OccupancyGrid& map,
                         const PoseType& start_map_pose,
                         double heading_rad,
                         double distance_m,
                         double sample_step_m,
                         const FootprintSpec& footprint,
                         int occupied_threshold,
                         std::string& reason) {
  if (!std::isfinite(heading_rad) || !std::isfinite(distance_m) ||
      !std::isfinite(sample_step_m) || distance_m < 0.0 ||
      !(sample_step_m > 0.0)) {
    reason = "直线路径的航向、距离或采样间隔无效";
    return false;
  }
  const int segments = std::max(
      1, static_cast<int>(std::ceil(distance_m / sample_step_m)));
  for (int index = 0; index <= segments; ++index) {
    const double travelled =
        distance_m * static_cast<double>(index) / static_cast<double>(segments);
    PoseType sample = start_map_pose;
    sample.x = start_map_pose.x + travelled * std::cos(heading_rad);
    sample.y = start_map_pose.y + travelled * std::sin(heading_rad);
    sample.yaw = heading_rad;
    std::string footprint_reason;
    if (!footprintIsClear(
            map, sample, footprint, occupied_threshold, footprint_reason)) {
      std::ostringstream message;
      message << "直线路径 " << travelled << "m 处不安全："
              << footprint_reason;
      reason = message.str();
      return false;
    }
  }
  reason.clear();
  return true;
}

inline bool laserSweepIsClear(
    const sensor_msgs::LaserScan& scan,
    const tf2::Transform& base_from_scan,
    double linear_mps,
    double hard_radius_m,
    double lookahead_time_s,
    double minimum_lookahead_m,
    double maximum_scan_range_m,
    int minimum_valid_points,
    std::string& reason) {
  if (!std::isfinite(linear_mps) || !std::isfinite(hard_radius_m) ||
      !std::isfinite(lookahead_time_s) ||
      !std::isfinite(minimum_lookahead_m) ||
      !std::isfinite(maximum_scan_range_m) || !(hard_radius_m > 0.0) ||
      lookahead_time_s < 0.0 || minimum_lookahead_m < 0.0 ||
      !(maximum_scan_range_m > 0.0) || minimum_valid_points < 1 ||
      scan.ranges.empty() || !std::isfinite(scan.angle_min) ||
      !std::isfinite(scan.angle_increment) ||
      !(scan.angle_increment > 0.0)) {
    reason = "实时雷达扫掠检查参数无效";
    return false;
  }

  const double commanded_travel = linear_mps * lookahead_time_s;
  const double directional_lookahead =
      std::fabs(linear_mps) > 1e-6
          ? std::max(std::fabs(commanded_travel), minimum_lookahead_m)
          : 0.0;
  const double minimum_center_x =
      linear_mps < 0.0 ? -directional_lookahead : 0.0;
  const double maximum_center_x =
      linear_mps > 0.0 ? directional_lookahead : 0.0;
  int valid_points = 0;
  double angle = scan.angle_min;
  const double usable_maximum_range =
      std::min<double>(scan.range_max, maximum_scan_range_m);
  for (std::size_t index = 0; index < scan.ranges.size();
       ++index, angle += scan.angle_increment) {
    const double range = static_cast<double>(scan.ranges[index]);
    if (!std::isfinite(range) || range < scan.range_min ||
        range > usable_maximum_range) {
      continue;
    }
    ++valid_points;
    const tf2::Vector3 scan_point(
        range * std::cos(angle), range * std::sin(angle), 0.0);
    const tf2::Vector3 base_point = base_from_scan * scan_point;
    const double nearest_center_x = std::max(
        minimum_center_x, std::min(base_point.x(), maximum_center_x));
    if (std::hypot(
            base_point.x() - nearest_center_x, base_point.y()) <=
        hard_radius_m) {
      std::ostringstream message;
      message << "扫掠圆内有障碍 base=(" << base_point.x() << ","
              << base_point.y() << ")m，硬半径=" << hard_radius_m << "m";
      reason = message.str();
      return false;
    }
  }
  if (valid_points < minimum_valid_points) {
    std::ostringstream message;
    message << maximum_scan_range_m << "m 内有效雷达点只有 "
            << valid_points << "，少于 " << minimum_valid_points;
    reason = message.str();
    return false;
  }
  reason.clear();
  return true;
}

// move_base 发布的 local costmap 已经用机器人 footprint 完成膨胀；该栅格的每个
// 单元表示“机器人中心放在这里”的代价。再次用完整 footprint 扫描会重复计算车体
// 半径，产生约两倍的假碰撞距离，因此运行期只检查当前机器人中心格。
template <typename PoseType>
bool costmapCenterIsClear(const nav_msgs::OccupancyGrid& costmap,
                          const PoseType& map_pose,
                          int collision_threshold,
                          std::string& reason) {
  const nav_msgs::MapMetaData& info = costmap.info;
  if (!(info.resolution > 0.0f) || info.width == 0 || info.height == 0 ||
      costmap.data.size() != static_cast<std::size_t>(info.width) * info.height) {
    reason = "局部代价地图元数据无效";
    return false;
  }
  const double origin_yaw = tf2::getYaw(info.origin.orientation);
  if (!std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y) ||
      !std::isfinite(origin_yaw) || !std::isfinite(map_pose.x) ||
      !std::isfinite(map_pose.y) || collision_threshold < 1 ||
      collision_threshold > 100) {
    reason = "局部代价地图原点、机器人中心或碰撞阈值无效";
    return false;
  }

  const double delta_x = map_pose.x - info.origin.position.x;
  const double delta_y = map_pose.y - info.origin.position.y;
  const double origin_cosine = std::cos(origin_yaw);
  const double origin_sine = std::sin(origin_yaw);
  const double local_x = origin_cosine * delta_x + origin_sine * delta_y;
  const double local_y = -origin_sine * delta_x + origin_cosine * delta_y;
  const int cell_x = static_cast<int>(std::floor(local_x / info.resolution));
  const int cell_y = static_cast<int>(std::floor(local_y / info.resolution));
  if (cell_x < 0 || cell_y < 0 || cell_x >= static_cast<int>(info.width) ||
      cell_y >= static_cast<int>(info.height)) {
    reason = "机器人中心超出局部代价地图边界";
    return false;
  }

  const std::size_t data_index =
      static_cast<std::size_t>(cell_y) * info.width + static_cast<std::size_t>(cell_x);
  const int occupancy = static_cast<int>(costmap.data[data_index]);
  if (occupancy < 0 || occupancy >= collision_threshold) {
    std::ostringstream stream;
    stream << "机器人中心格 (" << cell_x << ", " << cell_y
           << ") 为硬碰撞或未知区域，occupancy=" << occupancy;
    reason = stream.str();
    return false;
  }
  reason.clear();
  return true;
}

}  // namespace restaurant_navigation_safety

#endif  // RESTAURANT_3D_CLEAN_NAVIGATION_SAFETY_HPP_
