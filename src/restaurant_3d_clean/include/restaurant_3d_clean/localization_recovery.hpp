#ifndef RESTAURANT_3D_CLEAN_LOCALIZATION_RECOVERY_HPP_
#define RESTAURANT_3D_CLEAN_LOCALIZATION_RECOVERY_HPP_

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_srvs/Empty.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>

#include "restaurant_3d_clean/localization_matcher.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace restaurant_localization {

struct RecoveryConfig {
  RecoveryConfig()
      : enabled(true), stall_timeout_s(8.0), stall_progress_m(0.025),
        stall_progress_yaw_rad(0.08726646259971647), scan_stale_timeout_s(0.60),
        wheel_track_m(0.216), wheel_odom_stale_timeout_s(0.30),
        stationary_linear_speed_mps(0.01),
        stationary_angular_speed_rps(0.03),
        stationary_wheel_speed_mps(0.015), wheel_stable_hold_s(0.25),
        wheel_stop_timeout_s(3.0), quick_scan_count(3), deep_scan_count(5),
        relocalization_stop_hold_s(1.0), scan_pose_stability_m(0.025),
        scan_pose_stability_yaw_rad(0.03490658503988659),
        stationary_odom_motion_m(0.008),
        stationary_odom_motion_yaw_rad(0.017453292519943295),
        stable_approximate_enabled(false),
        stable_approximate_match_fraction(0.68),
        stable_approximate_mean_distance_m(0.04),
        recovery_retry_wait_s(0.25),
        coarse_search_xy_m(0.20), coarse_search_xy_step_m(0.02),
        coarse_search_yaw_rad(0.20943951023931956),
        coarse_search_yaw_step_rad(0.03490658503988659),
        expanded_search_xy_m(0.35), expanded_search_xy_step_m(0.025),
        expanded_search_yaw_rad(0.3490658503988659),
        expanded_search_yaw_step_rad(0.03490658503988659),
        anchor_max_age_s(120.0), anchor_max_disagreement_m(0.85),
        anchor_max_disagreement_yaw_rad(0.5235987755982988),
        initial_covariance_xy_m(0.03),
        initial_covariance_yaw_rad(0.03490658503988659),
        nomotion_update_count(3), verification_scan_count(3),
        verification_timeout_s(3.0) {}

  bool enabled;
  double stall_timeout_s;
  double stall_progress_m;
  double stall_progress_yaw_rad;
  MatchConfig match;
  double scan_stale_timeout_s;
  double wheel_track_m;
  double wheel_odom_stale_timeout_s;
  double stationary_linear_speed_mps;
  double stationary_angular_speed_rps;
  double stationary_wheel_speed_mps;
  double wheel_stable_hold_s;
  double wheel_stop_timeout_s;
  int quick_scan_count;
  int deep_scan_count;
  double relocalization_stop_hold_s;
  double scan_pose_stability_m;
  double scan_pose_stability_yaw_rad;
  double stationary_odom_motion_m;
  double stationary_odom_motion_yaw_rad;
  bool stable_approximate_enabled;
  double stable_approximate_match_fraction;
  double stable_approximate_mean_distance_m;
  double recovery_retry_wait_s;
  double coarse_search_xy_m;
  double coarse_search_xy_step_m;
  double coarse_search_yaw_rad;
  double coarse_search_yaw_step_rad;
  double expanded_search_xy_m;
  double expanded_search_xy_step_m;
  double expanded_search_yaw_rad;
  double expanded_search_yaw_step_rad;
  double anchor_max_age_s;
  double anchor_max_disagreement_m;
  double anchor_max_disagreement_yaw_rad;
  double initial_covariance_xy_m;
  double initial_covariance_yaw_rad;
  int nomotion_update_count;
  int verification_scan_count;
  double verification_timeout_s;
};

inline double degreesToRadians(double degrees) {
  return degrees * 0.017453292519943295;
}

inline bool loadRecoveryConfig(const ros::NodeHandle &pnh,
                               RecoveryConfig &config, std::string &error) {
  const std::string prefix = "localization_recovery/";
  bool ok = true;
  std::ostringstream errors;
  const auto require_double = [&](const std::string &name, double &value) {
    if (!pnh.getParam(prefix + name, value) || !std::isfinite(value)) {
      errors << "~" << prefix << name << " 缺失或不是有限数；";
      ok = false;
    }
  };
  const auto require_int = [&](const std::string &name, int &value) {
    if (!pnh.getParam(prefix + name, value)) {
      errors << "~" << prefix << name << " 缺失或不是整数；";
      ok = false;
    }
  };
  const auto require_bool = [&](const std::string &name, bool &value) {
    if (!pnh.getParam(prefix + name, value)) {
      errors << "~" << prefix << name << " 缺失或不是布尔值；";
      ok = false;
    }
  };

  double stall_progress_deg = 0.0;
  double ambiguity_distinct_yaw_deg = 0.0;
  double coarse_search_yaw_deg = 0.0;
  double coarse_search_yaw_step_deg = 0.0;
  double expanded_search_yaw_deg = 0.0;
  double expanded_search_yaw_step_deg = 0.0;
  double anchor_max_disagreement_yaw_deg = 0.0;
  double fine_search_yaw_deg = 0.0;
  double fine_search_yaw_step_deg = 0.0;
  double initial_covariance_yaw_deg = 0.0;
  double scan_pose_stability_yaw_deg = 0.0;
  double stationary_odom_motion_yaw_deg = 0.0;

  require_bool("enabled", config.enabled);
  require_double("stall_timeout_s", config.stall_timeout_s);
  require_double("stall_progress_m", config.stall_progress_m);
  require_double("stall_progress_deg", stall_progress_deg);
  require_int("maximum_scan_beams", config.match.maximum_scan_beams);
  require_int("minimum_valid_beams", config.match.minimum_valid_beams);
  require_double("scan_minimum_range_m", config.match.scan_minimum_range_m);
  require_double("scan_maximum_range_m", config.match.scan_maximum_range_m);
  require_double("scan_stale_timeout_s", config.scan_stale_timeout_s);
  require_double("wheel_track_m", config.wheel_track_m);
  require_double("wheel_odom_stale_timeout_s",
                 config.wheel_odom_stale_timeout_s);
  require_double("stationary_linear_speed_mps",
                 config.stationary_linear_speed_mps);
  require_double("stationary_angular_speed_rps",
                 config.stationary_angular_speed_rps);
  require_double("stationary_wheel_speed_mps",
                 config.stationary_wheel_speed_mps);
  require_double("wheel_stable_hold_s", config.wheel_stable_hold_s);
  require_double("wheel_stop_timeout_s", config.wheel_stop_timeout_s);
  require_int("quick_scan_count", config.quick_scan_count);
  require_int("deep_scan_count", config.deep_scan_count);
  require_double("relocalization_stop_hold_s",
                 config.relocalization_stop_hold_s);
  require_double("scan_pose_stability_m", config.scan_pose_stability_m);
  require_double("scan_pose_stability_yaw_deg",
                 scan_pose_stability_yaw_deg);
  require_double("stationary_odom_motion_m",
                 config.stationary_odom_motion_m);
  require_double("stationary_odom_motion_yaw_deg",
                 stationary_odom_motion_yaw_deg);
  require_bool("stable_approximate_enabled",
               config.stable_approximate_enabled);
  require_double("stable_approximate_match_fraction",
                 config.stable_approximate_match_fraction);
  require_double("stable_approximate_mean_distance_m",
                 config.stable_approximate_mean_distance_m);
  require_double("recovery_retry_wait_s", config.recovery_retry_wait_s);
  require_double("endpoint_match_distance_m",
                 config.match.endpoint_match_distance_m);
  require_double("good_match_fraction", config.match.good_match_fraction);
  require_double("good_mean_distance_m", config.match.good_mean_distance_m);
  require_double("distance_cap_m", config.match.distance_cap_m);
  require_double("trimmed_fraction", config.match.trimmed_fraction);
  require_double("unmatched_penalty_m", config.match.unmatched_penalty_m);
  require_double("minimum_mean_improvement_m",
                 config.match.minimum_mean_improvement_m);
  require_double("minimum_fraction_improvement",
                 config.match.minimum_fraction_improvement);
  require_double("translation_prior_weight",
                 config.match.translation_prior_weight);
  require_double("yaw_prior_weight", config.match.yaw_prior_weight);
  require_double("ambiguity_cost_margin", config.match.ambiguity_cost_margin);
  require_double("ambiguity_distinct_xy_m",
                 config.match.ambiguity_distinct_xy_m);
  require_double("ambiguity_distinct_yaw_deg", ambiguity_distinct_yaw_deg);
  require_double("coarse_search_xy_m", config.coarse_search_xy_m);
  require_double("coarse_search_xy_step_m", config.coarse_search_xy_step_m);
  require_double("coarse_search_yaw_deg", coarse_search_yaw_deg);
  require_double("coarse_search_yaw_step_deg", coarse_search_yaw_step_deg);
  require_double("expanded_search_xy_m", config.expanded_search_xy_m);
  require_double("expanded_search_xy_step_m", config.expanded_search_xy_step_m);
  require_double("expanded_search_yaw_deg", expanded_search_yaw_deg);
  require_double("expanded_search_yaw_step_deg", expanded_search_yaw_step_deg);
  require_double("anchor_max_age_s", config.anchor_max_age_s);
  require_double("anchor_max_disagreement_m",
                 config.anchor_max_disagreement_m);
  require_double("anchor_max_disagreement_yaw_deg",
                 anchor_max_disagreement_yaw_deg);
  require_double("fine_search_xy_m", config.match.fine_xy_range_m);
  require_double("fine_search_xy_step_m", config.match.fine_xy_step_m);
  require_double("fine_search_yaw_deg", fine_search_yaw_deg);
  require_double("fine_search_yaw_step_deg", fine_search_yaw_step_deg);
  require_double("initial_covariance_xy_m", config.initial_covariance_xy_m);
  require_double("initial_covariance_yaw_deg", initial_covariance_yaw_deg);
  require_int("nomotion_update_count", config.nomotion_update_count);
  require_int("verification_scan_count", config.verification_scan_count);
  require_double("verification_timeout_s", config.verification_timeout_s);

  if (!ok) {
    error = errors.str();
    return false;
  }
  config.stall_progress_yaw_rad = degreesToRadians(stall_progress_deg);
  config.match.ambiguity_distinct_yaw_rad =
      degreesToRadians(ambiguity_distinct_yaw_deg);
  config.coarse_search_yaw_rad = degreesToRadians(coarse_search_yaw_deg);
  config.coarse_search_yaw_step_rad =
      degreesToRadians(coarse_search_yaw_step_deg);
  config.expanded_search_yaw_rad = degreesToRadians(expanded_search_yaw_deg);
  config.expanded_search_yaw_step_rad =
      degreesToRadians(expanded_search_yaw_step_deg);
  config.anchor_max_disagreement_yaw_rad =
      degreesToRadians(anchor_max_disagreement_yaw_deg);
  config.match.fine_yaw_range_rad = degreesToRadians(fine_search_yaw_deg);
  config.match.fine_yaw_step_rad = degreesToRadians(fine_search_yaw_step_deg);
  config.initial_covariance_yaw_rad =
      degreesToRadians(initial_covariance_yaw_deg);
  config.scan_pose_stability_yaw_rad =
      degreesToRadians(scan_pose_stability_yaw_deg);
  config.stationary_odom_motion_yaw_rad =
      degreesToRadians(stationary_odom_motion_yaw_deg);

  const auto in_range = [&](const std::string &name, double value,
                            double minimum, double maximum) {
    if (value < minimum || value > maximum) {
      errors << "~" << prefix << name << " 必须位于 [" << minimum << ","
             << maximum << "]；";
      ok = false;
    }
  };
  in_range("stall_timeout_s", config.stall_timeout_s, 2.0, 30.0);
  in_range("stall_progress_m", config.stall_progress_m, 0.005, 0.10);
  in_range("stall_progress_deg", stall_progress_deg, 1.0, 30.0);
  if (config.match.maximum_scan_beams < 40 ||
      config.match.maximum_scan_beams > 720) {
    errors << "maximum_scan_beams 必须位于 [40,720]；";
    ok = false;
  }
  if (config.match.minimum_valid_beams < 20 ||
      config.match.minimum_valid_beams > config.match.maximum_scan_beams) {
    errors << "minimum_valid_beams 必须位于 [20,maximum_scan_beams]；";
    ok = false;
  }
  in_range("scan_minimum_range_m", config.match.scan_minimum_range_m, 0.02,
           1.0);
  in_range("scan_maximum_range_m", config.match.scan_maximum_range_m, 1.0, 8.0);
  in_range("scan_stale_timeout_s", config.scan_stale_timeout_s, 0.1, 2.0);
  in_range("wheel_track_m", config.wheel_track_m, 0.10, 0.80);
  in_range("wheel_odom_stale_timeout_s",
           config.wheel_odom_stale_timeout_s, 0.05, 2.0);
  in_range("stationary_linear_speed_mps",
           config.stationary_linear_speed_mps, 0.001, 0.05);
  in_range("stationary_angular_speed_rps",
           config.stationary_angular_speed_rps, 0.005, 0.20);
  in_range("stationary_wheel_speed_mps",
           config.stationary_wheel_speed_mps, 0.001, 0.08);
  in_range("wheel_stable_hold_s", config.wheel_stable_hold_s, 0.15, 1.0);
  in_range("wheel_stop_timeout_s", config.wheel_stop_timeout_s, 0.5, 10.0);
  if (config.quick_scan_count < 2 || config.quick_scan_count > 5) {
    errors << "quick_scan_count 必须位于 [2,5]；";
    ok = false;
  }
  if (config.deep_scan_count < 3 || config.deep_scan_count > 10) {
    errors << "deep_scan_count 必须位于 [3,10]；";
    ok = false;
  }
  if (config.relocalization_stop_hold_s < 0.0) {
    errors << "~" << prefix
           << "relocalization_stop_hold_s 不能小于 0；";
    ok = false;
  }
  in_range("scan_pose_stability_m", config.scan_pose_stability_m, 0.005,
           0.10);
  in_range("scan_pose_stability_yaw_deg", scan_pose_stability_yaw_deg,
           0.2, 10.0);
  in_range("stationary_odom_motion_m", config.stationary_odom_motion_m,
           0.001, 0.05);
  in_range("stationary_odom_motion_yaw_deg",
           stationary_odom_motion_yaw_deg, 0.1, 5.0);
  in_range("stable_approximate_match_fraction",
           config.stable_approximate_match_fraction, 0.50,
           config.match.good_match_fraction);
  in_range("stable_approximate_mean_distance_m",
           config.stable_approximate_mean_distance_m, 0.005,
           config.match.good_mean_distance_m);
  in_range("recovery_retry_wait_s", config.recovery_retry_wait_s, 0.05, 2.0);
  in_range("endpoint_match_distance_m", config.match.endpoint_match_distance_m,
           0.01, 0.15);
  in_range("good_match_fraction", config.match.good_match_fraction, 0.50, 1.0);
  in_range("good_mean_distance_m", config.match.good_mean_distance_m, 0.005,
           0.15);
  in_range("distance_cap_m", config.match.distance_cap_m, 0.10, 1.0);
  in_range("trimmed_fraction", config.match.trimmed_fraction, 0.60, 1.0);
  in_range("unmatched_penalty_m", config.match.unmatched_penalty_m, 0.0, 0.50);
  in_range("minimum_mean_improvement_m",
           config.match.minimum_mean_improvement_m, 0.005, 0.20);
  in_range("minimum_fraction_improvement",
           config.match.minimum_fraction_improvement, 0.05, 0.80);
  in_range("translation_prior_weight", config.match.translation_prior_weight,
           0.0, 0.20);
  in_range("yaw_prior_weight", config.match.yaw_prior_weight, 0.0, 0.20);
  in_range("ambiguity_cost_margin", config.match.ambiguity_cost_margin, 0.001,
           0.05);
  in_range("ambiguity_distinct_xy_m", config.match.ambiguity_distinct_xy_m,
           0.03, 0.30);
  in_range("ambiguity_distinct_yaw_deg", ambiguity_distinct_yaw_deg, 1.0, 30.0);
  in_range("coarse_search_xy_m", config.coarse_search_xy_m, 0.05, 0.40);
  in_range("coarse_search_xy_step_m", config.coarse_search_xy_step_m, 0.005,
           0.05);
  in_range("coarse_search_yaw_deg", coarse_search_yaw_deg, 2.0, 30.0);
  in_range("coarse_search_yaw_step_deg", coarse_search_yaw_step_deg, 0.5, 5.0);
  in_range("expanded_search_xy_m", config.expanded_search_xy_m,
           config.coarse_search_xy_m, 0.50);
  in_range("expanded_search_xy_step_m", config.expanded_search_xy_step_m, 0.005,
           0.05);
  in_range("expanded_search_yaw_deg", expanded_search_yaw_deg,
           coarse_search_yaw_deg, 45.0);
  in_range("expanded_search_yaw_step_deg", expanded_search_yaw_step_deg, 0.5,
           5.0);
  in_range("anchor_max_age_s", config.anchor_max_age_s, 5.0, 300.0);
  in_range("anchor_max_disagreement_m", config.anchor_max_disagreement_m,
           config.expanded_search_xy_m, 1.20);
  in_range("anchor_max_disagreement_yaw_deg",
           anchor_max_disagreement_yaw_deg, expanded_search_yaw_deg, 90.0);
  in_range("fine_search_xy_m", config.match.fine_xy_range_m, 0.005, 0.08);
  in_range("fine_search_xy_step_m", config.match.fine_xy_step_m, 0.001, 0.02);
  in_range("fine_search_yaw_deg", fine_search_yaw_deg, 0.5, 5.0);
  in_range("fine_search_yaw_step_deg", fine_search_yaw_step_deg, 0.1, 1.0);
  in_range("initial_covariance_xy_m", config.initial_covariance_xy_m, 0.005,
           0.15);
  in_range("initial_covariance_yaw_deg", initial_covariance_yaw_deg, 0.5, 15.0);
  if (config.nomotion_update_count < 1 || config.nomotion_update_count > 10) {
    errors << "nomotion_update_count 必须位于 [1,10]；";
    ok = false;
  }
  if (config.verification_scan_count < 1 ||
      config.verification_scan_count > 5) {
    errors << "verification_scan_count 必须位于 [1,5]；";
    ok = false;
  }
  in_range("verification_timeout_s", config.verification_timeout_s, 0.5, 8.0);
  error = errors.str();
  return ok;
}

enum class VerificationResult { kVerified, kRelocalized, kUnsafe };

// 节点通过回调提供“持续零速”“结构化日志”和“完整车体净空检查”。该类自己
// 只发布 /initialpose，并调用 AMCL 的无运动更新服务；它绝不会发布速度。
class LocalRelocalizer {
public:
  using StopCallback = std::function<void()>;
  using EventCallback = std::function<void(
      const std::string &, const std::string &, const std::string &)>;
  using BasePoseFilter = std::function<bool(const Pose2D &)>;
  using ResetReferenceCallback = std::function<void()>;

  LocalRelocalizer(ros::NodeHandle &nh, tf2_ros::Buffer &tf_buffer)
      : tf_buffer_(tf_buffer) {
    initial_pose_pub_ = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>(
        "/initialpose", 1, false);
    nomotion_update_client_ =
        nh.serviceClient<std_srvs::Empty>("/request_nomotion_update");
  }

  void updateMap(const nav_msgs::OccupancyGrid::ConstPtr &map,
                 int occupied_threshold, const RecoveryConfig &config) {
    if (search_wheel_guard_active_) {
      // 让步回调期间若静态地图被重新发布，本轮候选已经不再共享同一距离场。
      // 标记后立即取消并用新地图重新采集，绝不混用更新前后的评分。
      search_map_changed_during_search_ = true;
    }
    map_ = map;
    if (!map_) {
      matcher_ready_ = false;
      return;
    }
    std::string error;
    matcher_ready_ = matcher_.setMap(*map_, occupied_threshold,
                                     config.match.distance_cap_m, error);
    if (!matcher_ready_) {
      ROS_ERROR_STREAM("无法建立自动重定位距离场：" << error);
    }
  }

  void updateScan(const sensor_msgs::LaserScan::ConstPtr &scan) {
    scan_ = scan;
    scan_received_wall_ = ros::WallTime::now();
  }

  void updateWheelOdometry(const nav_msgs::Odometry::ConstPtr &odom) {
    if (!odom || odom->header.stamp.isZero()) {
      return;
    }
    const Pose2D pose(odom->pose.pose.position.x, odom->pose.pose.position.y,
                      tf2::getYaw(odom->pose.pose.orientation));
    const double linear = odom->twist.twist.linear.x;
    const double angular = odom->twist.twist.angular.z;
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.yaw) || !std::isfinite(linear) ||
        !std::isfinite(angular)) {
      return;
    }

    if (wheel_odom_ && !wheel_odom_->header.stamp.isZero()) {
      if (odom->header.stamp < wheel_odom_->header.stamp) {
        ++wheel_odom_epoch_;
      } else if (odom->header.stamp > wheel_odom_->header.stamp) {
        const double elapsed_s =
            (odom->header.stamp - wheel_odom_->header.stamp).toSec();
        const Pose2D previous(
            wheel_odom_->pose.pose.position.x,
            wheel_odom_->pose.pose.position.y,
            tf2::getYaw(wheel_odom_->pose.pose.orientation));
        const double translation =
            std::hypot(pose.x - previous.x, pose.y - previous.y);
        const double rotation =
            std::fabs(normalizeYaw(pose.yaw - previous.yaw));
        // /wheel_odom 正常约 20Hz。阈值同时随消息间隔放宽，既允许低频补帧，
        // 又把时间戳倒退或不可能的位姿跳变划入新的连续里程计 epoch。
        const double translation_limit =
            std::max(0.15, std::max(0.0, elapsed_s) * 0.80);
        const double rotation_limit =
            std::max(0.5235987755982988,
                     std::max(0.0, elapsed_s) * 2.0);
        if (!std::isfinite(elapsed_s) || elapsed_s <= 0.0 ||
            translation > translation_limit || rotation > rotation_limit) {
          ++wheel_odom_epoch_;
        }
      }
    } else {
      ++wheel_odom_epoch_;
    }
    wheel_odom_ = odom;
    wheel_odom_received_wall_ = ros::WallTime::now();

    // 局部网格搜索会分块调用 ros::spinOnce()。在这里逐条保留搜索期间的
    // 运动证据，避免一批回调最后一帧恰好重新为零时掩盖中间真实运动。
    if (search_wheel_guard_active_) {
      ++search_wheel_guard_sample_count_;
      search_wheel_guard_latest_stamp_ = odom->header.stamp;
      const double left =
          linear - angular * search_wheel_guard_wheel_track_m_ * 0.5;
      const double right =
          linear + angular * search_wheel_guard_wheel_track_m_ * 0.5;
      search_wheel_guard_max_abs_linear_mps_ =
          std::max(search_wheel_guard_max_abs_linear_mps_, std::fabs(linear));
      search_wheel_guard_max_abs_angular_rps_ =
          std::max(search_wheel_guard_max_abs_angular_rps_,
                   std::fabs(angular));
      search_wheel_guard_max_abs_wheel_mps_ =
          std::max(search_wheel_guard_max_abs_wheel_mps_,
                   std::max(std::fabs(left), std::fabs(right)));
      if (std::fabs(linear) > search_wheel_guard_linear_limit_mps_ ||
          std::fabs(angular) > search_wheel_guard_angular_limit_rps_ ||
          std::fabs(left) > search_wheel_guard_wheel_limit_mps_ ||
          std::fabs(right) > search_wheel_guard_wheel_limit_mps_) {
        search_wheel_guard_motion_observed_ = true;
      }
      if (wheel_odom_epoch_ != search_wheel_guard_start_epoch_ ||
          !last_stop_stable_wheel_pose_valid_ ||
          last_stop_stable_wheel_epoch_ != wheel_odom_epoch_) {
        search_wheel_guard_continuity_lost_ = true;
      } else {
        const double since_stop_translation_m = std::hypot(
            pose.x - last_stop_stable_wheel_pose_.x,
            pose.y - last_stop_stable_wheel_pose_.y);
        const double since_stop_yaw_rad = std::fabs(normalizeYaw(
            pose.yaw - last_stop_stable_wheel_pose_.yaw));
        if (!std::isfinite(since_stop_translation_m) ||
            !std::isfinite(since_stop_yaw_rad) ||
            since_stop_translation_m >
                search_wheel_guard_odom_translation_limit_m_ ||
            since_stop_yaw_rad > search_wheel_guard_odom_yaw_limit_rad_) {
          search_wheel_guard_continuity_lost_ = true;
        }
      }
    }
  }

  bool waitForService(const ros::Duration &timeout) {
    return nomotion_update_client_.waitForExistence(timeout);
  }

  // 启动时不能先相信 AMCL 的 map->base TF：雷达冷启动阶段的稀疏扫描可能
  // 已把粒子云拖到错误方向。先用“配置的已知起点 + base->laser 静态 TF”直接
  // 对静态地图打分；只有连续扫描都吻合时，才把该起点重新发布给 AMCL。
  // 该流程始终发布零速，本身不会驱动车体。
  bool verifyKnownBasePoseAndReseed(
      const std::string &label, const Pose2D &known_base_pose,
      const RecoveryConfig &config, double timeout_s,
      const StopCallback &publish_stop, const EventCallback &publish_event,
      const BasePoseFilter &base_pose_filter,
      const ResetReferenceCallback &reset_localization_reference) {
    if (!config.enabled) {
      publish_event("STARTUP_POSE_RESEED", label, "disabled");
      return true;
    }
    if (!matcher_ready_ || !map_) {
      publish_event("STARTUP_POSE_RESEED", label,
                    "map_matcher_unavailable");
      return false;
    }
    if (!std::isfinite(known_base_pose.x) ||
        !std::isfinite(known_base_pose.y) ||
        !std::isfinite(known_base_pose.yaw)) {
      publish_event("STARTUP_POSE_RESEED", label,
                    "known_base_pose_is_non_finite");
      return false;
    }
    if (base_pose_filter && !base_pose_filter(known_base_pose)) {
      publish_event("STARTUP_POSE_RESEED", label,
                    "known_base_footprint_blocked");
      return false;
    }

    StopState stop_state;
    if (!waitForWheelStop(label, config, publish_stop, publish_event,
                          stop_state)) {
      publish_event("STARTUP_POSE_RESEED", label,
                    "wheel_stop_could_not_be_verified");
      return false;
    }

    const double bounded_timeout_s =
        std::max(0.5, std::min(timeout_s, 30.0));
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(bounded_timeout_s);
    ros::Time last_checked_stamp = stop_state.stable_stamp;
    ros::WallTime last_score_event_wall;
    MatchScore last_score;
    bool scored_scan = false;
    int consecutive_good = 0;
    std::string last_transform_error;
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publish_stop();
      ros::spinOnce();
      if (!scan_ || scan_->header.stamp.isZero() ||
          scan_->header.stamp <= last_checked_stamp ||
          scan_received_wall_.isZero() ||
          (ros::WallTime::now() - scan_received_wall_).toSec() >
              config.scan_stale_timeout_s) {
        rate.sleep();
        continue;
      }
      if (!wheelIsStationary(config)) {
        consecutive_good = 0;
        rate.sleep();
        continue;
      }
      last_checked_stamp = scan_->header.stamp;

      tf2::Transform base_to_laser;
      if (!lookupBaseToLaser(*scan_, base_to_laser,
                             last_transform_error)) {
        consecutive_good = 0;
        rate.sleep();
        continue;
      }
      const Pose2D known_laser_pose =
          baseToLaserPose(known_base_pose, base_to_laser);
      last_score = matcher_.score(*scan_, known_laser_pose, config.match);
      scored_scan = true;
      const bool score_is_good =
          matcher_.scoreIsGood(last_score, config.match);
      if (score_is_good) {
        ++consecutive_good;
      } else {
        consecutive_good = 0;
      }

      const ros::WallTime now = ros::WallTime::now();
      if (score_is_good || last_score_event_wall.isZero() ||
          (now - last_score_event_wall).toSec() >= 1.0) {
        publish_event(
            "STARTUP_POSE_SCAN_SCORE", label,
            "consecutive_good=" + std::to_string(consecutive_good) + "," +
                "post_stop_new=true,scan_stamp_s=" +
                std::to_string(scan_->header.stamp.toSec()) + "," +
                ScanMapMatcher::scoreDetails(last_score));
        last_score_event_wall = now;
      }
      if (consecutive_good < config.verification_scan_count) {
        rate.sleep();
        continue;
      }

      publish_stop();
      if (initial_pose_pub_.getNumSubscribers() == 0) {
        publish_event("STARTUP_POSE_RESEED", label,
                      "initialpose_has_no_amcl_subscriber");
        return false;
      }
      reset_localization_reference();
      publishInitialPose(known_base_pose, config);
      ros::WallDuration(0.10).sleep();
      for (int update = 0; update < config.nomotion_update_count; ++update) {
        std_srvs::Empty request;
        if (!nomotion_update_client_.call(request)) {
          publish_event("STARTUP_POSE_RESEED", label,
                        "request_nomotion_update_failed");
          return false;
        }
        publish_stop();
        ros::spinOnce();
        ros::WallDuration(0.05).sleep();
      }
      std::ostringstream details;
      details << "verified_consecutive_scans=" << consecutive_good
              << ",base_x=" << known_base_pose.x
              << ",base_y=" << known_base_pose.y
              << ",base_yaw_deg="
              << known_base_pose.yaw * 57.29577951308232 << ","
              << ScanMapMatcher::scoreDetails(last_score);
      publish_event("STARTUP_POSE_RESEED", label, details.str());
      return true;
    }

    if (scored_scan) {
      publish_event("STARTUP_POSE_RESEED", label,
                    "known_pose_scan_mismatch:" +
                        ScanMapMatcher::scoreDetails(last_score));
    } else if (!last_transform_error.empty()) {
      publish_event("STARTUP_POSE_RESEED", label,
                    "base_to_laser_unavailable:" + last_transform_error);
    } else {
      publish_event("STARTUP_POSE_RESEED", label,
                    "fresh_scan_unavailable");
    }
    return false;
  }

  VerificationResult verifyOrRelocalize(
      const std::string &label, const RecoveryConfig &config,
      const StopCallback &publish_stop, const EventCallback &publish_event,
      const BasePoseFilter &base_pose_filter,
      const ResetReferenceCallback &reset_localization_reference,
      double maximum_hold_s = 0.0) {
    if (!config.enabled) {
      publish_event("SCAN_MAP_SCORE", label, "disabled");
      return VerificationResult::kVerified;
    }
    if (!matcher_ready_ || !map_) {
      publish_event("LOCAL_RELOCALIZATION_END", label,
                    "map_matcher_unavailable");
      return VerificationResult::kUnsafe;
    }
    const ros::WallTime recovery_started = ros::WallTime::now();
    int recovery_cycle = 0;
    while (ros::ok()) {
      publish_stop();
      if (maximum_hold_s > 0.0 &&
          (ros::WallTime::now() - recovery_started).toSec() >=
              maximum_hold_s) {
        publish_event("LOCAL_RELOCALIZATION_END", label,
                      "bounded_hold_timeout_s=" +
                          std::to_string(maximum_hold_s));
        return VerificationResult::kUnsafe;
      }

      StopState stop_state;
      if (!waitForWheelStop(label, config, publish_stop, publish_event,
                            stop_state)) {
        if (!ros::ok()) {
          break;
        }
        publishRecoveryRetry(label, ++recovery_cycle,
                             "wheel_stop_not_verified", publish_event);
        holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
        continue;
      }

      ObservedBatch quick_batch;
      if (!collectObservedBatch(label, "quick", config.quick_scan_count,
                                stop_state.stable_stamp, config, publish_stop,
                                publish_event, quick_batch)) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "quick_batch_unavailable", publish_event);
        holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
        continue;
      }
      const BatchDecision quick = analyzeBatch(
          label, "quick", quick_batch, config, publish_event);
      if (quick.strict_good || quick.stable_approximate) {
        acceptObservedBatchAsAnchor(label, quick_batch, publish_event);
        reset_localization_reference();
        publish_event(
            "STOP_CHECK_END", label,
            std::string("result=") +
                (quick.strict_good ? "quick_verified" :
                                     "quick_stable_approximate") +
                ",extra_check_s=" +
                std::to_string((ros::WallTime::now() -
                                stop_state.command_wall).toSec()));
        return VerificationResult::kVerified;
      }

      publish_event(
          "LOCAL_RELOCALIZATION_START", label,
          "quick_batch_suspicious,stop_hold_s=" +
              std::to_string(config.relocalization_stop_hold_s));
      if (!waitForDeepHold(stop_state, config, publish_stop)) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "wheel_motion_during_deep_hold", publish_event);
        continue;
      }

      ObservedBatch deep_batch;
      if (!collectObservedBatch(
              label, "deep", config.deep_scan_count,
              quick_batch.frames.back().scan->header.stamp, config,
              publish_stop, publish_event, deep_batch)) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "deep_batch_unavailable", publish_event);
        holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
        continue;
      }
      const BatchDecision deep = analyzeBatch(
          label, "deep", deep_batch, config, publish_event);
      if (deep.strict_good || deep.stable_approximate) {
        acceptObservedBatchAsAnchor(label, deep_batch, publish_event);
        reset_localization_reference();
        publish_event(
            "LOCAL_RELOCALIZATION_END", label,
            deep.strict_good
                ? "deep_batch_verified_without_initialpose"
                : "deep_batch_stable_approximate_without_initialpose");
        return VerificationResult::kVerified;
      }
      // 深度批次只要显示连续 odom 仍在移动，或最新真实轮速已经离开静止
      // 门限，就必须重新执行停车门禁并采集全新的快速/深度批次。此时即使
      // scan-map 搜索能找到高分候选，也不得向 /initialpose 发布。
      if (!deep.odom_stable || !wheelIsStationary(config)) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "deep_batch_odom_unstable_reacquire",
                             publish_event);
        continue;
      }

      const ObservedFrame &reference_frame = deep_batch.frames.back();
      ScanBatch matcher_batch;
      if (!buildMatcherBatch(deep_batch, matcher_batch)) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "continuous_odom_batch_unavailable",
                             publish_event);
        continue;
      }
      tf2::Transform base_to_laser;
      std::string transform_error;
      if (!lookupBaseToLaser(*reference_frame.scan, base_to_laser,
                             transform_error)) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "base_to_laser_unavailable:" + transform_error,
                             publish_event);
        continue;
      }
      const MatchScore baseline = matcher_.score(
          matcher_batch, reference_frame.map_laser, config.match);
      publish_event("SCAN_MAP_BATCH", label,
                    "phase=search_baseline,frames=" +
                        std::to_string(deep_batch.frames.size()) + "," +
                        ScanMapMatcher::scoreDetails(baseline));

      const ScanMapMatcher::CandidateFilter candidate_filter =
          [&](const Pose2D &laser_pose) {
            const Pose2D base_pose =
                laserToBasePose(laser_pose, base_to_laser);
            return !base_pose_filter || base_pose_filter(base_pose);
          };

      // 搜索使用已经封存的 deep_batch，但弱电脑上的网格评分可能持续超过
      // /wheel_odom 新鲜度门槛。匹配器每 64 个候选让步一次；主线程在这里
      // 持续发零速、处理订阅并逐条保留任何运动/里程计断续证据。
      beginSearchWheelGuard(config);
      std::size_t search_progress_callbacks = 0;
      std::string search_guard_abort_reason;
      const ScanMapMatcher::ProgressCallback search_progress = [&]() {
        ++search_progress_callbacks;
        publish_stop();
        ros::spinOnce();
        if (!ros::ok()) {
          search_guard_abort_reason = "ros_shutdown_during_search";
          return false;
        }
        std::string guard_reason;
        if (!searchWheelGuardHealthy(config, guard_reason)) {
          search_guard_abort_reason = guard_reason;
          return false;
        }
        return true;
      };
      const auto finish_search_guard =
          [&](const std::string &result, const std::string &reason) {
            publish_event(
                "LOCAL_RELOCALIZATION_SEARCH_GUARD", label,
                "result=" + result + ",reason=" + reason + "," +
                    searchWheelGuardDetails(search_progress_callbacks));
            endSearchWheelGuard();
          };
      publish_event(
          "LOCAL_RELOCALIZATION_SEARCH_START", label,
          "phase=multiframe_sequence," +
              searchWheelGuardDetails(search_progress_callbacks));

      std::string candidate_source = "current_amcl_multiframe";
      ros::WallTime search_phase_started = ros::WallTime::now();
      std::size_t callbacks_before_phase = search_progress_callbacks;
      SearchResult search = matcher_.search(
          matcher_batch, reference_frame.map_laser, config.match,
          config.coarse_search_xy_m, config.coarse_search_xy_step_m,
          config.coarse_search_yaw_rad, config.coarse_search_yaw_step_rad,
          candidate_filter, search_progress);
      publishSearchEvent(
          label, "multiframe_coarse", search,
          (ros::WallTime::now() - search_phase_started).toSec(),
          search_progress_callbacks - callbacks_before_phase,
          searchWheelGuardDetails(search_progress_callbacks), publish_event);
      if (!search_guard_abort_reason.empty()) {
        finish_search_guard("aborted", search_guard_abort_reason);
        publishRecoveryRetry(label, ++recovery_cycle,
                             "search_guard_aborted:" +
                                 search_guard_abort_reason,
                             publish_event);
        holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
        continue;
      }
      if (!search.accepted) {
        search_phase_started = ros::WallTime::now();
        callbacks_before_phase = search_progress_callbacks;
        search = matcher_.search(
            matcher_batch, reference_frame.map_laser, config.match,
            config.expanded_search_xy_m, config.expanded_search_xy_step_m,
            config.expanded_search_yaw_rad,
            config.expanded_search_yaw_step_rad, candidate_filter,
            search_progress);
        publishSearchEvent(
            label, "multiframe_expanded", search,
            (ros::WallTime::now() - search_phase_started).toSec(),
            search_progress_callbacks - callbacks_before_phase,
            searchWheelGuardDetails(search_progress_callbacks), publish_event);
        if (!search_guard_abort_reason.empty()) {
          finish_search_guard("aborted", search_guard_abort_reason);
          publishRecoveryRetry(label, ++recovery_cycle,
                               "search_guard_aborted:" +
                                   search_guard_abort_reason,
                               publish_event);
          holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
          continue;
        }
      }

      Pose2D anchor_prediction;
      std::string anchor_details;
      const bool anchor_prediction_valid = predictFromVerifiedAnchor(
          reference_frame.scan->header.stamp, reference_frame.map_laser,
          reference_frame.odom_laser, config, anchor_prediction,
          anchor_details, true);
      if (!search.accepted && anchor_prediction_valid) {
        publish_event("LOCAL_RELOCALIZATION_ANCHOR_START", label,
                      anchor_details);
        search_phase_started = ros::WallTime::now();
        callbacks_before_phase = search_progress_callbacks;
        SearchResult anchor_search = matcher_.searchAround(
            matcher_batch, anchor_prediction, anchor_prediction,
            reference_frame.map_laser, baseline, config.match,
            config.coarse_search_xy_m, config.coarse_search_xy_step_m,
            config.coarse_search_yaw_rad, config.coarse_search_yaw_step_rad,
            candidate_filter, search_progress);
        publishSearchEvent(
            label, "anchor_multiframe_coarse", anchor_search,
            (ros::WallTime::now() - search_phase_started).toSec(),
            search_progress_callbacks - callbacks_before_phase,
            searchWheelGuardDetails(search_progress_callbacks), publish_event);
        if (!search_guard_abort_reason.empty()) {
          finish_search_guard("aborted", search_guard_abort_reason);
          publishRecoveryRetry(label, ++recovery_cycle,
                               "search_guard_aborted:" +
                                   search_guard_abort_reason,
                               publish_event);
          holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
          continue;
        }
        if (!anchor_search.accepted) {
          search_phase_started = ros::WallTime::now();
          callbacks_before_phase = search_progress_callbacks;
          anchor_search = matcher_.searchAround(
              matcher_batch, anchor_prediction, anchor_prediction,
              reference_frame.map_laser, baseline, config.match,
              config.expanded_search_xy_m,
              config.expanded_search_xy_step_m,
              config.expanded_search_yaw_rad,
              config.expanded_search_yaw_step_rad, candidate_filter,
              search_progress);
          publishSearchEvent(
              label, "anchor_multiframe_expanded", anchor_search,
              (ros::WallTime::now() - search_phase_started).toSec(),
              search_progress_callbacks - callbacks_before_phase,
              searchWheelGuardDetails(search_progress_callbacks),
              publish_event);
          if (!search_guard_abort_reason.empty()) {
            finish_search_guard("aborted", search_guard_abort_reason);
            publishRecoveryRetry(label, ++recovery_cycle,
                                 "search_guard_aborted:" +
                                     search_guard_abort_reason,
                                 publish_event);
            holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
            continue;
          }
        }
        search = anchor_search;
        if (search.accepted) {
          candidate_source = "verified_odom_anchor_multiframe";
        }
      } else if (!anchor_prediction_valid) {
        publish_event("LOCAL_RELOCALIZATION_ANCHOR_REJECTED", label,
                      anchor_details);
      }
      if (!search.accepted) {
        finish_search_guard("no_candidate", search.reason);
        publishRecoveryRetry(
            label, ++recovery_cycle,
            "no_unique_multiframe_candidate:" + search.reason,
            publish_event);
        holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
        continue;
      }

      const Pose2D corrected_base =
          laserToBasePose(search.best_pose, base_to_laser);
      if (base_pose_filter && !base_pose_filter(corrected_base)) {
        finish_search_guard("candidate_rejected",
                            "candidate_base_footprint_blocked");
        publishRecoveryRetry(label, ++recovery_cycle,
                             "candidate_base_footprint_blocked",
                             publish_event);
        continue;
      }
      std::ostringstream candidate_details;
      candidate_details << "source=" << candidate_source
                        << ",frames=" << deep_batch.frames.size()
                        << ",dx_m=" << search.correction_x_m
                        << ",dy_m=" << search.correction_y_m
                        << ",dyaw_deg="
                        << search.correction_yaw_rad * 57.29577951308232
                        << "," << ScanMapMatcher::scoreDetails(
                                          search.best_score);
      publish_event("LOCAL_RELOCALIZATION_CANDIDATE", label,
                    candidate_details.str());

      ros::Time candidate_scan_barrier;
      const bool candidate_pose_prepared = publishPoseAndNomotionUpdates(
          corrected_base, config, publish_stop, publish_event, label,
          "candidate", search_wheel_guard_start_stamp_,
          reset_localization_reference,
          candidate_scan_barrier);
      finish_search_guard(
          candidate_scan_barrier.isZero()
              ? "candidate_not_published"
              : (candidate_pose_prepared ? "candidate_published"
                                         : "candidate_published_recheck"),
          candidate_scan_barrier.isZero()
              ? "pose_write_guard_rejected"
              : (candidate_pose_prepared ? "confirmed"
                                         : "nomotion_updates_incomplete"));
      if (!candidate_pose_prepared && candidate_scan_barrier.isZero()) {
        publishRecoveryRetry(label, ++recovery_cycle,
                             "candidate_not_published",
                             publish_event);
        holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
        continue;
      }
      if (!candidate_pose_prepared) {
        // /initialpose 已实际发布，但无运动更新没有完整执行。不能把这次写入
        // 当作“未发生”直接开始下一轮；仍须使用屏障后的新扫描严格验证，
        // 失败则进入同一可信锚点回滚链。
        publish_event(
            "LOCAL_RELOCALIZATION_CANDIDATE_RECHECK", label,
            "nomotion_updates_incomplete,pose_publish_barrier_s=" +
                std::to_string(candidate_scan_barrier.toSec()));
      }

      ObservedBatch verification_batch;
      const bool verification_collected = collectObservedBatch(
          label, "candidate_verification", config.verification_scan_count,
          candidate_scan_barrier, config, publish_stop,
          publish_event, verification_batch);
      if (verification_collected) {
        const BatchDecision verification = analyzeBatch(
            label, "candidate_verification", verification_batch, config,
            publish_event);
        if (verification.strict_good) {
          acceptObservedBatchAsAnchor(label, verification_batch,
                                      publish_event);
          reset_localization_reference();
          publish_event("LOCAL_RELOCALIZATION_END", label,
                        "candidate_verified_multiframe");
          return VerificationResult::kRelocalized;
        }
      }
      publish_event("LOCAL_RELOCALIZATION_CANDIDATE_REJECTED", label,
                    "post_initialpose_multiframe_verification_failed");

      // 候选失败后，AMCL 已经被改写。只有最近可信锚点与同一连续 odom epoch
      // 仍有效时才主动回滚；回滚也必须重新通过多帧检查，绝不把锚点当作免检真值。
      const ObservedFrame &rollback_reference =
          verification_batch.frames.empty()
              ? reference_frame
              : verification_batch.frames.back();
      Pose2D rollback_laser;
      std::string rollback_details;
      if (predictFromVerifiedAnchor(
              rollback_reference.scan->header.stamp,
              rollback_reference.map_laser,
              rollback_reference.odom_laser, config, rollback_laser,
              rollback_details, false)) {
        tf2::Transform rollback_base_to_laser;
        if (lookupBaseToLaser(*rollback_reference.scan,
                              rollback_base_to_laser, transform_error)) {
          const Pose2D rollback_base =
              laserToBasePose(rollback_laser, rollback_base_to_laser);
          ros::Time rollback_scan_barrier;
          if (!base_pose_filter || base_pose_filter(rollback_base)) {
            const ros::Time rollback_minimum_wheel_stamp =
                wheel_odom_ ? wheel_odom_->header.stamp : ros::Time(0);
            const bool rollback_pose_prepared =
                publishPoseAndNomotionUpdates(
                    rollback_base, config, publish_stop, publish_event, label,
                    "trusted_anchor_rollback",
                    rollback_minimum_wheel_stamp,
                    reset_localization_reference,
                    rollback_scan_barrier);
            if (!rollback_scan_barrier.isZero()) {
              publish_event(
                  "LOCAL_RELOCALIZATION_ROLLBACK", label,
                  rollback_details + ",nomotion_updates_complete=" +
                      (rollback_pose_prepared ? std::string("true")
                                              : std::string("false")));
              ObservedBatch rollback_batch;
              if (collectObservedBatch(
                      label, "rollback_verification",
                      config.verification_scan_count,
                      rollback_scan_barrier, config,
                      publish_stop, publish_event, rollback_batch)) {
                const BatchDecision rollback = analyzeBatch(
                    label, "rollback_verification", rollback_batch, config,
                    publish_event);
                if (rollback.strict_good) {
                  acceptObservedBatchAsAnchor(label, rollback_batch,
                                              publish_event);
                  reset_localization_reference();
                  publish_event("LOCAL_RELOCALIZATION_END", label,
                                "trusted_anchor_rollback_verified");
                  return VerificationResult::kRelocalized;
                }
              }
            }
          }
        }
      } else {
        publish_event("LOCAL_RELOCALIZATION_ROLLBACK", label,
                      "unavailable:" + rollback_details);
      }
      publishRecoveryRetry(label, ++recovery_cycle,
                           "candidate_and_rollback_not_verified",
                           publish_event);
      holdStoppedFor(config.recovery_retry_wait_s, publish_stop);
    }
    publish_event("LOCAL_RELOCALIZATION_END", label, "ros_shutdown");
    return VerificationResult::kUnsafe;
  }

private:
  struct StopState {
    ros::Time command_stamp;
    ros::WallTime command_wall;
    ros::WallTime stationary_since_wall;
    ros::Time stable_stamp;
    ros::WallTime stable_wall;
    Pose2D command_odom_pose;
    Pose2D stable_odom_pose;
    bool command_odom_valid = false;
  };

  struct ObservedFrame {
    sensor_msgs::LaserScan::ConstPtr scan;
    Pose2D map_laser;
    Pose2D odom_laser;
    MatchScore score;
  };

  struct ObservedBatch {
    std::vector<ObservedFrame> frames;
  };

  struct BatchDecision {
    MatchScore aggregate;
    bool scores_valid = false;
    bool all_scores_good = false;
    bool map_pose_stable = false;
    bool odom_stable = false;
    bool strict_good = false;
    bool stable_approximate = false;
    double maximum_map_translation_m =
        std::numeric_limits<double>::infinity();
    double maximum_map_yaw_rad =
        std::numeric_limits<double>::infinity();
    double maximum_odom_translation_m =
        std::numeric_limits<double>::infinity();
    double maximum_odom_yaw_rad =
        std::numeric_limits<double>::infinity();
  };

  static Pose2D wheelOdomPose(const nav_msgs::Odometry &odom) {
    return Pose2D(odom.pose.pose.position.x, odom.pose.pose.position.y,
                  tf2::getYaw(odom.pose.pose.orientation));
  }

  static void wheelSpeeds(const nav_msgs::Odometry &odom,
                          const RecoveryConfig &config, double &linear,
                          double &angular, double &left, double &right) {
    linear = odom.twist.twist.linear.x;
    angular = odom.twist.twist.angular.z;
    left = linear - angular * config.wheel_track_m * 0.5;
    right = linear + angular * config.wheel_track_m * 0.5;
  }

  bool wheelIsStationary(const RecoveryConfig &config) const {
    if (!wheel_odom_ || wheel_odom_->header.stamp.isZero() ||
        wheel_odom_received_wall_.isZero() ||
        (ros::WallTime::now() - wheel_odom_received_wall_).toSec() >
            config.wheel_odom_stale_timeout_s) {
      return false;
    }
    double linear = 0.0;
    double angular = 0.0;
    double left = 0.0;
    double right = 0.0;
    wheelSpeeds(*wheel_odom_, config, linear, angular, left, right);
    return std::isfinite(linear) && std::isfinite(angular) &&
           std::isfinite(left) && std::isfinite(right) &&
           std::fabs(linear) <= config.stationary_linear_speed_mps &&
           std::fabs(angular) <= config.stationary_angular_speed_rps &&
           std::fabs(left) <= config.stationary_wheel_speed_mps &&
           std::fabs(right) <= config.stationary_wheel_speed_mps;
  }

  bool wheelContinuityFromLastStop(const RecoveryConfig &config,
                                   double &translation_m,
                                   double &yaw_rad) const {
    translation_m = std::numeric_limits<double>::infinity();
    yaw_rad = std::numeric_limits<double>::infinity();
    if (!wheel_odom_ || !last_stop_stable_wheel_pose_valid_ ||
        last_stop_stable_wheel_epoch_ != wheel_odom_epoch_) {
      return false;
    }
    const Pose2D current = wheelOdomPose(*wheel_odom_);
    translation_m = std::hypot(
        current.x - last_stop_stable_wheel_pose_.x,
        current.y - last_stop_stable_wheel_pose_.y);
    yaw_rad = std::fabs(normalizeYaw(
        current.yaw - last_stop_stable_wheel_pose_.yaw));
    return std::isfinite(translation_m) && std::isfinite(yaw_rad) &&
           translation_m <= config.stationary_odom_motion_m &&
           yaw_rad <= config.stationary_odom_motion_yaw_rad;
  }

  void beginSearchWheelGuard(const RecoveryConfig &config) {
    search_wheel_guard_active_ = true;
    search_wheel_guard_started_wall_ = ros::WallTime::now();
    search_wheel_guard_start_stamp_ =
        wheel_odom_ ? wheel_odom_->header.stamp : ros::Time(0);
    search_wheel_guard_latest_stamp_ = search_wheel_guard_start_stamp_;
    search_wheel_guard_start_epoch_ = wheel_odom_epoch_;
    search_wheel_guard_sample_count_ = 0;
    search_wheel_guard_motion_observed_ = false;
    search_wheel_guard_continuity_lost_ = false;
    search_map_changed_during_search_ = false;
    search_wheel_guard_wheel_track_m_ = config.wheel_track_m;
    search_wheel_guard_linear_limit_mps_ =
        config.stationary_linear_speed_mps;
    search_wheel_guard_angular_limit_rps_ =
        config.stationary_angular_speed_rps;
    search_wheel_guard_wheel_limit_mps_ =
        config.stationary_wheel_speed_mps;
    search_wheel_guard_odom_translation_limit_m_ =
        config.stationary_odom_motion_m;
    search_wheel_guard_odom_yaw_limit_rad_ =
        config.stationary_odom_motion_yaw_rad;
    search_wheel_guard_max_abs_linear_mps_ = 0.0;
    search_wheel_guard_max_abs_angular_rps_ = 0.0;
    search_wheel_guard_max_abs_wheel_mps_ = 0.0;
  }

  void endSearchWheelGuard() { search_wheel_guard_active_ = false; }

  bool searchWheelGuardHealthy(const RecoveryConfig &config,
                               std::string &reason) const {
    reason.clear();
    if (!search_wheel_guard_active_) {
      return true;
    }
    if (search_wheel_guard_motion_observed_) {
      reason = "wheel_motion_during_search";
      return false;
    }
    if (search_map_changed_during_search_) {
      reason = "static_map_changed_during_search";
      return false;
    }
    if (search_wheel_guard_continuity_lost_ ||
        wheel_odom_epoch_ != search_wheel_guard_start_epoch_) {
      reason = "wheel_odom_continuity_lost_during_search";
      return false;
    }
    if (!wheel_odom_ || wheel_odom_->header.stamp.isZero() ||
        wheel_odom_received_wall_.isZero()) {
      reason = "wheel_odom_unavailable_during_search";
      return false;
    }
    if ((ros::WallTime::now() - wheel_odom_received_wall_).toSec() >
        config.wheel_odom_stale_timeout_s) {
      reason = "wheel_odom_callback_stale_during_search";
      return false;
    }
    if (!wheelIsStationary(config)) {
      reason = "wheel_motion_during_search";
      return false;
    }
    double translation_m = 0.0;
    double yaw_rad = 0.0;
    if (!wheelContinuityFromLastStop(config, translation_m, yaw_rad)) {
      reason = "wheel_odom_continuity_lost_during_search";
      return false;
    }
    return true;
  }

  std::string searchWheelGuardDetails(
      std::size_t progress_callbacks) const {
    const double callback_age_s =
        wheel_odom_received_wall_.isZero()
            ? -1.0
            : (ros::WallTime::now() - wheel_odom_received_wall_).toSec();
    const double duration_s = search_wheel_guard_started_wall_.isZero()
                                  ? 0.0
                                  : (ros::WallTime::now() -
                                     search_wheel_guard_started_wall_).toSec();
    std::ostringstream details;
    details << "search_duration_s=" << duration_s
            << ",progress_callbacks=" << progress_callbacks
            << ",wheel_samples_during_search="
            << search_wheel_guard_sample_count_
            << ",wheel_start_stamp_s="
            << search_wheel_guard_start_stamp_.toSec()
            << ",wheel_latest_stamp_s="
            << search_wheel_guard_latest_stamp_.toSec()
            << ",wheel_callback_age_s=" << callback_age_s
            << ",wheel_start_epoch=" << search_wheel_guard_start_epoch_
            << ",wheel_current_epoch=" << wheel_odom_epoch_
            << ",max_abs_linear_mps="
            << search_wheel_guard_max_abs_linear_mps_
            << ",max_abs_angular_rps="
            << search_wheel_guard_max_abs_angular_rps_
            << ",max_abs_wheel_mps="
            << search_wheel_guard_max_abs_wheel_mps_
            << ",motion_observed="
            << (search_wheel_guard_motion_observed_ ? "true" : "false")
            << ",continuity_lost="
            << (search_wheel_guard_continuity_lost_ ? "true" : "false")
            << ",static_map_changed="
            << (search_map_changed_during_search_ ? "true" : "false");
    return details.str();
  }

  bool waitForFreshStationaryWheelAfter(
      const ros::Time &minimum_stamp, const RecoveryConfig &config,
      const StopCallback &publish_stop, ros::Time &confirmed_stamp,
      std::string &reason, std::string &details) {
    confirmed_stamp = ros::Time(0);
    reason.clear();
    details.clear();
    const ros::WallTime deadline =
        ros::WallTime::now() +
        ros::WallDuration(std::max(0.10,
                                   config.wheel_odom_stale_timeout_s));
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publish_stop();
      ros::spinOnce();

      std::string search_reason;
      if (search_wheel_guard_active_ &&
          !searchWheelGuardHealthy(config, search_reason)) {
        reason = search_reason;
        details = searchWheelGuardDetails(0);
        return false;
      }
      if (!wheel_odom_ || wheel_odom_->header.stamp.isZero() ||
          wheel_odom_received_wall_.isZero() ||
          wheel_odom_->header.stamp <= minimum_stamp ||
          (ros::WallTime::now() - wheel_odom_received_wall_).toSec() >
              config.wheel_odom_stale_timeout_s) {
        rate.sleep();
        continue;
      }
      if (!wheelIsStationary(config)) {
        reason = "wheel_motion_before_pose_write";
        details = "minimum_wheel_stamp_s=" +
                  std::to_string(minimum_stamp.toSec()) +
                  ",latest_wheel_stamp_s=" +
                  std::to_string(wheel_odom_->header.stamp.toSec());
        return false;
      }
      double translation_m = 0.0;
      double yaw_rad = 0.0;
      if (!wheelContinuityFromLastStop(config, translation_m, yaw_rad)) {
        std::ostringstream stream;
        stream << "minimum_wheel_stamp_s=" << minimum_stamp.toSec()
               << ",latest_wheel_stamp_s="
               << wheel_odom_->header.stamp.toSec()
               << ",since_stop_translation_m=" << translation_m
               << ",since_stop_yaw_deg="
               << yaw_rad * 57.29577951308232
               << ",stable_epoch=" << last_stop_stable_wheel_epoch_
               << ",current_epoch=" << wheel_odom_epoch_;
        reason = "wheel_odom_continuity_lost_before_pose_write";
        details = stream.str();
        return false;
      }
      confirmed_stamp = wheel_odom_->header.stamp;
      std::ostringstream stream;
      stream << "minimum_wheel_stamp_s=" << minimum_stamp.toSec()
             << ",confirmed_wheel_stamp_s=" << confirmed_stamp.toSec()
             << ",wheel_callback_age_s="
             << (ros::WallTime::now() -
                 wheel_odom_received_wall_).toSec()
             << ",since_stop_translation_m=" << translation_m
             << ",since_stop_yaw_deg="
             << yaw_rad * 57.29577951308232;
      details = stream.str();
      return true;
    }

    const double callback_age_s =
        wheel_odom_received_wall_.isZero()
            ? -1.0
            : (ros::WallTime::now() - wheel_odom_received_wall_).toSec();
    std::ostringstream stream;
    stream << "minimum_wheel_stamp_s=" << minimum_stamp.toSec()
           << ",latest_wheel_stamp_s="
           << (wheel_odom_ ? wheel_odom_->header.stamp.toSec() : 0.0)
           << ",wheel_callback_age_s=" << callback_age_s;
    reason = "fresh_wheel_sample_before_pose_write_timeout";
    details = stream.str();
    return false;
  }

  bool waitForWheelStop(const std::string &label,
                        const RecoveryConfig &config,
                        const StopCallback &publish_stop,
                        const EventCallback &publish_event,
                        StopState &state) {
    state = StopState();
    last_stop_stable_wheel_pose_valid_ = false;
    state.command_wall = ros::WallTime::now();
    state.command_stamp = ros::Time::now();
    ros::Time odom_before_stop =
        wheel_odom_ ? wheel_odom_->header.stamp : ros::Time(0);
    if (wheel_odom_) {
      state.command_odom_pose = wheelOdomPose(*wheel_odom_);
      state.command_odom_valid = true;
    }
    publish_stop();
    publish_event(
        "STOP_CHECK_START", label,
        "zero_command_stamp_s=" + std::to_string(state.command_stamp.toSec()) +
            ",wheel_before_stop_stamp_s=" +
            std::to_string(odom_before_stop.toSec()));

    const ros::WallTime deadline =
        state.command_wall + ros::WallDuration(config.wheel_stop_timeout_s);
    ros::Time last_processed_stamp = odom_before_stop;
    ros::Time stationary_since_stamp;
    ros::WallTime stationary_since_wall;
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publish_stop();
      ros::spinOnce();
      if (!wheel_odom_ || wheel_odom_->header.stamp.isZero() ||
          wheel_odom_->header.stamp <= last_processed_stamp ||
          wheel_odom_received_wall_.isZero() ||
          (ros::WallTime::now() - wheel_odom_received_wall_).toSec() >
              config.wheel_odom_stale_timeout_s) {
        rate.sleep();
        continue;
      }
      last_processed_stamp = wheel_odom_->header.stamp;
      if (!state.command_odom_valid) {
        state.command_odom_pose = wheelOdomPose(*wheel_odom_);
        state.command_odom_valid = true;
      }
      if (!wheelIsStationary(config)) {
        stationary_since_stamp = ros::Time(0);
        stationary_since_wall = ros::WallTime();
        rate.sleep();
        continue;
      }
      if (stationary_since_stamp.isZero()) {
        stationary_since_stamp = wheel_odom_->header.stamp;
        stationary_since_wall = ros::WallTime::now();
      }
      const double stable_duration_s =
          (wheel_odom_->header.stamp - stationary_since_stamp).toSec();
      if (!std::isfinite(stable_duration_s) ||
          stable_duration_s < config.wheel_stable_hold_s) {
        rate.sleep();
        continue;
      }

      state.stationary_since_wall = stationary_since_wall;
      state.stable_stamp = wheel_odom_->header.stamp;
      state.stable_wall = ros::WallTime::now();
      state.stable_odom_pose = wheelOdomPose(*wheel_odom_);
      const double slide_m = state.command_odom_valid
                                 ? std::hypot(
                                       state.stable_odom_pose.x -
                                           state.command_odom_pose.x,
                                       state.stable_odom_pose.y -
                                           state.command_odom_pose.y)
                                 : std::numeric_limits<double>::infinity();
      double linear = 0.0;
      double angular = 0.0;
      double left = 0.0;
      double right = 0.0;
      wheelSpeeds(*wheel_odom_, config, linear, angular, left, right);
      std::ostringstream details;
      details << "stable_stamp_s=" << state.stable_stamp.toSec()
              << ",stable_hold_s=" << stable_duration_s
              << ",braking_time_s="
              << (state.stable_wall - state.command_wall).toSec()
              << ",slide_distance_m=" << slide_m
              << ",wheel_linear_mps=" << linear
              << ",wheel_angular_rps=" << angular
              << ",left_wheel_mps=" << left
              << ",right_wheel_mps=" << right
              << ",odom_epoch=" << wheel_odom_epoch_;
      publish_event("WHEEL_STOP_STABLE", label, details.str());
      last_stop_stable_stamp_ = state.stable_stamp;
      last_stop_stable_wheel_pose_ = state.stable_odom_pose;
      last_stop_stable_wheel_epoch_ = wheel_odom_epoch_;
      last_stop_stable_wheel_pose_valid_ = true;
      return true;
    }
    publish_event("WHEEL_STOP_TIMEOUT", label,
                  "timeout_s=" +
                      std::to_string(config.wheel_stop_timeout_s) +
                      ",wheel_odom_fresh=" +
                      (wheel_odom_received_wall_.isZero()
                           ? std::string("false")
                           : ((ros::WallTime::now() -
                               wheel_odom_received_wall_).toSec() <=
                                      config.wheel_odom_stale_timeout_s
                                  ? std::string("true")
                                  : std::string("false"))));
    return false;
  }

  bool waitForDeepHold(const StopState &state,
                       const RecoveryConfig &config,
                       const StopCallback &publish_stop) {
    const ros::WallTime target =
        state.stationary_since_wall +
        ros::WallDuration(config.relocalization_stop_hold_s);
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < target) {
      publish_stop();
      ros::spinOnce();
      if (!wheelIsStationary(config)) {
        return false;
      }
      rate.sleep();
    }
    return ros::ok() && wheelIsStationary(config);
  }

  bool collectObservedBatch(const std::string &label,
                            const std::string &phase, int required_count,
                            const ros::Time &minimum_stamp,
                            const RecoveryConfig &config,
                            const StopCallback &publish_stop,
                            const EventCallback &publish_event,
                            ObservedBatch &batch) {
    batch.frames.clear();
    const ros::WallTime deadline =
        ros::WallTime::now() +
        ros::WallDuration(config.verification_timeout_s);
    ros::Time last_stamp = minimum_stamp;
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline &&
           static_cast<int>(batch.frames.size()) < required_count) {
      publish_stop();
      ros::spinOnce();
      if (!wheelIsStationary(config)) {
        publish_event("STOP_CHECK_ABORTED", label,
                      "phase=" + phase + ",wheel_motion_or_stale_odom");
        batch.frames.clear();
        return false;
      }
      if (!scan_ || scan_->header.stamp.isZero() ||
          scan_->header.stamp <= last_stamp ||
          scan_->header.stamp <= last_stop_stable_stamp_ ||
          scan_received_wall_.isZero() ||
          (ros::WallTime::now() - scan_received_wall_).toSec() >
              config.scan_stale_timeout_s) {
        rate.sleep();
        continue;
      }
      const sensor_msgs::LaserScan::ConstPtr frame_scan = scan_;
      last_stamp = frame_scan->header.stamp;
      ObservedFrame frame;
      frame.scan = frame_scan;
      tf2::Transform ignored_base_to_laser;
      std::string transform_error;
      if (!lookupScanTransforms(*frame.scan, frame.map_laser,
                                ignored_base_to_laser, transform_error) ||
          !lookupOdomLaserPose(*frame.scan, frame.odom_laser,
                               transform_error)) {
        publish_event("SCAN_MAP_FRAME_REJECTED", label,
                      "phase=" + phase + ",scan_stamp_s=" +
                          std::to_string(frame.scan->header.stamp.toSec()) +
                          ",post_stop_new=true,reason=" + transform_error);
        rate.sleep();
        continue;
      }
      frame.score = matcher_.score(*frame.scan, frame.map_laser, config.match);
      batch.frames.push_back(frame);

      double linear = 0.0;
      double angular = 0.0;
      double left = 0.0;
      double right = 0.0;
      wheelSpeeds(*wheel_odom_, config, linear, angular, left, right);
      std::ostringstream details;
      details << "phase=" << phase
              << ",frame=" << batch.frames.size() << "/" << required_count
              << ",scan_stamp_s=" << frame.scan->header.stamp.toSec()
              << ",wheel_stable_stamp_s="
              << last_stop_stable_stamp_.toSec()
              << ",post_stop_new=true"
              << ",map_x=" << frame.map_laser.x
              << ",map_y=" << frame.map_laser.y
              << ",map_yaw_deg="
              << frame.map_laser.yaw * 57.29577951308232
              << ",odom_x=" << frame.odom_laser.x
              << ",odom_y=" << frame.odom_laser.y
              << ",odom_yaw_deg="
              << frame.odom_laser.yaw * 57.29577951308232
              << ",wheel_linear_mps=" << linear
              << ",wheel_angular_rps=" << angular
              << ",left_wheel_mps=" << left
              << ",right_wheel_mps=" << right << ","
              << ScanMapMatcher::scoreDetails(frame.score);
      publish_event("SCAN_MAP_SCORE", label, details.str());
      rate.sleep();
    }
    if (static_cast<int>(batch.frames.size()) != required_count) {
      publish_event("SCAN_MAP_BATCH_TIMEOUT", label,
                    "phase=" + phase + ",collected=" +
                        std::to_string(batch.frames.size()) + ",required=" +
                        std::to_string(required_count));
      batch.frames.clear();
      return false;
    }
    return true;
  }

  BatchDecision analyzeBatch(const std::string &label,
                             const std::string &phase,
                             const ObservedBatch &batch,
                             const RecoveryConfig &config,
                             const EventCallback &publish_event) const {
    BatchDecision decision;
    if (batch.frames.empty()) {
      return decision;
    }
    decision.scores_valid = true;
    decision.all_scores_good = true;
    bool all_approximately_good = true;
    double weighted_mean_sum = 0.0;
    double matched_beam_sum = 0.0;
    int total_beams = 0;
    decision.maximum_map_translation_m = 0.0;
    decision.maximum_map_yaw_rad = 0.0;
    decision.maximum_odom_translation_m = 0.0;
    decision.maximum_odom_yaw_rad = 0.0;
    for (std::size_t left_index = 0; left_index < batch.frames.size();
         ++left_index) {
      const ObservedFrame &frame = batch.frames[left_index];
      if (!frame.score.valid ||
          frame.score.valid_beams < config.match.minimum_valid_beams) {
        decision.scores_valid = false;
      } else {
        weighted_mean_sum += frame.score.mean_distance_m *
                             static_cast<double>(frame.score.valid_beams);
        matched_beam_sum += frame.score.match_fraction *
                            static_cast<double>(frame.score.valid_beams);
        total_beams += frame.score.valid_beams;
      }
      decision.all_scores_good =
          decision.all_scores_good &&
          matcher_.scoreIsGood(frame.score, config.match);
      all_approximately_good =
          all_approximately_good && frame.score.valid &&
          frame.score.mean_distance_m <=
              config.stable_approximate_mean_distance_m &&
          frame.score.match_fraction >=
              config.stable_approximate_match_fraction;
      for (std::size_t right_index = left_index + 1;
           right_index < batch.frames.size(); ++right_index) {
        const ObservedFrame &other = batch.frames[right_index];
        decision.maximum_map_translation_m = std::max(
            decision.maximum_map_translation_m,
            std::hypot(frame.map_laser.x - other.map_laser.x,
                       frame.map_laser.y - other.map_laser.y));
        decision.maximum_map_yaw_rad = std::max(
            decision.maximum_map_yaw_rad,
            std::fabs(normalizeYaw(frame.map_laser.yaw -
                                   other.map_laser.yaw)));
        decision.maximum_odom_translation_m = std::max(
            decision.maximum_odom_translation_m,
            std::hypot(frame.odom_laser.x - other.odom_laser.x,
                       frame.odom_laser.y - other.odom_laser.y));
        decision.maximum_odom_yaw_rad = std::max(
            decision.maximum_odom_yaw_rad,
            std::fabs(normalizeYaw(frame.odom_laser.yaw -
                                   other.odom_laser.yaw)));
      }
    }
    if (decision.scores_valid && total_beams > 0) {
      decision.aggregate.valid = true;
      decision.aggregate.valid_beams = total_beams;
      decision.aggregate.mean_distance_m =
          weighted_mean_sum / static_cast<double>(total_beams);
      decision.aggregate.match_fraction =
          matched_beam_sum / static_cast<double>(total_beams);
      decision.aggregate.objective =
          decision.aggregate.mean_distance_m +
          config.match.unmatched_penalty_m *
              (1.0 - decision.aggregate.match_fraction);
    }
    decision.map_pose_stable =
        decision.maximum_map_translation_m <= config.scan_pose_stability_m &&
        decision.maximum_map_yaw_rad <= config.scan_pose_stability_yaw_rad;
    decision.odom_stable =
        decision.maximum_odom_translation_m <=
            config.stationary_odom_motion_m &&
        decision.maximum_odom_yaw_rad <=
            config.stationary_odom_motion_yaw_rad;
    const bool wheel_stationary = wheelIsStationary(config);
    decision.strict_good =
        decision.scores_valid && decision.all_scores_good &&
        decision.map_pose_stable && decision.odom_stable &&
        wheel_stationary;
    decision.stable_approximate =
        config.stable_approximate_enabled && decision.scores_valid &&
        all_approximately_good && decision.map_pose_stable &&
        decision.odom_stable && wheel_stationary;

    std::ostringstream details;
    details << "phase=" << phase << ",frames=" << batch.frames.size()
            << ",strict_good="
            << (decision.strict_good ? "true" : "false")
            << ",stable_approximate="
            << (decision.stable_approximate ? "true" : "false")
            << ",stable_approximate_enabled="
            << (config.stable_approximate_enabled ? "true" : "false")
            << ",map_pose_stable="
            << (decision.map_pose_stable ? "true" : "false")
            << ",odom_stable="
            << (decision.odom_stable ? "true" : "false")
            << ",wheel_stationary="
            << (wheel_stationary ? "true" : "false")
            << ",map_pose_span_m="
            << decision.maximum_map_translation_m
            << ",map_pose_span_yaw_deg="
            << decision.maximum_map_yaw_rad * 57.29577951308232
            << ",odom_span_m=" << decision.maximum_odom_translation_m
            << ",odom_span_yaw_deg="
            << decision.maximum_odom_yaw_rad * 57.29577951308232 << ","
            << ScanMapMatcher::scoreDetails(decision.aggregate);
    publish_event("SCAN_MAP_BATCH", label, details.str());
    return decision;
  }

  bool buildMatcherBatch(const ObservedBatch &observed,
                         ScanBatch &matcher_batch) const {
    matcher_batch.clear();
    if (observed.frames.empty()) {
      return false;
    }
    const Pose2D &reference_odom = observed.frames.back().odom_laser;
    matcher_batch.reserve(observed.frames.size());
    for (const ObservedFrame &frame : observed.frames) {
      const Pose2D motion = relativePose(reference_odom, frame.odom_laser);
      if (!std::isfinite(motion.x) || !std::isfinite(motion.y) ||
          !std::isfinite(motion.yaw)) {
        matcher_batch.clear();
        return false;
      }
      matcher_batch.push_back(RelativeScan(frame.scan.get(), motion));
    }
    return true;
  }

  void acceptObservedBatchAsAnchor(
      const std::string &label, const ObservedBatch &batch,
      const EventCallback &publish_event) {
    if (batch.frames.empty()) {
      return;
    }
    const ObservedFrame &last = batch.frames.back();
    updateVerifiedAnchor(label, last.scan->header.stamp, last.map_laser,
                         last.odom_laser, publish_event);
  }

  bool publishPoseAndNomotionUpdates(
      const Pose2D &base_pose, const RecoveryConfig &config,
      const StopCallback &publish_stop,
      const EventCallback &publish_event, const std::string &label,
      const std::string &phase,
      const ros::Time &minimum_wheel_stamp,
      const ResetReferenceCallback &reset_localization_reference,
      ros::Time &pose_publish_barrier) {
    pose_publish_barrier = ros::Time(0);
    // 搜索或回滚决策可能耗时。不能只复用决策前的最后一帧轮速，也不能把
    // 计算阻塞造成的回调陈旧误判成硬件断流；先处理回调，并严格取得一帧
    // 晚于 minimum_wheel_stamp 的新鲜零轮速，再允许改写 AMCL。
    ros::Time confirmed_wheel_stamp;
    std::string wheel_guard_reason;
    std::string wheel_guard_details;
    if (!waitForFreshStationaryWheelAfter(
            minimum_wheel_stamp, config, publish_stop,
            confirmed_wheel_stamp, wheel_guard_reason,
            wheel_guard_details)) {
      publish_event("LOCAL_RELOCALIZATION_POSE_WRITE", label,
                    "phase=" + phase + ",published=false," +
                        wheel_guard_reason + "," + wheel_guard_details);
      return false;
    }
    const Pose2D current_wheel_pose = wheelOdomPose(*wheel_odom_);
    const double since_stop_translation_m = std::hypot(
        current_wheel_pose.x - last_stop_stable_wheel_pose_.x,
        current_wheel_pose.y - last_stop_stable_wheel_pose_.y);
    const double since_stop_yaw_rad = std::fabs(normalizeYaw(
        current_wheel_pose.yaw - last_stop_stable_wheel_pose_.yaw));
    if (!last_stop_stable_wheel_pose_valid_ ||
        last_stop_stable_wheel_epoch_ != wheel_odom_epoch_ ||
        !std::isfinite(since_stop_translation_m) ||
        !std::isfinite(since_stop_yaw_rad) ||
        since_stop_translation_m > config.stationary_odom_motion_m ||
        since_stop_yaw_rad > config.stationary_odom_motion_yaw_rad) {
      std::ostringstream details;
      details << "phase=" << phase
              << ",published=false"
              << ",wheel_odom_continuity_lost_before_pose_write"
              << ",stable_pose_valid="
              << (last_stop_stable_wheel_pose_valid_ ? "true" : "false")
              << ",stable_epoch=" << last_stop_stable_wheel_epoch_
              << ",current_epoch=" << wheel_odom_epoch_
              << ",since_stop_translation_m=" << since_stop_translation_m
              << ",since_stop_yaw_deg="
              << since_stop_yaw_rad * 57.29577951308232;
      publish_event("LOCAL_RELOCALIZATION_POSE_WRITE", label, details.str());
      return false;
    }
    if (initial_pose_pub_.getNumSubscribers() == 0) {
      publish_event("LOCAL_RELOCALIZATION_POSE_WRITE", label,
                    "phase=" + phase +
                        ",published=false,initialpose_has_no_subscriber");
      return false;
    }
    reset_localization_reference();
    pose_publish_barrier = publishInitialPose(base_pose, config);
    ros::WallDuration(0.10).sleep();
    for (int update = 0; update < config.nomotion_update_count; ++update) {
      std_srvs::Empty request;
      if (!nomotion_update_client_.call(request)) {
        publish_event("LOCAL_RELOCALIZATION_POSE_WRITE", label,
                      "phase=" + phase +
                          ",published=true,pose_publish_barrier_s=" +
                          std::to_string(pose_publish_barrier.toSec()) +
                          ",confirmed_wheel_stamp_s=" +
                          std::to_string(confirmed_wheel_stamp.toSec()) +
                          ",request_nomotion_update_failed");
        return false;
      }
      publish_stop();
      ros::spinOnce();
      std::string search_reason;
      double during_update_translation_m = 0.0;
      double during_update_yaw_rad = 0.0;
      if ((search_wheel_guard_active_ &&
           !searchWheelGuardHealthy(config, search_reason)) ||
          !wheelIsStationary(config) ||
          !wheelContinuityFromLastStop(config,
                                       during_update_translation_m,
                                       during_update_yaw_rad)) {
        publish_event(
            "LOCAL_RELOCALIZATION_POSE_WRITE", label,
            "phase=" + phase +
                ",published=true,pose_publish_barrier_s=" +
                std::to_string(pose_publish_barrier.toSec()) +
                ",confirmed_wheel_stamp_s=" +
                std::to_string(confirmed_wheel_stamp.toSec()) +
                ",wheel_motion_or_continuity_lost_during_nomotion_update" +
                (search_reason.empty()
                     ? std::string()
                     : ",reason=" + search_reason));
        return false;
      }
      ros::WallDuration(0.05).sleep();
    }
    publish_event("LOCAL_RELOCALIZATION_POSE_WRITE", label,
                   "phase=" + phase + ",published=true,nomotion_updates=" +
                      std::to_string(config.nomotion_update_count) +
                      ",pose_publish_barrier_s=" +
                      std::to_string(pose_publish_barrier.toSec()) +
                      ",confirmed_wheel_stamp_s=" +
                      std::to_string(confirmed_wheel_stamp.toSec()) + "," +
                      wheel_guard_details);
    return true;
  }

  static void publishRecoveryRetry(const std::string &label, int cycle,
                                   const std::string &reason,
                                   const EventCallback &publish_event) {
    publish_event("LOCAL_RELOCALIZATION_RECOVERY_RETRY", label,
                  "cycle=" + std::to_string(cycle) + ",reason=" + reason +
                      ",motion=zero");
  }

  static void holdStoppedFor(double duration_s,
                             const StopCallback &publish_stop) {
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(std::max(0.0, duration_s));
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publish_stop();
      ros::spinOnce();
      rate.sleep();
    }
  }

  static Pose2D relativePose(const Pose2D &from, const Pose2D &to) {
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double cosine = std::cos(from.yaw);
    const double sine = std::sin(from.yaw);
    return Pose2D(cosine * dx + sine * dy,
                  -sine * dx + cosine * dy,
                  normalizeYaw(to.yaw - from.yaw));
  }

  static Pose2D composePose(const Pose2D &left, const Pose2D &right) {
    const double cosine = std::cos(left.yaw);
    const double sine = std::sin(left.yaw);
    return Pose2D(left.x + cosine * right.x - sine * right.y,
                  left.y + sine * right.x + cosine * right.y,
                  normalizeYaw(left.yaw + right.yaw));
  }

  bool lookupOdomLaserPose(const sensor_msgs::LaserScan &scan,
                           Pose2D &odom_laser, std::string &error) {
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform("odom_combined", scan.header.frame_id,
                                     scan.header.stamp, ros::Duration(0.20));
      odom_laser = Pose2D(transform.transform.translation.x,
                          transform.transform.translation.y,
                          tf2::getYaw(transform.transform.rotation));
      if (!std::isfinite(odom_laser.x) || !std::isfinite(odom_laser.y) ||
          !std::isfinite(odom_laser.yaw)) {
        error = "odom_combined 到雷达的 TF 包含非有限数";
        return false;
      }
      error.clear();
      return true;
    } catch (const tf2::TransformException &exception) {
      error = exception.what();
      return false;
    }
  }

  void updateVerifiedAnchor(const std::string &label,
                            const ros::Time &stamp,
                            const Pose2D &map_laser,
                            const Pose2D &odom_laser,
                            const EventCallback &publish_event) {
    verified_anchor_valid_ = !stamp.isZero();
    verified_anchor_stamp_ = stamp;
    verified_anchor_map_laser_ = map_laser;
    verified_anchor_odom_laser_ = odom_laser;
    verified_anchor_wheel_epoch_ = wheel_odom_epoch_;
    std::ostringstream details;
    details << "map_x=" << map_laser.x << ",map_y=" << map_laser.y
            << ",map_yaw_deg=" << map_laser.yaw * 57.29577951308232
            << ",odom_x=" << odom_laser.x << ",odom_y=" << odom_laser.y
            << ",odom_yaw_deg=" << odom_laser.yaw * 57.29577951308232
            << ",odom_epoch=" << verified_anchor_wheel_epoch_;
    publish_event("LOCALIZATION_ANCHOR_UPDATED", label, details.str());
  }

  bool predictFromVerifiedAnchor(
      const ros::Time &stamp, const Pose2D &current_map_laser,
      const Pose2D &current_odom_laser, const RecoveryConfig &config,
      Pose2D &prediction, std::string &details,
      bool enforce_disagreement_envelope) const {
    if (!verified_anchor_valid_ || verified_anchor_stamp_.isZero()) {
      details = "verified_anchor_unavailable";
      return false;
    }
    if (!wheel_odom_ || wheel_odom_->header.stamp.isZero() ||
        verified_anchor_wheel_epoch_ != wheel_odom_epoch_) {
      details = "wheel_odom_epoch_changed,anchor_epoch=" +
                std::to_string(verified_anchor_wheel_epoch_) +
                ",current_epoch=" + std::to_string(wheel_odom_epoch_);
      return false;
    }
    if (stamp.isZero() || stamp < verified_anchor_stamp_) {
      details = "scan_stamp_precedes_verified_anchor";
      return false;
    }
    const double anchor_age_s = (stamp - verified_anchor_stamp_).toSec();
    if (!std::isfinite(anchor_age_s) ||
        anchor_age_s > config.anchor_max_age_s) {
      details = "verified_anchor_too_old,age_s=" +
                std::to_string(anchor_age_s) + ",limit_s=" +
                std::to_string(config.anchor_max_age_s);
      return false;
    }
    const Pose2D odom_motion =
        relativePose(verified_anchor_odom_laser_, current_odom_laser);
    prediction = composePose(verified_anchor_map_laser_, odom_motion);
    const double disagreement_m = std::hypot(
        prediction.x - current_map_laser.x,
        prediction.y - current_map_laser.y);
    const double disagreement_yaw_rad = std::fabs(
        normalizeYaw(prediction.yaw - current_map_laser.yaw));
    std::ostringstream stream;
    stream << "anchor_age_s=" << anchor_age_s
           << ",odom_motion_x_m=" << odom_motion.x
           << ",odom_motion_y_m=" << odom_motion.y
           << ",odom_motion_yaw_deg="
           << odom_motion.yaw * 57.29577951308232
           << ",predicted_map_x=" << prediction.x
           << ",predicted_map_y=" << prediction.y
           << ",predicted_map_yaw_deg="
           << prediction.yaw * 57.29577951308232
           << ",current_disagreement_m=" << disagreement_m
           << ",current_disagreement_yaw_deg="
           << disagreement_yaw_rad * 57.29577951308232;
    details = stream.str();
    if (!std::isfinite(disagreement_m) ||
        !std::isfinite(disagreement_yaw_rad)) {
      details += ",non_finite_disagreement";
      return false;
    }
    if (enforce_disagreement_envelope &&
        (disagreement_m > config.anchor_max_disagreement_m ||
         disagreement_yaw_rad > config.anchor_max_disagreement_yaw_rad)) {
      details += ",outside_anchor_safety_envelope";
      return false;
    }
    return true;
  }

  bool lookupScanTransforms(const sensor_msgs::LaserScan &scan,
                            Pose2D &map_laser, tf2::Transform &base_to_laser,
                            std::string &error) {
    try {
      const geometry_msgs::TransformStamped map_transform =
          tf_buffer_.lookupTransform("map", scan.header.frame_id,
                                     scan.header.stamp, ros::Duration(0.20));
      map_laser = Pose2D(map_transform.transform.translation.x,
                         map_transform.transform.translation.y,
                         tf2::getYaw(map_transform.transform.rotation));
      if (!std::isfinite(map_laser.x) || !std::isfinite(map_laser.y) ||
          !std::isfinite(map_laser.yaw)) {
        error = "map 到雷达的 TF 包含非有限数";
        return false;
      }
      return lookupBaseToLaser(scan, base_to_laser, error);
    } catch (const tf2::TransformException &exception) {
      error = exception.what();
      return false;
    }
  }

  bool lookupBaseToLaser(const sensor_msgs::LaserScan &scan,
                         tf2::Transform &base_to_laser,
                         std::string &error) {
    try {
      const geometry_msgs::TransformStamped base_transform =
          tf_buffer_.lookupTransform("base_footprint", scan.header.frame_id,
                                     scan.header.stamp, ros::Duration(0.20));
      tf2::fromMsg(base_transform.transform, base_to_laser);
      const tf2::Vector3 origin = base_to_laser.getOrigin();
      const double yaw = tf2::getYaw(base_to_laser.getRotation());
      if (!std::isfinite(origin.x()) || !std::isfinite(origin.y()) ||
          !std::isfinite(origin.z()) || !std::isfinite(yaw)) {
        error = "base_footprint 到雷达的 TF 包含非有限数";
        return false;
      }
      error.clear();
      return true;
    } catch (const tf2::TransformException &exception) {
      error = exception.what();
      return false;
    }
  }

  static Pose2D baseToLaserPose(const Pose2D &map_base,
                                const tf2::Transform &base_to_laser) {
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, map_base.yaw);
    const tf2::Transform map_to_base(
        orientation, tf2::Vector3(map_base.x, map_base.y, 0.0));
    const tf2::Transform map_to_laser = map_to_base * base_to_laser;
    return Pose2D(map_to_laser.getOrigin().x(),
                  map_to_laser.getOrigin().y(),
                  tf2::getYaw(map_to_laser.getRotation()));
  }

  static Pose2D laserToBasePose(const Pose2D &map_laser,
                                const tf2::Transform &base_to_laser) {
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, map_laser.yaw);
    const tf2::Transform map_to_laser(
        orientation, tf2::Vector3(map_laser.x, map_laser.y, 0.0));
    const tf2::Transform map_to_base = map_to_laser * base_to_laser.inverse();
    return Pose2D(map_to_base.getOrigin().x(), map_to_base.getOrigin().y(),
                  tf2::getYaw(map_to_base.getRotation()));
  }

  ros::Time publishInitialPose(const Pose2D &base_pose,
                               const RecoveryConfig &config) {
    geometry_msgs::PoseWithCovarianceStamped message;
    message.header.frame_id = "map";
    message.header.stamp = ros::Time::now();
    message.pose.pose.position.x = base_pose.x;
    message.pose.pose.position.y = base_pose.y;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, base_pose.yaw);
    message.pose.pose.orientation = tf2::toMsg(orientation);
    std::fill(message.pose.covariance.begin(), message.pose.covariance.end(),
              0.0);
    message.pose.covariance[0] =
        config.initial_covariance_xy_m * config.initial_covariance_xy_m;
    message.pose.covariance[7] = message.pose.covariance[0];
    message.pose.covariance[14] = 1e6;
    message.pose.covariance[21] = 1e6;
    message.pose.covariance[28] = 1e6;
    message.pose.covariance[35] =
        config.initial_covariance_yaw_rad * config.initial_covariance_yaw_rad;
    initial_pose_pub_.publish(message);
    return message.header.stamp;
  }

  static void publishSearchEvent(const std::string &label,
                                 const std::string &phase,
                                 const SearchResult &search,
                                 double search_duration_s,
                                 std::size_t progress_callbacks,
                                 const std::string &guard_details,
                                 const EventCallback &publish_event) {
    std::ostringstream details;
    details << "phase=" << phase
            << ",accepted=" << (search.accepted ? "true" : "false")
            << ",ambiguous=" << (search.ambiguous ? "true" : "false")
            << ",reason=" << search.reason << ",dx_m=" << search.correction_x_m
            << ",dy_m=" << search.correction_y_m
            << ",dyaw_deg=" << search.correction_yaw_rad * 57.29577951308232
            << ",search_phase_duration_s=" << search_duration_s
            << ",search_phase_progress_callbacks=" << progress_callbacks
            << ",best_" << ScanMapMatcher::scoreDetails(search.best_score)
            << "," << guard_details;
    publish_event("LOCAL_RELOCALIZATION_SEARCH", label, details.str());
  }

  tf2_ros::Buffer &tf_buffer_;
  ros::Publisher initial_pose_pub_;
  ros::ServiceClient nomotion_update_client_;
  nav_msgs::OccupancyGrid::ConstPtr map_;
  sensor_msgs::LaserScan::ConstPtr scan_;
  ros::WallTime scan_received_wall_;
  nav_msgs::Odometry::ConstPtr wheel_odom_;
  ros::WallTime wheel_odom_received_wall_;
  std::uint64_t wheel_odom_epoch_ = 0;
  ros::Time last_stop_stable_stamp_;
  bool last_stop_stable_wheel_pose_valid_ = false;
  std::uint64_t last_stop_stable_wheel_epoch_ = 0;
  Pose2D last_stop_stable_wheel_pose_;
  bool search_wheel_guard_active_ = false;
  bool search_wheel_guard_motion_observed_ = false;
  bool search_wheel_guard_continuity_lost_ = false;
  bool search_map_changed_during_search_ = false;
  ros::WallTime search_wheel_guard_started_wall_;
  ros::Time search_wheel_guard_start_stamp_;
  ros::Time search_wheel_guard_latest_stamp_;
  std::uint64_t search_wheel_guard_start_epoch_ = 0;
  std::size_t search_wheel_guard_sample_count_ = 0;
  double search_wheel_guard_wheel_track_m_ = 0.216;
  double search_wheel_guard_linear_limit_mps_ = 0.01;
  double search_wheel_guard_angular_limit_rps_ = 0.03;
  double search_wheel_guard_wheel_limit_mps_ = 0.015;
  double search_wheel_guard_odom_translation_limit_m_ = 0.008;
  double search_wheel_guard_odom_yaw_limit_rad_ = 0.017453292519943295;
  double search_wheel_guard_max_abs_linear_mps_ = 0.0;
  double search_wheel_guard_max_abs_angular_rps_ = 0.0;
  double search_wheel_guard_max_abs_wheel_mps_ = 0.0;
  bool matcher_ready_ = false;
  bool verified_anchor_valid_ = false;
  std::uint64_t verified_anchor_wheel_epoch_ = 0;
  ros::Time verified_anchor_stamp_;
  Pose2D verified_anchor_map_laser_;
  Pose2D verified_anchor_odom_laser_;
  ScanMapMatcher matcher_;
};

} // namespace restaurant_localization

#endif // RESTAURANT_3D_CLEAN_LOCALIZATION_RECOVERY_HPP_
