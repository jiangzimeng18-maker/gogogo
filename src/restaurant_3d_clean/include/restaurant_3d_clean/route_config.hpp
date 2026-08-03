#ifndef RESTAURANT_3D_CLEAN_ROUTE_CONFIG_HPP_
#define RESTAURANT_3D_CLEAN_ROUTE_CONFIG_HPP_

#include <ros/node_handle.h>
#include <XmlRpcValue.h>

#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace restaurant_route_config {

struct ReferencePoint {
  double x;
  double y;
};

using ReferencePoints = std::map<std::string, ReferencePoint>;

struct ActionArrivalConfig {
  double settle_s;
  int localization_refresh_count;
  double localization_refresh_timeout_s;
  int same_point_retries;
};

struct MotionRecoveryConfig {
  int same_goal_retries;
  int backtrack_cycles;
  int max_backtrack_points;
  double backoff_distance_m;
  double backoff_speed_mps;
  double refresh_timeout_s;
};

struct NormalNavigationConfig {
  double goal_timeout_s;
  double action_max_linear_speed_mps;
  double action_max_reverse_speed_mps;
  double action_max_angular_speed_rps;
  double approach_slowdown_distance_m;
  double approach_max_linear_speed_mps;
  double approach_max_reverse_speed_mps;
  double approach_max_angular_speed_rps;
};

struct PrecisionRotationConfig {
  double proportional_gain;
  double min_angular_speed_rps;
  double max_angular_speed_rps;
  double max_angular_accel_rps2;
  double tolerance_rad;
  double settle_s;
  double timeout_s;
};

struct PrecisionTranslationConfig {
  double proportional_gain;
  double min_linear_speed_mps;
  double max_linear_speed_mps;
  double max_linear_accel_mps2;
  double heading_gain;
  double max_heading_correction_rps;
  double heading_abort_rad;
  double lateral_abort_m;
  double completion_tolerance_m;
  double timeout_scale;
  double timeout_margin_s;
};

struct PrecisionSafetyConfig {
  double scan_stale_timeout_s;
  double odom_stale_timeout_s;
  double odom_jump_threshold_m;
  double odom_yaw_jump_threshold_rad;
  double static_path_step_m;
  double forward_lookahead_time_s;
  double forward_lookahead_min_m;
  double extra_clearance_m;
  double scan_range_m;
  int minimum_valid_scan_points;
};

struct PrecisionApproachConfig {
  double control_frequency_hz;
  PrecisionRotationConfig rotation;
  PrecisionTranslationConfig translation;
  PrecisionSafetyConfig safety;
};

struct MotionControlConfig {
  std::string default_mode;
  ActionArrivalConfig action_arrival;
  MotionRecoveryConfig recovery;
  NormalNavigationConfig normal_navigation;
  PrecisionApproachConfig precision_approach;

  bool recognizesMode(const std::string& mode) const {
    return mode == "normal_navigation" || mode == "precision_approach";
  }
};

inline bool xmlRpcNumber(const XmlRpc::XmlRpcValue& value, double& result) {
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    result = static_cast<int>(value);
    return true;
  }
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    result = static_cast<double>(value);
    return true;
  }
  return false;
}

inline bool exactStructMembers(
    const XmlRpc::XmlRpcValue& configured,
    const std::vector<std::string>& expected,
    const std::string& path,
    std::string& error) {
  if (configured.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    error = path + " 必须是字典";
    return false;
  }
  if (configured.size() != static_cast<int>(expected.size())) {
    error = path + " 的字段数量不正确";
    return false;
  }
  for (const std::string& name : expected) {
    if (!configured.hasMember(name)) {
      error = path + " 缺少 " + name;
      return false;
    }
  }
  error.clear();
  return true;
}

inline bool finiteNonnegative(
    const XmlRpc::XmlRpcValue& value,
    const std::string& path,
    double& result,
    std::string& error) {
  if (!xmlRpcNumber(value, result) || !std::isfinite(result) ||
      result < 0.0) {
    error = path + " 必须是非负有限数";
    return false;
  }
  error.clear();
  return true;
}

inline bool finitePositive(
    const XmlRpc::XmlRpcValue& value,
    const std::string& path,
    double& result,
    std::string& error) {
  if (!xmlRpcNumber(value, result) || !std::isfinite(result) ||
      result <= 0.0) {
    error = path + " 必须是正有限数";
    return false;
  }
  error.clear();
  return true;
}

inline bool integerNonnegative(
    const XmlRpc::XmlRpcValue& value,
    const std::string& path,
    int& result,
    std::string& error) {
  if (value.getType() != XmlRpc::XmlRpcValue::TypeInt) {
    error = path + " 必须是整数";
    return false;
  }
  result = static_cast<int>(value);
  if (result < 0) {
    error = path + " 不能小于 0";
    return false;
  }
  error.clear();
  return true;
}

inline bool integerPositive(
    const XmlRpc::XmlRpcValue& value,
    const std::string& path,
    int& result,
    std::string& error) {
  if (!integerNonnegative(value, path, result, error)) {
    return false;
  }
  if (result == 0) {
    error = path + " 必须大于 0";
    return false;
  }
  error.clear();
  return true;
}

inline bool stringEquals(
    const XmlRpc::XmlRpcValue& value,
    const std::string& expected,
    const std::string& path,
    std::string& error) {
  if (value.getType() != XmlRpc::XmlRpcValue::TypeString ||
      static_cast<std::string>(value) != expected) {
    error = path + " 必须是 " + expected;
    return false;
  }
  error.clear();
  return true;
}

inline bool loadMotionControlConfig(
    const ros::NodeHandle& private_node,
    MotionControlConfig& result,
    std::string& error) {
  XmlRpc::XmlRpcValue root;
  if (!private_node.getParam("motion_control", root)) {
    error = "缺少必需参数 ~motion_control";
    return false;
  }
  if (!exactStructMembers(
          root, {"default_mode", "common", "modes"},
          "~motion_control", error)) {
    return false;
  }
  if (root["default_mode"].getType() !=
      XmlRpc::XmlRpcValue::TypeString) {
    error = "~motion_control/default_mode 必须是文本";
    return false;
  }
  result.default_mode = static_cast<std::string>(root["default_mode"]);
  if (!result.recognizesMode(result.default_mode)) {
    error = "~motion_control/default_mode 不受支持：" + result.default_mode;
    return false;
  }

  XmlRpc::XmlRpcValue common = root["common"];
  if (!exactStructMembers(
          common, {"action_arrival", "failure_recovery"},
          "~motion_control/common", error)) {
    return false;
  }
  XmlRpc::XmlRpcValue action = common["action_arrival"];
  if (!exactStructMembers(
          action,
          {"settle_s", "localization_refresh_count",
           "localization_refresh_timeout_s", "same_point_retries"},
          "~motion_control/common/action_arrival", error) ||
      !finiteNonnegative(
          action["settle_s"],
          "~motion_control/common/action_arrival/settle_s",
          result.action_arrival.settle_s, error) ||
      !integerNonnegative(
          action["localization_refresh_count"],
          "~motion_control/common/action_arrival/localization_refresh_count",
          result.action_arrival.localization_refresh_count, error) ||
      !finiteNonnegative(
          action["localization_refresh_timeout_s"],
          "~motion_control/common/action_arrival/localization_refresh_timeout_s",
          result.action_arrival.localization_refresh_timeout_s, error) ||
      !integerNonnegative(
          action["same_point_retries"],
          "~motion_control/common/action_arrival/same_point_retries",
          result.action_arrival.same_point_retries, error)) {
    return false;
  }

  XmlRpc::XmlRpcValue recovery = common["failure_recovery"];
  if (!exactStructMembers(
          recovery,
          {"same_goal_retries", "backtrack_cycles", "max_backtrack_points",
           "backoff_distance_m", "backoff_speed_mps", "refresh_timeout_s"},
          "~motion_control/common/failure_recovery", error) ||
      !integerNonnegative(
          recovery["same_goal_retries"],
          "~motion_control/common/failure_recovery/same_goal_retries",
          result.recovery.same_goal_retries, error) ||
      !integerNonnegative(
          recovery["backtrack_cycles"],
          "~motion_control/common/failure_recovery/backtrack_cycles",
          result.recovery.backtrack_cycles, error) ||
      !integerNonnegative(
          recovery["max_backtrack_points"],
          "~motion_control/common/failure_recovery/max_backtrack_points",
          result.recovery.max_backtrack_points, error) ||
      !finiteNonnegative(
          recovery["backoff_distance_m"],
          "~motion_control/common/failure_recovery/backoff_distance_m",
          result.recovery.backoff_distance_m, error) ||
      !finiteNonnegative(
          recovery["backoff_speed_mps"],
          "~motion_control/common/failure_recovery/backoff_speed_mps",
          result.recovery.backoff_speed_mps, error) ||
      !finiteNonnegative(
          recovery["refresh_timeout_s"],
          "~motion_control/common/failure_recovery/refresh_timeout_s",
          result.recovery.refresh_timeout_s, error)) {
    return false;
  }

  XmlRpc::XmlRpcValue modes = root["modes"];
  if (!exactStructMembers(
          modes, {"normal_navigation", "precision_approach"},
          "~motion_control/modes", error)) {
    return false;
  }
  XmlRpc::XmlRpcValue normal = modes["normal_navigation"];
  if (!exactStructMembers(
          normal,
          {"executor", "goal_timeout_s", "action_limits",
           "approach_limits"},
          "~motion_control/modes/normal_navigation", error) ||
      !stringEquals(
          normal["executor"], "move_base",
          "~motion_control/modes/normal_navigation/executor", error)) {
    return false;
  }
  if (!finitePositive(
          normal["goal_timeout_s"],
          "~motion_control/modes/normal_navigation/goal_timeout_s",
          result.normal_navigation.goal_timeout_s, error) ||
      result.normal_navigation.goal_timeout_s < 1.0 ||
      result.normal_navigation.goal_timeout_s > 120.0) {
    if (error.empty()) {
      error = "~motion_control/modes/normal_navigation/goal_timeout_s 必须位于 [1,120]";
    }
    return false;
  }
  XmlRpc::XmlRpcValue action_limits = normal["action_limits"];
  if (!exactStructMembers(
          action_limits,
          {"max_linear_speed_mps", "max_reverse_speed_mps",
           "max_angular_speed_rps"},
          "~motion_control/modes/normal_navigation/action_limits", error) ||
      !finiteNonnegative(
          action_limits["max_linear_speed_mps"],
          "~motion_control/modes/normal_navigation/action_limits/"
          "max_linear_speed_mps",
          result.normal_navigation.action_max_linear_speed_mps, error) ||
      !finiteNonnegative(
          action_limits["max_reverse_speed_mps"],
          "~motion_control/modes/normal_navigation/action_limits/"
          "max_reverse_speed_mps",
          result.normal_navigation.action_max_reverse_speed_mps, error) ||
      !finiteNonnegative(
          action_limits["max_angular_speed_rps"],
          "~motion_control/modes/normal_navigation/action_limits/"
          "max_angular_speed_rps",
          result.normal_navigation.action_max_angular_speed_rps, error)) {
    return false;
  }
  XmlRpc::XmlRpcValue approach_limits = normal["approach_limits"];
  if (!exactStructMembers(
          approach_limits,
          {"slowdown_distance_m", "max_linear_speed_mps",
           "max_reverse_speed_mps", "max_angular_speed_rps"},
          "~motion_control/modes/normal_navigation/approach_limits", error) ||
      !finitePositive(
          approach_limits["slowdown_distance_m"],
          "~motion_control/modes/normal_navigation/approach_limits/"
          "slowdown_distance_m",
          result.normal_navigation.approach_slowdown_distance_m, error) ||
      !finitePositive(
          approach_limits["max_linear_speed_mps"],
          "~motion_control/modes/normal_navigation/approach_limits/"
          "max_linear_speed_mps",
          result.normal_navigation.approach_max_linear_speed_mps, error) ||
      !finitePositive(
          approach_limits["max_reverse_speed_mps"],
          "~motion_control/modes/normal_navigation/approach_limits/"
          "max_reverse_speed_mps",
          result.normal_navigation.approach_max_reverse_speed_mps, error) ||
      !finitePositive(
          approach_limits["max_angular_speed_rps"],
          "~motion_control/modes/normal_navigation/approach_limits/"
          "max_angular_speed_rps",
          result.normal_navigation.approach_max_angular_speed_rps, error)) {
    return false;
  }
  if (result.normal_navigation.approach_slowdown_distance_m > 1.0 ||
      result.normal_navigation.approach_max_linear_speed_mps > 0.25 ||
      result.normal_navigation.approach_max_reverse_speed_mps > 0.12 ||
      result.normal_navigation.approach_max_angular_speed_rps > 0.60) {
    error = "~motion_control/modes/normal_navigation/approach_limits 超出"
            "安全范围（距离<=1m，线速<=0.25m/s，倒车<=0.12m/s，角速<=0.60rad/s）";
    return false;
  }

  XmlRpc::XmlRpcValue precision = modes["precision_approach"];
  if (!exactStructMembers(
          precision,
          {"executor", "control_frequency_hz", "rotation", "translation",
           "safety"},
          "~motion_control/modes/precision_approach", error) ||
      !stringEquals(
          precision["executor"], "rotate_straight_rotate",
          "~motion_control/modes/precision_approach/executor", error) ||
      !finitePositive(
          precision["control_frequency_hz"],
          "~motion_control/modes/precision_approach/control_frequency_hz",
          result.precision_approach.control_frequency_hz, error)) {
    return false;
  }

  XmlRpc::XmlRpcValue rotation = precision["rotation"];
  double rotation_tolerance_deg = 0.0;
  if (!exactStructMembers(
          rotation,
          {"proportional_gain", "min_angular_speed_rps",
           "max_angular_speed_rps", "max_angular_accel_rps2",
           "tolerance_deg", "settle_s", "timeout_s"},
          "~motion_control/modes/precision_approach/rotation", error) ||
      !finiteNonnegative(
          rotation["proportional_gain"],
          "~motion_control/modes/precision_approach/rotation/"
          "proportional_gain",
          result.precision_approach.rotation.proportional_gain, error) ||
      !finiteNonnegative(
          rotation["min_angular_speed_rps"],
          "~motion_control/modes/precision_approach/rotation/"
          "min_angular_speed_rps",
          result.precision_approach.rotation.min_angular_speed_rps, error) ||
      !finiteNonnegative(
          rotation["max_angular_speed_rps"],
          "~motion_control/modes/precision_approach/rotation/"
          "max_angular_speed_rps",
          result.precision_approach.rotation.max_angular_speed_rps, error) ||
      !finiteNonnegative(
          rotation["max_angular_accel_rps2"],
          "~motion_control/modes/precision_approach/rotation/"
          "max_angular_accel_rps2",
          result.precision_approach.rotation.max_angular_accel_rps2, error) ||
      !finiteNonnegative(
          rotation["tolerance_deg"],
          "~motion_control/modes/precision_approach/rotation/tolerance_deg",
          rotation_tolerance_deg, error) ||
      !finiteNonnegative(
          rotation["settle_s"],
          "~motion_control/modes/precision_approach/rotation/settle_s",
          result.precision_approach.rotation.settle_s, error) ||
      !finiteNonnegative(
          rotation["timeout_s"],
          "~motion_control/modes/precision_approach/rotation/timeout_s",
          result.precision_approach.rotation.timeout_s, error)) {
    return false;
  }
  if (result.precision_approach.rotation.min_angular_speed_rps >
      result.precision_approach.rotation.max_angular_speed_rps) {
    error = "~motion_control/modes/precision_approach/rotation 的最小角速度"
            "不能大于最大角速度";
    return false;
  }
  result.precision_approach.rotation.tolerance_rad =
      rotation_tolerance_deg * 0.017453292519943295;

  XmlRpc::XmlRpcValue translation = precision["translation"];
  double heading_abort_deg = 0.0;
  if (!exactStructMembers(
          translation,
          {"proportional_gain", "min_linear_speed_mps",
           "max_linear_speed_mps", "max_linear_accel_mps2", "heading_gain",
           "max_heading_correction_rps", "heading_abort_deg",
           "lateral_abort_m", "completion_tolerance_m", "timeout_scale",
           "timeout_margin_s"},
          "~motion_control/modes/precision_approach/translation", error) ||
      !finiteNonnegative(
          translation["proportional_gain"],
          "~motion_control/modes/precision_approach/translation/"
          "proportional_gain",
          result.precision_approach.translation.proportional_gain, error) ||
      !finiteNonnegative(
          translation["min_linear_speed_mps"],
          "~motion_control/modes/precision_approach/translation/"
          "min_linear_speed_mps",
          result.precision_approach.translation.min_linear_speed_mps, error) ||
      !finitePositive(
          translation["max_linear_speed_mps"],
          "~motion_control/modes/precision_approach/translation/"
          "max_linear_speed_mps",
          result.precision_approach.translation.max_linear_speed_mps, error) ||
      !finiteNonnegative(
          translation["max_linear_accel_mps2"],
          "~motion_control/modes/precision_approach/translation/"
          "max_linear_accel_mps2",
          result.precision_approach.translation.max_linear_accel_mps2, error) ||
      !finiteNonnegative(
          translation["heading_gain"],
          "~motion_control/modes/precision_approach/translation/heading_gain",
          result.precision_approach.translation.heading_gain, error) ||
      !finiteNonnegative(
          translation["max_heading_correction_rps"],
          "~motion_control/modes/precision_approach/translation/"
          "max_heading_correction_rps",
          result.precision_approach.translation.max_heading_correction_rps,
          error) ||
      !finiteNonnegative(
          translation["heading_abort_deg"],
          "~motion_control/modes/precision_approach/translation/"
          "heading_abort_deg",
          heading_abort_deg, error) ||
      !finiteNonnegative(
          translation["lateral_abort_m"],
          "~motion_control/modes/precision_approach/translation/"
          "lateral_abort_m",
          result.precision_approach.translation.lateral_abort_m, error) ||
      !finiteNonnegative(
          translation["completion_tolerance_m"],
          "~motion_control/modes/precision_approach/translation/"
          "completion_tolerance_m",
          result.precision_approach.translation.completion_tolerance_m,
          error) ||
      !finiteNonnegative(
          translation["timeout_scale"],
          "~motion_control/modes/precision_approach/translation/"
          "timeout_scale",
          result.precision_approach.translation.timeout_scale, error) ||
      !finiteNonnegative(
          translation["timeout_margin_s"],
          "~motion_control/modes/precision_approach/translation/"
          "timeout_margin_s",
          result.precision_approach.translation.timeout_margin_s, error)) {
    return false;
  }
  if (result.precision_approach.translation.min_linear_speed_mps >
      result.precision_approach.translation.max_linear_speed_mps) {
    error = "~motion_control/modes/precision_approach/translation 的最小线速度"
            "不能大于最大线速度";
    return false;
  }
  result.precision_approach.translation.heading_abort_rad =
      heading_abort_deg * 0.017453292519943295;

  XmlRpc::XmlRpcValue safety = precision["safety"];
  double odom_yaw_jump_threshold_deg = 0.0;
  if (!exactStructMembers(
          safety,
          {"scan_stale_timeout_s", "odom_stale_timeout_s",
           "odom_jump_threshold_m", "odom_yaw_jump_threshold_deg",
           "static_path_step_m", "forward_lookahead_time_s",
           "forward_lookahead_min_m", "extra_clearance_m", "scan_range_m",
           "minimum_valid_scan_points"},
          "~motion_control/modes/precision_approach/safety", error) ||
      !finiteNonnegative(
          safety["scan_stale_timeout_s"],
          "~motion_control/modes/precision_approach/safety/"
          "scan_stale_timeout_s",
          result.precision_approach.safety.scan_stale_timeout_s, error) ||
      !finiteNonnegative(
          safety["odom_stale_timeout_s"],
          "~motion_control/modes/precision_approach/safety/"
          "odom_stale_timeout_s",
          result.precision_approach.safety.odom_stale_timeout_s, error) ||
      !finiteNonnegative(
          safety["odom_jump_threshold_m"],
          "~motion_control/modes/precision_approach/safety/"
          "odom_jump_threshold_m",
          result.precision_approach.safety.odom_jump_threshold_m, error) ||
      !finiteNonnegative(
          safety["odom_yaw_jump_threshold_deg"],
          "~motion_control/modes/precision_approach/safety/"
          "odom_yaw_jump_threshold_deg",
          odom_yaw_jump_threshold_deg, error) ||
      !finitePositive(
          safety["static_path_step_m"],
          "~motion_control/modes/precision_approach/safety/"
          "static_path_step_m",
          result.precision_approach.safety.static_path_step_m, error) ||
      !finiteNonnegative(
          safety["forward_lookahead_time_s"],
          "~motion_control/modes/precision_approach/safety/"
          "forward_lookahead_time_s",
          result.precision_approach.safety.forward_lookahead_time_s, error) ||
      !finiteNonnegative(
          safety["forward_lookahead_min_m"],
          "~motion_control/modes/precision_approach/safety/"
          "forward_lookahead_min_m",
          result.precision_approach.safety.forward_lookahead_min_m, error) ||
      !finiteNonnegative(
          safety["extra_clearance_m"],
          "~motion_control/modes/precision_approach/safety/"
          "extra_clearance_m",
          result.precision_approach.safety.extra_clearance_m, error) ||
      !finitePositive(
          safety["scan_range_m"],
          "~motion_control/modes/precision_approach/safety/scan_range_m",
          result.precision_approach.safety.scan_range_m, error) ||
      !integerPositive(
          safety["minimum_valid_scan_points"],
          "~motion_control/modes/precision_approach/safety/"
          "minimum_valid_scan_points",
          result.precision_approach.safety.minimum_valid_scan_points, error)) {
    return false;
  }
  result.precision_approach.safety.odom_yaw_jump_threshold_rad =
      odom_yaw_jump_threshold_deg * 0.017453292519943295;
  error.clear();
  return true;
}

inline bool loadReferencePoints(const ros::NodeHandle& private_node,
                                double field_size_x,
                                double field_size_y,
                                ReferencePoints& result,
                                std::string& error) {
  XmlRpc::XmlRpcValue configured;
  result.clear();
  if (!private_node.getParam("reference_points", configured)) {
    error = "缺少必需参数 ~reference_points";
    return false;
  }
  if (configured.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    error = "~reference_points 必须是字典";
    return false;
  }

  const std::vector<std::string> names = {"cup1", "cup2", "trash1", "trash2", "bin"};
  if (configured.size() != static_cast<int>(names.size())) {
    error = "~reference_points 必须且只能包含 cup1、cup2、trash1、trash2、bin";
    return false;
  }
  for (const std::string& name : names) {
    if (!configured.hasMember(name)) {
      error = "~reference_points 缺少 " + name;
      return false;
    }
    XmlRpc::XmlRpcValue entry = configured[name];
    double x = 0.0;
    double y = 0.0;
    if (entry.getType() != XmlRpc::XmlRpcValue::TypeStruct || entry.size() != 2 ||
        !entry.hasMember("x") || !entry.hasMember("y") ||
        !xmlRpcNumber(entry["x"], x) || !xmlRpcNumber(entry["y"], y) ||
        !std::isfinite(x) || !std::isfinite(y) ||
        x < 0.0 || x > field_size_x || y < 0.0 || y > field_size_y) {
      error = "~reference_points/" + name + " 只允许有效 field 坐标 x、y";
      return false;
    }
    result[name] = ReferencePoint{x, y};
  }
  error.clear();
  return true;
}

inline int recognizedRouteMemberCount(const XmlRpc::XmlRpcValue& entry) {
  const std::vector<std::string> names = {
      "x", "y", "ref", "dx", "dy", "yaw_deg", "label", "do", "task_ref",
      "pause_s", "position_tolerance_m", "yaw_tolerance_deg", "timeout_s",
      "motion_mode", "action", "yaw"};
  int count = 0;
  for (const std::string& name : names) {
    count += entry.hasMember(name) ? 1 : 0;
  }
  return count;
}

inline bool resolveRoutePointPosition(XmlRpc::XmlRpcValue& entry,
                                      const ReferencePoints& references,
                                      int index,
                                      double& x,
                                      double& y,
                                      std::string& error,
                                      std::string* reference_name_output = nullptr) {
  const bool has_x = entry.hasMember("x");
  const bool has_y = entry.hasMember("y");
  const bool uses_relative =
      entry.hasMember("ref") || entry.hasMember("dx") || entry.hasMember("dy");
  std::ostringstream message;

  if (uses_relative) {
    if (has_x || has_y) {
      message << "route_points[" << index
              << "] 不能同时写 x/y 和 ref/dx/dy";
      error = message.str();
      return false;
    }
    if (!entry.hasMember("ref") ||
        entry["ref"].getType() != XmlRpc::XmlRpcValue::TypeString) {
      message << "route_points[" << index
              << "] 使用相对坐标时必须填写文本 ref";
      error = message.str();
      return false;
    }
    const std::string reference_name = static_cast<std::string>(entry["ref"]);
    const auto reference = references.find(reference_name);
    if (reference == references.end()) {
      message << "route_points[" << index << "] 引用了不存在的基准点："
              << reference_name;
      error = message.str();
      return false;
    }
    double dx = 0.0;
    double dy = 0.0;
    if ((entry.hasMember("dx") && !xmlRpcNumber(entry["dx"], dx)) ||
        (entry.hasMember("dy") && !xmlRpcNumber(entry["dy"], dy)) ||
        !std::isfinite(dx) || !std::isfinite(dy)) {
      message << "route_points[" << index << "] 的 dx/dy 必须是有限数";
      error = message.str();
      return false;
    }
    x = reference->second.x + dx;
    y = reference->second.y + dy;
    if (reference_name_output != nullptr) {
      *reference_name_output = reference_name;
    }
    error.clear();
    return true;
  }

  if (!has_x || !has_y || !xmlRpcNumber(entry["x"], x) ||
      !xmlRpcNumber(entry["y"], y)) {
    message << "route_points[" << index
            << "] 必须写数值 x/y，或写 ref 加可选 dx/dy";
    error = message.str();
    return false;
  }
  if (reference_name_output != nullptr) {
    reference_name_output->clear();
  }
  error.clear();
  return true;
}

inline bool resolveRoutePointTaskReference(
    XmlRpc::XmlRpcValue& entry,
    const ReferencePoints& references,
    int index,
    const std::string& operation,
    double route_x,
    double route_y,
    std::string& task_reference_name,
    ReferencePoint& task_reference_point,
    std::string& error) {
  task_reference_name.clear();
  task_reference_point = ReferencePoint{0.0, 0.0};
  std::ostringstream message;
  const bool has_task_reference = entry.hasMember("task_ref");
  if (operation.empty()) {
    if (has_task_reference) {
      message << "route_points[" << index
              << "] 只有填写 do 后才能填写 task_ref";
      error = message.str();
      return false;
    }
    error.clear();
    return true;
  }

  std::vector<std::string> candidates;
  if (operation == "collect_cup") {
    candidates = {"cup1", "cup2"};
  } else if (operation == "pick_trash") {
    candidates = {"trash1", "trash2"};
  } else if (operation == "pick_trash_blind") {
    candidates = {"trash1", "trash2"};
  } else if (operation == "drop_trash") {
    candidates = {"bin"};
  } else {
    message << "route_points[" << index << "] 的 do 指令不受支持："
            << operation;
    error = message.str();
    return false;
  }

  if (has_task_reference) {
    if (entry["task_ref"].getType() != XmlRpc::XmlRpcValue::TypeString) {
      message << "route_points[" << index
              << "]/task_ref 必须是非空文本";
      error = message.str();
      return false;
    }
    task_reference_name = static_cast<std::string>(entry["task_ref"]);
    bool allowed = false;
    for (const std::string& candidate : candidates) {
      allowed = allowed || task_reference_name == candidate;
    }
    if (task_reference_name.empty() || !allowed) {
      message << "route_points[" << index << "] 的 do: " << operation
              << " 只允许 task_ref 为：";
      for (std::size_t candidate_index = 0;
           candidate_index < candidates.size(); ++candidate_index) {
        if (candidate_index > 0) {
          message << "、";
        }
        message << candidates[candidate_index];
      }
      error = message.str();
      return false;
    }
  } else {
    bool have_nearest = false;
    double nearest_squared_distance = 0.0;
    for (const std::string& candidate : candidates) {
      const auto reference = references.find(candidate);
      if (reference == references.end()) {
        message << "route_points[" << index << "] 的 do: " << operation
                << " 无法推断任务对象，reference_points 缺少：" << candidate;
        error = message.str();
        return false;
      }
      const double dx = reference->second.x - route_x;
      const double dy = reference->second.y - route_y;
      const double squared_distance = dx * dx + dy * dy;
      if (!have_nearest || squared_distance < nearest_squared_distance) {
        have_nearest = true;
        nearest_squared_distance = squared_distance;
        task_reference_name = candidate;
      }
    }
  }

  const auto reference = references.find(task_reference_name);
  if (reference == references.end()) {
    message << "route_points[" << index
            << "]/task_ref 引用了不存在的任务基准点："
            << task_reference_name;
    error = message.str();
    return false;
  }
  task_reference_point = reference->second;
  error.clear();
  return true;
}

inline bool loadRoutePointTolerances(XmlRpc::XmlRpcValue& entry,
                                     int index,
                                     double& position_tolerance_m,
                                     double& yaw_tolerance_deg,
                                     std::string& error) {
  std::ostringstream message;
  if (entry.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !entry.hasMember("position_tolerance_m") ||
      !entry.hasMember("yaw_tolerance_deg") ||
      !xmlRpcNumber(entry["position_tolerance_m"], position_tolerance_m) ||
      !xmlRpcNumber(entry["yaw_tolerance_deg"], yaw_tolerance_deg) ||
      !std::isfinite(position_tolerance_m) || !std::isfinite(yaw_tolerance_deg)) {
    message << "route_points[" << index
            << "] 必须逐点填写有限数 position_tolerance_m 和 yaw_tolerance_deg";
    error = message.str();
    return false;
  }
  if (position_tolerance_m < 0.0) {
    message << "route_points[" << index
            << "]/position_tolerance_m 不能小于 0";
    error = message.str();
    return false;
  }
  if (yaw_tolerance_deg < 0.0) {
    message << "route_points[" << index
            << "]/yaw_tolerance_deg 不能小于 0";
    error = message.str();
    return false;
  }
  error.clear();
  return true;
}

inline bool loadRoutePointTimeout(XmlRpc::XmlRpcValue& entry,
                                  int index,
                                  double default_timeout_s,
                                  double& timeout_s,
                                  std::string& error) {
  std::ostringstream message;
  if (entry.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !std::isfinite(default_timeout_s) || default_timeout_s <= 0.0) {
    message << "route_points[" << index
            << "] 无法取得有效的默认到达时限";
    error = message.str();
    return false;
  }
  timeout_s = default_timeout_s;
  if (entry.hasMember("timeout_s") &&
      (!xmlRpcNumber(entry["timeout_s"], timeout_s) ||
       !std::isfinite(timeout_s))) {
    message << "route_points[" << index
            << "]/timeout_s 必须是有限数";
    error = message.str();
    return false;
  }
  if (timeout_s < 0.0) {
    message << "route_points[" << index
            << "]/timeout_s 不能小于 0；0 表示该点不设总到达时限";
    error = message.str();
    return false;
  }
  error.clear();
  return true;
}

}  // namespace restaurant_route_config

#endif  // RESTAURANT_3D_CLEAN_ROUTE_CONFIG_HPP_
