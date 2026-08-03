#include <actionlib/client/simple_action_client.h>
#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Twist.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <std_srvs/Trigger.h>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <XmlRpcValue.h>

#include "restaurant_3d_clean/navigation_safety.hpp"
#include "restaurant_3d_clean/localization_recovery.hpp"
#include "restaurant_3d_clean/route_config.hpp"

#include <algorithm>
#include <clocale>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace {

using MoveBaseClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;

struct Pose2D {
  double x;
  double y;
  double yaw;
};

struct RoutePoint {
  Pose2D pose;
  bool has_yaw;
  std::string label;
  std::string operation;
  std::string motion_mode;
  double pause_s;
  double timeout_s;
  double position_tolerance_m;
  double yaw_tolerance_rad;
};

enum class MoveFailureKind {
  kNone,
  kRecoverableNavigation,
  kUnrecoverable
};

enum class RouteNavigationResult {
  kReached,
  kSkipped,
  kUnsafeStop
};

double clampValue(double value, double lower, double upper) {
  return value < lower ? lower : (value > upper ? upper : value);
}

class RestaurantNavigationOnly {
 public:
  RestaurantNavigationOnly()
      : nh_(),
        pnh_("~"),
        move_base_("move_base", true),
        tf_listener_(tf_buffer_),
        local_relocalizer_(nh_, tf_buffer_),
        parameters_valid_(false),
        start_requested_(false),
        ready_to_start_(false),
        route_started_(false) {
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    event_pub_ = nh_.advertise<std_msgs::String>("/restaurant_run/event", 20, true);
    map_sub_ = nh_.subscribe("/map", 1, &RestaurantNavigationOnly::mapCallback, this);
    amcl_pose_sub_ = nh_.subscribe(
        "/amcl_pose", 5, &RestaurantNavigationOnly::amclPoseCallback, this);
    scan_sub_ = nh_.subscribe(
        "/scan_filtered", 1, &RestaurantNavigationOnly::scanCallback, this);
    wheel_odom_sub_ = nh_.subscribe(
        "/wheel_odom", 20, &RestaurantNavigationOnly::wheelOdomCallback, this);
    start_service_ = pnh_.advertiseService("start", &RestaurantNavigationOnly::startCallback, this);
    teb_reconfigure_client_ = nh_.serviceClient<dynamic_reconfigure::Reconfigure>(
        "/move_base/TebLocalPlannerROS/set_parameters");
    amcl_nomotion_update_client_ = nh_.serviceClient<std_srvs::Empty>(
        "/request_nomotion_update");
    clear_costmaps_client_ = nh_.serviceClient<std_srvs::Empty>(
        "/move_base/clear_costmaps");
    parameters_valid_ = loadParameters();
  }

  int run() {
    publishEvent("SYSTEM", "startup", "navigation_node_started");
    publishEvent(
        "BASE_CONTROL_CAPABILITY", "startup",
        "ros_host_command=velocity,mcu_wheel_speed_pi=unverified,"
        "motor_current_feedback=unverified,current_loop_modified=false");
    if (!parameters_valid_) {
      return fail("parameter validation");
    }
    if (!route_confirmed_) {
      ROS_ERROR("Navigation route is provisional. Recheck every goal on the current map, then "
                "launch with confirm_route:=true.");
      return fail("unconfirmed route");
    }
    publishEvent("PRECHECK_START", "startup", "dependencies_map_localization_and_goals");
    if (!waitForDependencies() || !validateRouteAgainstMap()) {
      return fail("navigation preflight");
    }
    publishEvent("PRECHECK_END", "start", "passed");

    ready_to_start_ = true;
    if (auto_start_) {
      ROS_WARN("auto_start is enabled; the navigation-only route will start without a service trigger.");
      start_requested_ = true;
    } else {
      publishEvent("WAIT_START", "start", "waiting_for_start_service");
      ROS_INFO("Navigation preflight passed. Waiting for: rosservice call "
               "/restaurant_navigation/start");
    }
    if (!waitForStart()) {
      return fail("start wait");
    }

    route_started_ = true;
    if (route_timeout_s_ > 0.0) {
      route_deadline_ = ros::WallTime::now() + ros::WallDuration(route_timeout_s_);
      ROS_INFO_STREAM("Starting the navigation-only competition route with a "
                      << route_timeout_s_ << " second total budget.");
    } else {
      ROS_INFO("Starting the navigation-only competition route without a total time limit.");
    }
    publishEvent(
        "ROUTE_START", "start",
        segment_test_enabled_
            ? "segment_test,start_label=" + segment_start_label_ +
                  ",finish_label=" + segment_finish_label_ +
                  ",speed_profile=" + segment_speed_profile_ +
                  ",actions=disabled"
            : "navigation_only");

    // route_points 的第一行是起点，只用于启动位姿检查；从第二行开始逐点执行。
    // 每一行都会成为一个独立 move_base 目标，因此用户插入一行就会新增一个停顿点。
    for (std::size_t index = 1; index < route_points_.size(); ++index) {
      const RoutePoint& current = route_points_[index];
      const RouteNavigationResult navigation_result =
          navigateRoutePointWithRecovery(index);
      if (navigation_result == RouteNavigationResult::kUnsafeStop) {
        return fail(current.label);
      }
      if (navigation_result == RouteNavigationResult::kSkipped) {
        publishEvent("ACTION_SKIP", current.label,
                     current.operation.empty()
                         ? "navigation_goal_unreachable"
                         : "simulate_do:" + current.operation +
                               ":navigation_goal_unreachable");
        continue;
      }
      // 仅导航模式绝不调用机械臂；do 只用停车模拟，便于核对整条比赛节拍。
      if (!current.operation.empty() &&
          !holdStopped(current.label, "simulate_do:" + current.operation,
                       simulated_do_pause_s_)) {
        return fail(current.label + " simulated do");
      }
      if (current.pause_s > 0.0 &&
          !holdStopped(current.label, "configured_pause", current.pause_s)) {
        return fail(current.label + " pause");
      }
    }

    const std::string& finish_label = route_points_.back().label;
    publishStop();
    restoreTebDefaults("navigation route completed");
    if (segment_test_enabled_) {
      publishTerminalEvent(
          "SEGMENT_TEST_PASS", finish_label,
          "start_label=" + segment_start_label_ +
              ",finish_label=" + segment_finish_label_ +
              ",speed_profile=" + segment_speed_profile_);
      ROS_INFO_STREAM("SEGMENT_TEST_PASS：" << segment_start_label_ << " → "
                      << segment_finish_label_ << "，速度方案 "
                      << segment_speed_profile_ << "。正在保持零速并封口日志。");
      holdStopped(finish_label, "segment_test_log_finalize",
                  segment_final_zero_hold_s_);
      return 0;
    }
    publishTerminalEvent("ROUTE_END", finish_label, "succeeded");
    ROS_INFO("Navigation-only competition route completed and stopped in the start area.");
    ros::WallRate hold_rate(10.0);
    while (ros::ok()) {
      publishStop();
      ros::spinOnce();
      hold_rate.sleep();
    }
    return 0;
  }

 private:
  bool loadParameters() {
    pnh_.param("route_confirmed", route_confirmed_, false);
    pnh_.param("auto_start", auto_start_, false);
    pnh_.param("segment_test/enabled", segment_test_enabled_, false);

    bool ok = true;
    if (segment_test_enabled_ && auto_start_) {
      ROS_ERROR("专项测试禁止 auto_start；必须预检通过后由操作者显式调用 start。");
      ok = false;
    }
    std::string motion_control_error;
    if (!restaurant_route_config::loadMotionControlConfig(
            pnh_, motion_control_, motion_control_error)) {
      ROS_ERROR_STREAM("运动模式配置无效：" << motion_control_error);
      ok = false;
    } else {
      action_goal_settle_s_ = motion_control_.action_arrival.settle_s;
      action_localization_refresh_count_ =
          motion_control_.action_arrival.localization_refresh_count;
      action_localization_refresh_timeout_s_ =
          motion_control_.action_arrival.localization_refresh_timeout_s;
      navigation_failure_same_goal_retries_ =
          motion_control_.recovery.same_goal_retries;
      navigation_failure_backtrack_cycles_ =
          motion_control_.recovery.backtrack_cycles;
      navigation_failure_max_backtrack_points_ =
          motion_control_.recovery.max_backtrack_points;
      navigation_failure_backoff_m_ =
          motion_control_.recovery.backoff_distance_m;
      navigation_failure_backoff_speed_mps_ =
          motion_control_.recovery.backoff_speed_mps;
      navigation_failure_refresh_timeout_s_ =
          motion_control_.recovery.refresh_timeout_s;
      action_goal_max_vel_x_ =
          motion_control_.normal_navigation.action_max_linear_speed_mps;
      action_goal_max_vel_x_backwards_ =
          motion_control_.normal_navigation.action_max_reverse_speed_mps;
      action_goal_max_vel_theta_ =
          motion_control_.normal_navigation.action_max_angular_speed_rps;
      approach_slowdown_distance_m_ =
          motion_control_.normal_navigation.approach_slowdown_distance_m;
      approach_max_vel_x_ =
          motion_control_.normal_navigation.approach_max_linear_speed_mps;
      approach_max_vel_x_backwards_ =
          motion_control_.normal_navigation.approach_max_reverse_speed_mps;
      approach_max_vel_theta_ =
          motion_control_.normal_navigation.approach_max_angular_speed_rps;
    }
    if (segment_test_enabled_ && !loadSegmentTestConfiguration()) {
      ok = false;
    }
    std::string localization_recovery_error;
    if (!restaurant_localization::loadRecoveryConfig(
            pnh_, localization_recovery_config_,
            localization_recovery_error)) {
      ROS_ERROR_STREAM("自动定位恢复参数无效：" << localization_recovery_error);
      ok = false;
    }
    double localization_jump_threshold_deg = 0.0;
    ok = requireFiniteParameter("startup_timeout_s", startup_timeout_s_) && ok;
    ok = requireFiniteParameter("map_timeout_s", map_timeout_s_) && ok;
    ok = requireFiniteParameter("localization_timeout_s", localization_timeout_s_) && ok;
    ok = requireFiniteParameter("localization_stale_timeout_s", localization_stale_timeout_s_) && ok;
    ok = requireFiniteParameter("localization_jump_threshold_m", localization_jump_threshold_m_) && ok;
    ok = requireFiniteParameter("localization_jump_threshold_deg", localization_jump_threshold_deg) && ok;
    ok = requireFiniteParameter("route_timeout_s", route_timeout_s_) && ok;
    ok = requireFiniteParameter("simulated_do_pause_s", simulated_do_pause_s_) && ok;
    if (!pnh_.getParam("footprint_model", footprint_model_)) {
      ROS_ERROR("Required string parameter is missing: ~footprint_model");
      ok = false;
    }
    ok = requireFiniteParameter("footprint_radius_m", footprint_.radius_m) && ok;
    ok = requireFiniteParameter("footprint_safety_margin_m", footprint_.safety_margin_m) && ok;
    ok = requireFiniteParameter("field_size_x_m", field_size_x_m_) && ok;
    ok = requireFiniteParameter("field_size_y_m", field_size_y_m_) && ok;
    if (!pnh_.getParam("occupied_threshold", occupied_threshold_)) {
      ROS_ERROR("Required integer parameter is missing: ~occupied_threshold");
      ok = false;
    }

    field_origin_in_map_ = loadPose("field_origin_in_map", -50.0, 50.0,
                                    -50.0, 50.0, ok);
    route_points_ = loadRoutePoints(ok);
    if (segment_test_enabled_ && ok && !configureSegmentTestRoute()) {
      ok = false;
    }
    if (!route_points_.empty()) {
      start_pose_ = route_points_.front().pose;
    }

    ok = validateNonnegative("startup_timeout_s", startup_timeout_s_) && ok;
    ok = validateNonnegative("map_timeout_s", map_timeout_s_) && ok;
    ok = validateNonnegative("localization_timeout_s", localization_timeout_s_) && ok;
    ok = validateNonnegative("localization_stale_timeout_s",
                             localization_stale_timeout_s_) && ok;
    ok = validateNonnegative("localization_jump_threshold_m",
                             localization_jump_threshold_m_) && ok;
    ok = validateNonnegative("localization_jump_threshold_deg",
                             localization_jump_threshold_deg) && ok;
    ok = validateNonnegative("route_timeout_s", route_timeout_s_) && ok;
    ok = validateNonnegative("simulated_do_pause_s", simulated_do_pause_s_) && ok;
    if (footprint_model_ != "circular") {
      ROS_ERROR_STREAM("Parameter ~footprint_model must be circular: " << footprint_model_);
      ok = false;
    }
    ok = validatePositive("footprint_radius_m", footprint_.radius_m) && ok;
    ok = validateNonnegative("footprint_safety_margin_m",
                             footprint_.safety_margin_m) && ok;
    ok = validatePositive("field_size_x_m", field_size_x_m_) && ok;
    ok = validatePositive("field_size_y_m", field_size_y_m_) && ok;
    if (occupied_threshold_ < 1 || occupied_threshold_ > 100) {
      ROS_ERROR_STREAM("Parameter ~occupied_threshold is outside [1, 100]: "
                       << occupied_threshold_);
      ok = false;
    }
    if (std::isfinite(localization_jump_threshold_deg)) {
      localization_jump_threshold_rad_ = degreesToRadians(localization_jump_threshold_deg);
    }
    return ok;
  }

  bool requireFiniteParameter(const std::string& key, double& value) {
    if (!pnh_.getParam(key, value) || !std::isfinite(value)) {
      ROS_ERROR_STREAM("Required finite parameter is missing or invalid: ~" << key);
      return false;
    }
    return true;
  }

  bool validateRange(const std::string& key, double value, double lower, double upper) {
    if (!std::isfinite(value) || value < lower || value > upper) {
      ROS_ERROR_STREAM("Parameter ~" << key << " is outside [" << lower << ", "
                       << upper << "]: " << value);
      return false;
    }
    return true;
  }

  bool validateNonnegative(const std::string& key, double value) {
    if (!std::isfinite(value) || value < 0.0) {
      ROS_ERROR_STREAM("Parameter ~" << key
                       << " must be a non-negative finite number: " << value);
      return false;
    }
    return true;
  }

  bool validatePositive(const std::string& key, double value) {
    if (!std::isfinite(value) || value <= 0.0) {
      ROS_ERROR_STREAM("Parameter ~" << key
                       << " must be a positive finite number: " << value);
      return false;
    }
    return true;
  }

  Pose2D loadPose(const std::string& key, double min_x, double max_x,
                  double min_y, double max_y, bool& ok) {
    Pose2D pose{};
    ok = requireFiniteParameter(key + "/x", pose.x) && ok;
    ok = requireFiniteParameter(key + "/y", pose.y) && ok;
    ok = requireFiniteParameter(key + "/yaw", pose.yaw) && ok;
    ok = validateRange(key + "/x", pose.x, min_x, max_x) && ok;
    ok = validateRange(key + "/y", pose.y, min_y, max_y) && ok;
    ok = validateRange(key + "/yaw", pose.yaw, -12.5663706144, 12.5663706144) && ok;
    return pose;
  }

  static bool xmlRpcNumber(const XmlRpc::XmlRpcValue& value, double& result) {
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

  bool loadSegmentTestConfiguration() {
    if (!pnh_.getParam("segment_test/start_label", segment_start_label_) ||
        !pnh_.getParam("segment_test/finish_label", segment_finish_label_) ||
        !pnh_.getParam("segment_test/speed_profile", segment_speed_profile_) ||
        segment_start_label_.empty() || segment_finish_label_.empty() ||
        segment_start_label_ == segment_finish_label_) {
      ROS_ERROR("专项测试必须提供不同的 start_label、finish_label 和 speed_profile。");
      return false;
    }
    if (!requireFiniteParameter("segment_test/recovery_hold_timeout_s",
                                segment_recovery_hold_timeout_s_) ||
        !requireFiniteParameter("segment_test/final_zero_hold_s",
                                segment_final_zero_hold_s_)) {
      return false;
    }
    if (!validateRange("segment_test/recovery_hold_timeout_s",
                       segment_recovery_hold_timeout_s_, 3.0, 120.0) ||
        !validateRange("segment_test/final_zero_hold_s",
                       segment_final_zero_hold_s_, 0.6, 10.0)) {
      return false;
    }

    XmlRpc::XmlRpcValue profiles;
    if (!pnh_.getParam("segment_test/speed_profiles", profiles) ||
        profiles.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
        !profiles.hasMember(segment_speed_profile_)) {
      ROS_ERROR_STREAM("专项测试速度方案不存在：" << segment_speed_profile_);
      return false;
    }
    XmlRpc::XmlRpcValue profile = profiles[segment_speed_profile_];
    const std::vector<std::string> fields = {
        "cruise_max_linear_speed_mps", "cruise_max_reverse_speed_mps",
        "cruise_max_angular_speed_rps", "approach_distance_m",
        "approach_max_linear_speed_mps", "approach_max_reverse_speed_mps",
        "approach_max_angular_speed_rps"};
    if (profile.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
        profile.size() != static_cast<int>(fields.size())) {
      ROS_ERROR_STREAM("专项速度方案 " << segment_speed_profile_
                       << " 必须恰好包含 7 个规定字段。");
      return false;
    }
    double* outputs[] = {
        &segment_cruise_max_vel_x_, &segment_cruise_max_vel_x_backwards_,
        &segment_cruise_max_vel_theta_, &approach_slowdown_distance_m_,
        &approach_max_vel_x_, &approach_max_vel_x_backwards_,
        &approach_max_vel_theta_};
    for (std::size_t index = 0; index < fields.size(); ++index) {
      if (!profile.hasMember(fields[index]) ||
          !xmlRpcNumber(profile[fields[index]], *outputs[index]) ||
          !std::isfinite(*outputs[index])) {
        ROS_ERROR_STREAM("专项速度方案字段无效：" << fields[index]);
        return false;
      }
    }
    const bool limits_valid =
        segment_cruise_max_vel_x_ > 0.0 &&
        segment_cruise_max_vel_x_ <= 0.25 &&
        segment_cruise_max_vel_x_backwards_ > 0.0 &&
        segment_cruise_max_vel_x_backwards_ <= 0.12 &&
        segment_cruise_max_vel_theta_ > 0.0 &&
        segment_cruise_max_vel_theta_ <= 0.60 &&
        approach_slowdown_distance_m_ >= 0.20 &&
        approach_slowdown_distance_m_ <= 0.50 &&
        approach_max_vel_x_ > 0.0 &&
        approach_max_vel_x_ <= segment_cruise_max_vel_x_ &&
        approach_max_vel_x_backwards_ > 0.0 &&
        approach_max_vel_x_backwards_ <=
            segment_cruise_max_vel_x_backwards_ &&
        approach_max_vel_theta_ > 0.0 &&
        approach_max_vel_theta_ <= segment_cruise_max_vel_theta_;
    if (!limits_valid) {
      ROS_ERROR_STREAM("专项速度方案 " << segment_speed_profile_
                       << " 超出正式底盘速度边界或末段速度高于巡航速度。");
      return false;
    }
    return true;
  }

  static double degreesToRadians(double degrees) {
    return degrees * 0.017453292519943295;
  }

  static double radiansToDegrees(double radians) {
    return radians * 57.29577951308232;
  }

  static bool routeHeadingDegrees(const XmlRpc::XmlRpcValue& value, double& yaw_rad) {
    double yaw_deg = 0.0;
    if (!xmlRpcNumber(value, yaw_deg) || !std::isfinite(yaw_deg) ||
        yaw_deg < 0.0 || yaw_deg > 360.0) {
      return false;
    }
    yaw_rad = normalizeYaw(degreesToRadians(yaw_deg));
    return true;
  }

  std::vector<RoutePoint> loadRoutePoints(bool& ok) {
    XmlRpc::XmlRpcValue configured;
    std::vector<RoutePoint> points;
    if (!pnh_.getParam("route_points", configured) ||
        configured.getType() != XmlRpc::XmlRpcValue::TypeArray || configured.size() < 2) {
      ROS_ERROR("~route_points must be a YAML list containing at least start and finish points.");
      ok = false;
      return points;
    }

    restaurant_route_config::ReferencePoints reference_points;
    std::string reference_error;
    if (!restaurant_route_config::loadReferencePoints(
            pnh_, field_size_x_m_, field_size_y_m_, reference_points, reference_error)) {
      ROS_ERROR_STREAM(reference_error);
      ok = false;
      return points;
    }

    points.reserve(static_cast<std::size_t>(configured.size()));
    for (int index = 0; index < configured.size(); ++index) {
      XmlRpc::XmlRpcValue entry = configured[index];
      RoutePoint point{Pose2D{0.0, 0.0, 0.0}, false,
                       "point_" + std::to_string(index), "",
                       motion_control_.default_mode, 0.0, 0.0,
                       0.0, 0.0};
      bool entry_ok = true;

      if (entry.getType() == XmlRpc::XmlRpcValue::TypeArray) {
        ROS_ERROR_STREAM("route_points[" << index
                         << "] 不再支持短列表；请改用逐点填写 position_tolerance_m "
                            "和 yaw_tolerance_deg 的字典格式。");
        entry_ok = false;
      } else if (entry.getType() == XmlRpc::XmlRpcValue::TypeStruct) {
        const int recognized_members =
            restaurant_route_config::recognizedRouteMemberCount(entry);
        if (recognized_members != entry.size()) {
          ROS_ERROR_STREAM("route_points[" << index
                           << "] 含未知字段；每行只允许 x/y，或 ref/dx/dy，再加 "
                              "yaw_deg、position_tolerance_m、yaw_tolerance_deg、"
                              "可选 timeout_s、motion_mode、label、do、task_ref、"
                              "pause_s。");
          entry_ok = false;
        }
        std::string position_error;
        if (!restaurant_route_config::resolveRoutePointPosition(
                entry, reference_points, index, point.pose.x, point.pose.y,
                position_error)) {
          ROS_ERROR_STREAM(position_error);
          entry_ok = false;
        }
        double yaw_tolerance_deg = 0.0;
        std::string tolerance_error;
        if (!restaurant_route_config::loadRoutePointTolerances(
                entry, index, point.position_tolerance_m, yaw_tolerance_deg,
                tolerance_error)) {
          ROS_ERROR_STREAM(tolerance_error);
          entry_ok = false;
        } else {
          point.yaw_tolerance_rad = degreesToRadians(yaw_tolerance_deg);
        }
        std::string timeout_error;
        if (!restaurant_route_config::loadRoutePointTimeout(
                entry, index,
                motion_control_.normal_navigation.goal_timeout_s,
                point.timeout_s, timeout_error)) {
          ROS_ERROR_STREAM(timeout_error);
          entry_ok = false;
        }
        if (entry.hasMember("yaw")) {
          ROS_ERROR_STREAM("route_points[" << index
                           << "] 使用了旧字段 yaw(rad)；请改成 yaw_deg(0~360)。");
          entry_ok = false;
        }
        if (entry.hasMember("yaw_deg")) {
          point.has_yaw = routeHeadingDegrees(entry["yaw_deg"], point.pose.yaw);
          if (!point.has_yaw) {
            ROS_ERROR_STREAM("route_points[" << index
                             << "] yaw_deg 必须是 0~360 的数值。");
            entry_ok = false;
          }
        }
        if (entry.hasMember("label")) {
          if (entry["label"].getType() != XmlRpc::XmlRpcValue::TypeString) {
            ROS_ERROR_STREAM("route_points[" << index << "] label must be text.");
            entry_ok = false;
          } else {
            point.label = static_cast<std::string>(entry["label"]);
          }
        }
        if (entry.hasMember("action")) {
          ROS_ERROR_STREAM("route_points[" << index
                           << "] 使用了旧字段 action；请改成 do。");
          entry_ok = false;
        }
        if (entry.hasMember("do")) {
          if (entry["do"].getType() != XmlRpc::XmlRpcValue::TypeString) {
            ROS_ERROR_STREAM("route_points[" << index << "] 的 do 必须是文本。");
            entry_ok = false;
          } else {
            point.operation = static_cast<std::string>(entry["do"]);
          }
        }
        if (entry.hasMember("motion_mode")) {
          if (entry["motion_mode"].getType() !=
              XmlRpc::XmlRpcValue::TypeString) {
            ROS_ERROR_STREAM("route_points[" << index
                             << "] 的 motion_mode 必须是文本。");
            entry_ok = false;
          } else {
            point.motion_mode =
                static_cast<std::string>(entry["motion_mode"]);
          }
        }
        if (entry.hasMember("pause_s") &&
            !xmlRpcNumber(entry["pause_s"], point.pause_s)) {
          ROS_ERROR_STREAM("route_points[" << index << "] pause_s is not numeric.");
          entry_ok = false;
        }
      } else {
        ROS_ERROR_STREAM("route_points[" << index
                         << "] must be a short list or one-line mapping.");
        entry_ok = false;
      }

      if (!std::isfinite(point.pose.x) || !std::isfinite(point.pose.y) ||
          !std::isfinite(point.pose.yaw) || !std::isfinite(point.pause_s) ||
          !std::isfinite(point.timeout_s) ||
          point.pose.x < 0.0 || point.pose.x > field_size_x_m_ ||
          point.pose.y < 0.0 || point.pose.y > field_size_y_m_ ||
          point.pause_s < 0.0 || point.timeout_s < 0.0 || point.label.empty()) {
        ROS_ERROR_STREAM("route_points[" << index
                         << "] is outside the field or contains an invalid value.");
        entry_ok = false;
      }
      if (index == 0 && !point.has_yaw) {
        ROS_ERROR("route_points 第一行是起点，必须填写 yaw_deg。");
        entry_ok = false;
      }
      const std::vector<std::string> allowed_operations = {
          "", "collect_cup", "pick_trash", "drop_trash", "pick_trash_blind"};
      const bool operation_supported =
          std::find(allowed_operations.begin(), allowed_operations.end(),
                    point.operation) != allowed_operations.end();
      if (!operation_supported) {
        ROS_ERROR_STREAM("route_points[" << index << "] 的 do 指令不受支持："
                         << point.operation);
        entry_ok = false;
      }
      if (index == 0 && !point.operation.empty()) {
        ROS_ERROR("route_points 第一行只用于起点定位检查，不能配置 do。");
        entry_ok = false;
      }
      if (!motion_control_.recognizesMode(point.motion_mode)) {
        ROS_ERROR_STREAM("route_points[" << index
                         << "] 的 motion_mode 不受支持：" << point.motion_mode);
        entry_ok = false;
      }
      if (point.motion_mode == "precision_approach" &&
          (index == 0 || !point.has_yaw)) {
        ROS_ERROR_STREAM("route_points[" << index
                         << "] 使用 precision_approach 时必须是非起点且填写 yaw_deg。");
        entry_ok = false;
      }
      if (!point.operation.empty() && !point.has_yaw) {
        ROS_ERROR_STREAM("route_points[" << index << "] 的 do: " << point.operation
                         << " 必须同时填写固定 yaw_deg。");
        entry_ok = false;
      }
      if (entry.getType() == XmlRpc::XmlRpcValue::TypeStruct &&
          operation_supported) {
        std::string task_reference_name;
        restaurant_route_config::ReferencePoint task_reference_point{0.0, 0.0};
        std::string task_reference_error;
        if (!restaurant_route_config::resolveRoutePointTaskReference(
                entry, reference_points, index, point.operation,
                point.pose.x, point.pose.y, task_reference_name,
                task_reference_point, task_reference_error)) {
          ROS_ERROR_STREAM(task_reference_error);
          entry_ok = false;
        }
      }
      ok = entry_ok && ok;
      points.push_back(point);
    }
    // 仅导航节点允许 0 个或任意数量、任意顺序的合法 do；它不会调用机械臂，
    // 只会在这些点停车模拟。task_ref 仍需可解释，保证同一份路线可直接用于完整模式。
    return points;
  }

  static double normalizeYaw(double yaw) {
    return std::atan2(std::sin(yaw), std::cos(yaw));
  }

  static bool isRelocalizableLocalizationError(const std::string& error) {
    return error.find("localization jump:") == 0;
  }

  bool configureSegmentTestRoute() {
    if (route_points_.size() < 3) {
      ROS_ERROR("正式路线太短，无法建立 5.3→6.1 专项路线。");
      return false;
    }
    std::size_t start_index = route_points_.size();
    std::size_t finish_index = route_points_.size();
    int start_matches = 0;
    int finish_matches = 0;
    for (std::size_t index = 0; index < route_points_.size(); ++index) {
      if (route_points_[index].label == segment_start_label_) {
        start_index = index;
        ++start_matches;
      }
      if (route_points_[index].label == segment_finish_label_) {
        finish_index = index;
        ++finish_matches;
      }
    }
    if (start_matches != 1 || finish_matches != 1 || start_index == 0 ||
        finish_index <= start_index) {
      ROS_ERROR_STREAM(
          "专项标签必须在正式路线中各唯一出现一次且顺序为 start→finish：start="
          << segment_start_label_ << "(" << start_matches << "),finish="
          << segment_finish_label_ << "(" << finish_matches << ")");
      return false;
    }

    // 5.3 使用 precision_approach 时自动复用它在正式路线中的直接前驱作为
    // 进场准备点；前驱坐标同样来自正式路线，不在专项配置复制一份。
    std::vector<RoutePoint> selected;
    selected.push_back(route_points_.front());
    if (route_points_[start_index].motion_mode == "precision_approach") {
      const std::size_t setup_index = start_index - 1;
      if (setup_index != 0) {
        RoutePoint setup = route_points_[setup_index];
        setup.operation.clear();
        setup.pause_s = 0.0;
        segment_setup_label_ = setup.label;
        selected.push_back(setup);
      }
    }
    RoutePoint segment_start = route_points_[start_index];
    RoutePoint segment_finish = route_points_[finish_index];
    segment_start.operation.clear();
    segment_start.pause_s = 0.0;
    segment_finish.operation.clear();
    segment_finish.pause_s = 0.0;
    selected.push_back(segment_start);
    selected.push_back(segment_finish);
    route_points_.swap(selected);
    ROS_INFO_STREAM("专项路线从正式路线按标签解析完成：setup="
                    << (segment_setup_label_.empty() ? "none"
                                                     : segment_setup_label_)
                    << ",start=" << segment_start_label_
                    << ",finish=" << segment_finish_label_
                    << ",speed_profile=" << segment_speed_profile_
                    << "；所有 do/pause 已禁用。");
    return true;
  }

  Pose2D fieldToMap(const Pose2D& field_pose) const {
    const double cosine = std::cos(field_origin_in_map_.yaw);
    const double sine = std::sin(field_origin_in_map_.yaw);
    return Pose2D{
        field_origin_in_map_.x + cosine * field_pose.x - sine * field_pose.y,
        field_origin_in_map_.y + sine * field_pose.x + cosine * field_pose.y,
        normalizeYaw(field_origin_in_map_.yaw + field_pose.yaw)};
  }

  Pose2D mapToField(const Pose2D& map_pose) const {
    const double dx = map_pose.x - field_origin_in_map_.x;
    const double dy = map_pose.y - field_origin_in_map_.y;
    const double cosine = std::cos(field_origin_in_map_.yaw);
    const double sine = std::sin(field_origin_in_map_.yaw);
    return Pose2D{
        cosine * dx + sine * dy,
        -sine * dx + cosine * dy,
        normalizeYaw(map_pose.yaw - field_origin_in_map_.yaw)};
  }

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& map) {
    map_ = map;
    local_relocalizer_.updateMap(map, occupied_threshold_,
                                 localization_recovery_config_);
  }

  void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
    scan_ = scan;
    last_scan_received_wall_ = ros::WallTime::now();
    local_relocalizer_.updateScan(scan);
  }

  void wheelOdomCallback(const nav_msgs::Odometry::ConstPtr& odom) {
    wheel_odom_ = odom;
    local_relocalizer_.updateWheelOdometry(odom);
  }

  void amclPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& pose) {
    const double covariance_x = pose->pose.covariance[0];
    const double covariance_y = pose->pose.covariance[7];
    const double covariance_yaw = pose->pose.covariance[35];
    if (!std::isfinite(covariance_x) || !std::isfinite(covariance_y) ||
        !std::isfinite(covariance_yaw) || covariance_x < 0.0 ||
        covariance_y < 0.0 || covariance_yaw < 0.0) {
      return;
    }
    amcl_position_std_m_ = std::sqrt(std::max(covariance_x, covariance_y));
    amcl_yaw_std_rad_ = std::sqrt(covariance_yaw);
    ++amcl_update_count_;
  }

  bool startCallback(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    if (!ready_to_start_) {
      response.success = false;
      response.message = "navigation preflight has not completed";
      return true;
    }
    if (route_started_ || start_requested_) {
      response.success = false;
      response.message = "route has already been started";
      return true;
    }
    start_requested_ = true;
    response.success = true;
    response.message = "navigation route start accepted";
    return true;
  }

  bool waitForDependencies() {
    if (!move_base_.waitForServer(ros::Duration(startup_timeout_s_))) {
      ROS_ERROR("move_base action server did not become available.");
      return false;
    }
    const ros::Duration service_timeout(startup_timeout_s_);
    if (!teb_reconfigure_client_.waitForExistence(service_timeout) ||
        !amcl_nomotion_update_client_.waitForExistence(service_timeout) ||
        !clear_costmaps_client_.waitForExistence(service_timeout)) {
      ROS_ERROR("TEB 动态配置、AMCL 无运动更新或 clear_costmaps 服务未就绪。");
      return false;
    }
    if (!captureTebDefaults()) {
      return false;
    }

    const ros::WallTime map_deadline = ros::WallTime::now() + ros::WallDuration(map_timeout_s_);
    ros::WallRate wait_rate(20.0);
    while (ros::ok() && (!map_ || !scan_ || !wheel_odom_) &&
           ros::WallTime::now() < map_deadline) {
      ros::spinOnce();
      publishStop();
      wait_rate.sleep();
    }
    if (!map_ || !scan_ || !wheel_odom_) {
      ROS_ERROR("预检未取得 /map、/scan_filtered 或 /wheel_odom；真实停车门禁无法启动。");
      return false;
    }
    const std::size_t expected_cells =
        static_cast<std::size_t>(map_->info.width) * static_cast<std::size_t>(map_->info.height);
    const double map_origin_yaw = tf2::getYaw(map_->info.origin.orientation);
    if (!(map_->info.resolution > 0.0f) || map_->data.size() != expected_cells ||
        expected_cells == 0 || !std::isfinite(map_->info.origin.position.x) ||
        !std::isfinite(map_->info.origin.position.y) || !std::isfinite(map_origin_yaw)) {
      ROS_ERROR("The received /map OccupancyGrid metadata is invalid.");
      return false;
    }
    const double scan_field_of_view = scan_->angle_max - scan_->angle_min;
    if (scan_->header.frame_id.empty() || scan_->ranges.empty() ||
        !std::isfinite(scan_->angle_min) || !std::isfinite(scan_->angle_max) ||
        !std::isfinite(scan_->angle_increment) ||
        !(scan_->angle_increment > 0.0) ||
        !std::isfinite(scan_field_of_view) || scan_field_of_view < 5.5) {
      ROS_ERROR("/scan_filtered 必须提供有效的近 360° LaserScan，自动定位复核无法启动。");
      return false;
    }

    const Pose2D start_map_pose = fieldToMap(start_pose_);
    if (!verifyAndReseedConfiguredStartPose(start_map_pose)) {
      ROS_ERROR("配置起点与稳定雷达扫描不吻合，未向 AMCL 强制写入起点；请检查机器人摆放、地图或雷达。");
      return false;
    }

    const ros::WallTime localization_deadline =
        ros::WallTime::now() + ros::WallDuration(localization_timeout_s_);
    std::string transform_error;
    bool received_transform = false;
    int stable_start_samples = 0;
    const int required_stable_start_samples = 10;
    ros::Time last_counted_transform_stamp;
    double last_position_error = std::numeric_limits<double>::infinity();
    double last_yaw_error = std::numeric_limits<double>::infinity();
    while (ros::ok() && ros::WallTime::now() < localization_deadline) {
      if (tf_buffer_.canTransform("map", "base_footprint", ros::Time(0),
                                  ros::Duration(0.2), &transform_error)) {
        try {
          const geometry_msgs::TransformStamped transform =
              tf_buffer_.lookupTransform("map", "base_footprint", ros::Time(0));
          const double dx = transform.transform.translation.x - start_map_pose.x;
          const double dy = transform.transform.translation.y - start_map_pose.y;
          const double current_yaw = tf2::getYaw(transform.transform.rotation);
          const double yaw_error = normalizeYaw(current_yaw - start_map_pose.yaw);
          received_transform = true;
          last_position_error = std::hypot(dx, dy);
          last_yaw_error = yaw_error;
          if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(current_yaw)) {
            ROS_ERROR("Localization produced a non-finite start pose.");
            return false;
          }

          const ros::Time now = ros::Time::now();
          const double transform_age = transform.header.stamp.isZero()
                                           ? std::numeric_limits<double>::infinity()
                                           : (now - transform.header.stamp).toSec();
          const bool transform_is_fresh = std::isfinite(transform_age) &&
                                          transform_age >= -0.5 &&
                                          transform_age <= localization_stale_timeout_s_;
          const RoutePoint& configured_start = route_points_.front();
          const bool pose_is_at_start =
              last_position_error <= configured_start.position_tolerance_m &&
              std::fabs(last_yaw_error) <= configured_start.yaw_tolerance_rad;
          if (!transform_is_fresh || !pose_is_at_start) {
            stable_start_samples = 0;
            last_counted_transform_stamp = ros::Time(0);
            ROS_WARN_STREAM_THROTTLE(
                2.0, "Waiting for AMCL to converge at the configured start pose. Position error="
                         << last_position_error << " m, yaw error=" << last_yaw_error
                         << " rad, allowed=" << configured_start.position_tolerance_m
                         << " m/" << configured_start.yaw_tolerance_rad * 57.29577951308232
                         << " deg, transform age=" << transform_age << " s.");
          } else {
            if (!last_counted_transform_stamp.isZero() &&
                transform.header.stamp < last_counted_transform_stamp) {
              stable_start_samples = 0;
              last_counted_transform_stamp = ros::Time(0);
              ROS_WARN("AMCL TF timestamp moved backwards during start-pose validation.");
            } else if (transform.header.stamp != last_counted_transform_stamp) {
              last_counted_transform_stamp = transform.header.stamp;
              ++stable_start_samples;
            }
            if (stable_start_samples >= required_stable_start_samples) {
              last_localization_pose_ = Pose2D{
                  transform.transform.translation.x,
                  transform.transform.translation.y,
                  current_yaw};
              last_localization_stamp_ = transform.header.stamp;
              localization_reference_valid_ = true;
              ROS_INFO_STREAM("AMCL start pose stable for " << stable_start_samples
                              << " unique TF samples. Position error="
                              << last_position_error << " m, yaw error=" << last_yaw_error
                              << " rad.");
              if (!verifyOrRelocalizeAgainstStaticMap("startup")) {
                ROS_ERROR("启动位姿虽在路线容差内，但雷达与静态地图无法完成独立复核。");
                return false;
              }
              return true;
            }
          }
        } catch (const tf2::TransformException& error) {
          transform_error = error.what();
        }
      }
      publishStop();
      wait_rate.sleep();
    }
    if (received_transform) {
      ROS_ERROR_STREAM("AMCL did not converge at the configured start pose within "
                       << localization_timeout_s_ << " s. Last position error="
                       << last_position_error << " m, yaw error=" << last_yaw_error
                       << " rad.");
    } else {
      ROS_ERROR_STREAM("Localization transform map -> base_footprint is unavailable: "
                       << transform_error);
    }
    return false;
  }

  bool validateRouteAgainstMap() const {
    std::vector<Pose2D> effective_poses;
    effective_poses.reserve(route_points_.size());
    for (std::size_t index = 0; index < route_points_.size(); ++index) {
      Pose2D pose = route_points_[index].pose;
      if (index > 0 && !route_points_[index].has_yaw) {
        const Pose2D& previous = effective_poses.back();
        const double dx = pose.x - previous.x;
        const double dy = pose.y - previous.y;
        pose.yaw = std::hypot(dx, dy) < 1e-6
                       ? previous.yaw
                       : std::atan2(dy, dx);
      }
      effective_poses.push_back(pose);
    }

    for (std::size_t index = 0; index < effective_poses.size(); ++index) {
      if (!footprintHasClearance(effective_poses[index], route_points_[index].label)) {
        return false;
      }
    }
    // 相邻目标之间不强制走直线；move_base 必须依据当前全局/局部代价地图
    // 规划绕障路径。这里仍逐点检查完整车体 footprint，拒绝把目标放进障碍物。
    return true;
  }

  bool footprintHasClearance(const Pose2D& field_pose, const std::string& label) const {
    const Pose2D map_pose = fieldToMap(field_pose);
    std::string reason;
    if (!restaurant_navigation_safety::footprintIsClear(
            *map_, map_pose, footprint_, occupied_threshold_, reason)) {
      ROS_ERROR_STREAM(label << " 未通过完整 footprint 检查：" << reason
                             << "；field=(" << field_pose.x << ", " << field_pose.y
                             << ", yaw=" << field_pose.yaw << ")");
      return false;
    }
    return true;
  }

  bool waitForStart() {
    ros::WallRate wait_rate(10.0);
    while (ros::ok() && !start_requested_) {
      publishStop();
      ros::spinOnce();
      wait_rate.sleep();
    }
    publishStop();
    return ros::ok() && start_requested_;
  }

  double remainingRouteSeconds() const {
    if (route_timeout_s_ <= 0.0) {
      return std::numeric_limits<double>::infinity();
    }
    return (route_deadline_ - ros::WallTime::now()).toSec();
  }

  static double remainingPointSeconds(const ros::WallTime& point_deadline) {
    if (point_deadline.isZero()) {
      return std::numeric_limits<double>::infinity();
    }
    return (point_deadline - ros::WallTime::now()).toSec();
  }

  static bool pointDeadlineExpired(const ros::WallTime& point_deadline) {
    return !point_deadline.isZero() &&
           remainingPointSeconds(point_deadline) <= 0.0;
  }

  double allowedPointMotionSeconds(double phase_limit_s,
                                   const ros::WallTime& point_deadline) const {
    return std::min(
        phase_limit_s,
        std::min(remainingPointSeconds(point_deadline), remainingRouteSeconds()));
  }

  bool localizationIsFresh(std::string& error, Pose2D* current_output = nullptr) {
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform("map", "base_footprint", ros::Time(0), ros::Duration(0.1));
      if (transform.header.stamp.isZero()) {
        error = "map -> base_footprint has a zero timestamp";
        return false;
      }
      const double age_s = (ros::Time::now() - transform.header.stamp).toSec();
      if (!std::isfinite(age_s) || age_s < -0.5 || age_s > localization_stale_timeout_s_) {
        error = "map -> base_footprint age is " + std::to_string(age_s) + " s";
        return false;
      }
      const Pose2D current_pose{
          transform.transform.translation.x,
          transform.transform.translation.y,
          tf2::getYaw(transform.transform.rotation)};
      if (!std::isfinite(current_pose.x) || !std::isfinite(current_pose.y) ||
          !std::isfinite(current_pose.yaw)) {
        error = "map -> base_footprint contains a non-finite pose";
        return false;
      }
      if (localization_reference_valid_) {
        if (transform.header.stamp < last_localization_stamp_) {
          error = "map -> base_footprint timestamp moved backwards";
          return false;
        }
        if (transform.header.stamp > last_localization_stamp_) {
          const double position_jump = std::hypot(
              current_pose.x - last_localization_pose_.x,
              current_pose.y - last_localization_pose_.y);
          const double yaw_jump = std::fabs(
              normalizeYaw(current_pose.yaw - last_localization_pose_.yaw));
          if (position_jump > localization_jump_threshold_m_ ||
              yaw_jump > localization_jump_threshold_rad_) {
            error = "localization jump: position=" + std::to_string(position_jump) +
                    " m, yaw=" + std::to_string(yaw_jump) + " rad";
            return false;
          }
        }
      }
      if (!localization_reference_valid_ || transform.header.stamp > last_localization_stamp_) {
        last_localization_pose_ = current_pose;
        last_localization_stamp_ = transform.header.stamp;
        localization_reference_valid_ = true;
      }
      if (current_output != nullptr) {
        *current_output = current_pose;
      }
      return true;
    } catch (const tf2::TransformException& exception) {
      error = exception.what();
      return false;
    }
  }

  bool lookupBasePose(const std::string& frame, Pose2D& pose,
                      std::string& error, double maximum_age_s = -1.0) {
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform(
              frame, "base_footprint", ros::Time(0), ros::Duration(0.1));
      if (maximum_age_s > 0.0) {
        const ros::Time now = ros::Time::now();
        if (now.isZero() || transform.header.stamp.isZero() ||
            now + ros::Duration(0.05) < transform.header.stamp) {
          error = frame + " -> base_footprint 缺少有效时间戳";
          return false;
        }
        const double age_s = (now - transform.header.stamp).toSec();
        if (!std::isfinite(age_s) || age_s > maximum_age_s) {
          error = frame + " -> base_footprint 已陈旧 " +
                  std::to_string(age_s) + "s";
          return false;
        }
      }
      pose.x = transform.transform.translation.x;
      pose.y = transform.transform.translation.y;
      pose.yaw = tf2::getYaw(transform.transform.rotation);
      if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
          !std::isfinite(pose.yaw)) {
        error = frame + " -> base_footprint contains a non-finite pose";
        return false;
      }
      error.clear();
      return true;
    } catch (const tf2::TransformException& exception) {
      error = exception.what();
      return false;
    }
  }

  bool verifyOrRelocalizeAgainstStaticMap(
      const std::string& label,
      restaurant_localization::VerificationResult* result_output = nullptr) {
    const restaurant_localization::VerificationResult result =
        local_relocalizer_.verifyOrRelocalize(
            label, localization_recovery_config_,
            [this]() { publishStop(); },
            [this](const std::string& event_type, const std::string& point,
                   const std::string& details) {
              publishEvent(event_type, point, details);
            },
            [this](const restaurant_localization::Pose2D& candidate) {
              if (!map_) {
                return false;
              }
              const Pose2D base_pose{candidate.x, candidate.y, candidate.yaw};
              std::string ignored_reason;
              return restaurant_navigation_safety::footprintIsClear(
                  *map_, base_pose, footprint_, occupied_threshold_,
                  ignored_reason);
            },
            [this]() {
              localization_reference_valid_ = false;
              last_localization_stamp_ = ros::Time(0);
            },
            segment_test_enabled_ ? segment_recovery_hold_timeout_s_ : 0.0);
    if (result_output != nullptr) {
      *result_output = result;
    }
    if (result == restaurant_localization::VerificationResult::kUnsafe) {
      publishEvent("AUTO_SAFE_STOP", label,
                   "scan_map_localization_could_not_be_verified");
      return false;
    }
    std::string localization_error;
    if (!localizationIsFresh(localization_error)) {
      publishEvent("AUTO_SAFE_STOP", label,
                   "post_relocalization_tf_invalid:" + localization_error);
      return false;
    }
    return true;
  }

  bool verifyAndReseedConfiguredStartPose(const Pose2D& start_map_pose) {
    const restaurant_localization::Pose2D known_start(
        start_map_pose.x, start_map_pose.y, start_map_pose.yaw);
    return local_relocalizer_.verifyKnownBasePoseAndReseed(
        "startup", known_start, localization_recovery_config_,
        localization_timeout_s_, [this]() { publishStop(); },
        [this](const std::string& event_type, const std::string& point,
               const std::string& details) {
          publishEvent(event_type, point, details);
        },
        [this](const restaurant_localization::Pose2D& candidate) {
          if (!map_) {
            return false;
          }
          const Pose2D base_pose{candidate.x, candidate.y, candidate.yaw};
          std::string ignored_reason;
          return restaurant_navigation_safety::footprintIsClear(
              *map_, base_pose, footprint_, occupied_threshold_,
              ignored_reason);
        },
        [this]() {
          localization_reference_valid_ = false;
          last_localization_stamp_ = ros::Time(0);
        });
  }

  bool captureTebDefaults() {
    const std::vector<std::pair<std::string, double*>> parameters = {
        {"/move_base/TebLocalPlannerROS/xy_goal_tolerance", &teb_default_xy_tolerance_m_},
        {"/move_base/TebLocalPlannerROS/yaw_goal_tolerance", &teb_default_yaw_tolerance_rad_},
        {"/move_base/TebLocalPlannerROS/max_vel_x", &teb_default_max_vel_x_},
        {"/move_base/TebLocalPlannerROS/max_vel_x_backwards",
         &teb_default_max_vel_x_backwards_},
        {"/move_base/TebLocalPlannerROS/max_vel_theta", &teb_default_max_vel_theta_},
    };
    for (const auto& parameter : parameters) {
      if (!nh_.getParam(parameter.first, *parameter.second) ||
          !std::isfinite(*parameter.second) || !(*parameter.second > 0.0)) {
        ROS_ERROR_STREAM("无法读取 TEB 原始参数：" << parameter.first);
        return false;
      }
    }
    if (segment_test_enabled_ &&
        (segment_cruise_max_vel_x_ > teb_default_max_vel_x_ + 1e-6 ||
         segment_cruise_max_vel_x_backwards_ >
             teb_default_max_vel_x_backwards_ + 1e-6 ||
         segment_cruise_max_vel_theta_ >
             teb_default_max_vel_theta_ + 1e-6)) {
      ROS_ERROR_STREAM(
          "专项方案 " << segment_speed_profile_
                       << " 请求的巡航上限高于当前 TEB 正式默认值；拒绝静默提速。");
      return false;
    }
    teb_defaults_valid_ = true;
    return true;
  }

  static void addDoubleParameter(dynamic_reconfigure::Reconfigure& service,
                                 const std::string& name, double value) {
    dynamic_reconfigure::DoubleParameter parameter;
    parameter.name = name;
    parameter.value = value;
    service.request.config.doubles.push_back(parameter);
  }

  bool configureTeb(double xy_tolerance_m, double yaw_tolerance_rad,
                    double max_vel_x, double max_vel_x_backwards,
                    double max_vel_theta, const std::string& label,
                    bool publish_configuration_event) {
    dynamic_reconfigure::Reconfigure service;
    addDoubleParameter(service, "xy_goal_tolerance", xy_tolerance_m);
    addDoubleParameter(service, "yaw_goal_tolerance", yaw_tolerance_rad);
    addDoubleParameter(service, "max_vel_x", max_vel_x);
    addDoubleParameter(service, "max_vel_x_backwards", max_vel_x_backwards);
    addDoubleParameter(service, "max_vel_theta", max_vel_theta);
    if (!teb_reconfigure_client_.call(service)) {
      ROS_ERROR_STREAM("无法为点 " << label << " 设置 TEB 逐点容差和速度。");
      return false;
    }
    const std::vector<std::pair<std::string, double>> expected = {
        {"xy_goal_tolerance", xy_tolerance_m},
        {"yaw_goal_tolerance", yaw_tolerance_rad},
        {"max_vel_x", max_vel_x},
        {"max_vel_x_backwards", max_vel_x_backwards},
        {"max_vel_theta", max_vel_theta},
    };
    for (const auto& item : expected) {
      bool confirmed = false;
      for (const auto& returned : service.response.config.doubles) {
        if (returned.name == item.first) {
          confirmed = std::isfinite(returned.value) &&
                      std::fabs(returned.value - item.second) <= 1e-6;
          break;
        }
      }
      if (!confirmed) {
        ROS_ERROR_STREAM("TEB 未确认点 " << label << " 的参数 " << item.first
                         << "=" << item.second << "。");
        return false;
      }
    }
    if (publish_configuration_event) {
      publishEvent("NAV_TOLERANCE", label,
                   "position_m=" + std::to_string(xy_tolerance_m) +
                       ",yaw_deg=" +
                       std::to_string(yaw_tolerance_rad * 57.29577951308232) +
                       ",max_vel_x=" + std::to_string(max_vel_x) +
                       ",max_vel_theta=" + std::to_string(max_vel_theta));
    }
    return true;
  }

  bool configureTebForPoint(const RoutePoint& point) {
    if (!teb_defaults_valid_) {
      ROS_ERROR("尚未保存 TEB 原始配置，拒绝发送导航目标。");
      return false;
    }
    const double cruise_max_vel_x =
        segment_test_enabled_ ? segment_cruise_max_vel_x_
                              : teb_default_max_vel_x_;
    const double cruise_max_vel_x_backwards =
        segment_test_enabled_ ? segment_cruise_max_vel_x_backwards_
                              : teb_default_max_vel_x_backwards_;
    const double cruise_max_vel_theta =
        segment_test_enabled_ ? segment_cruise_max_vel_theta_
                              : teb_default_max_vel_theta_;
    return configureTeb(
        point.position_tolerance_m, point.yaw_tolerance_rad,
        cruise_max_vel_x, cruise_max_vel_x_backwards,
        cruise_max_vel_theta,
        point.label, true);
  }

  bool configureTebForApproach(const RoutePoint& point) {
    double max_vel_x = approach_max_vel_x_;
    double max_vel_x_backwards = approach_max_vel_x_backwards_;
    double max_vel_theta = approach_max_vel_theta_;
    if (!point.operation.empty()) {
      max_vel_x = std::min(max_vel_x, action_goal_max_vel_x_);
      max_vel_x_backwards = std::min(
          max_vel_x_backwards, action_goal_max_vel_x_backwards_);
      max_vel_theta = std::min(max_vel_theta, action_goal_max_vel_theta_);
    }
    const bool configured = configureTeb(
        point.position_tolerance_m, point.yaw_tolerance_rad, max_vel_x,
        max_vel_x_backwards, max_vel_theta, point.label, false);
    if (configured) {
      publishEvent(
          "NAV_APPROACH_SLOWDOWN", point.label,
          "distance_m=" + std::to_string(approach_slowdown_distance_m_) +
              ",max_vel_x=" + std::to_string(max_vel_x) +
              ",max_vel_x_backwards=" +
              std::to_string(max_vel_x_backwards) +
              ",max_vel_theta=" + std::to_string(max_vel_theta));
    }
    return configured;
  }

  void restoreTebDefaults(const std::string& label) {
    if (!teb_defaults_valid_) {
      return;
    }
    if (!configureTeb(teb_default_xy_tolerance_m_, teb_default_yaw_tolerance_rad_,
                      teb_default_max_vel_x_, teb_default_max_vel_x_backwards_,
                      teb_default_max_vel_theta_, label, false)) {
      ROS_WARN_STREAM("任务结束时未能恢复 TEB 原始配置：" << label);
    }
  }

  bool refreshActionLocalization(const RoutePoint& point) {
    publishStop();
    publishEvent("LOCALIZATION_REFRESH_START", point.label,
                 "requested_updates=" +
                     std::to_string(action_localization_refresh_count_));
    const double allowed = std::min(action_localization_refresh_timeout_s_,
                                    remainingRouteSeconds());
    if (!(allowed > 0.0)) {
      publishEvent("LOCALIZATION_REFRESH_END", point.label, "route_budget_expired");
      return false;
    }
    const ros::WallTime deadline =
        std::isfinite(allowed)
            ? ros::WallTime::now() + ros::WallDuration(allowed)
            : ros::WallTime();
    ros::WallRate rate(50.0);
    for (int index = 0; index < action_localization_refresh_count_; ++index) {
      const std::uint64_t previous_update_count = amcl_update_count_;
      std_srvs::Empty request;
      if (!amcl_nomotion_update_client_.call(request)) {
        publishEvent("LOCALIZATION_REFRESH_END", point.label,
                     "request_nomotion_update_failed");
        return false;
      }
      while (ros::ok() && ros::WallTime::now() < deadline &&
             amcl_update_count_ <= previous_update_count) {
        publishStop();
        ros::spinOnce();
        rate.sleep();
      }
      if (amcl_update_count_ <= previous_update_count) {
        publishEvent("LOCALIZATION_REFRESH_END", point.label,
                     "fresh_amcl_pose_timed_out");
        return false;
      }
      publishEvent("LOCALIZATION_REFRESH_SAMPLE", point.label,
                   "sample=" + std::to_string(index + 1) + "/" +
                       std::to_string(action_localization_refresh_count_) +
                       ",position_std_m=" + std::to_string(amcl_position_std_m_) +
                       ",yaw_std_deg=" +
                       std::to_string(amcl_yaw_std_rad_ * 57.29577951308232));
    }
    if (!verifyOrRelocalizeAgainstStaticMap(point.label)) {
      publishEvent("LOCALIZATION_REFRESH_END", point.label,
                   "scan_map_verification_failed");
      return false;
    }
    publishEvent("LOCALIZATION_REFRESH_END", point.label, "succeeded");
    return true;
  }

  bool verifyActionGoalPose(const Pose2D& map_goal, const RoutePoint& point) {
    Pose2D current_map_pose{};
    std::string localization_error;
    if (!localizationIsFresh(localization_error, &current_map_pose)) {
      publishEvent("ACTION_POSE_ERROR", point.label, "localization_invalid");
      ROS_ERROR_STREAM("Cannot verify the final simulated-action pose at " << point.label
                       << ": " << localization_error);
      return false;
    }

    const double position_error = std::hypot(
        current_map_pose.x - map_goal.x, current_map_pose.y - map_goal.y);
    const double yaw_error = std::fabs(normalizeYaw(current_map_pose.yaw - map_goal.yaw));
    const std::string details =
        "position_error_m=" + std::to_string(position_error) +
        ",yaw_error_deg=" +
        std::to_string(yaw_error * 57.29577951308232);
    if (position_error > point.position_tolerance_m ||
        yaw_error > point.yaw_tolerance_rad) {
      publishEvent("ACTION_POSE_ERROR", point.label, details);
      ROS_ERROR_STREAM("Simulated-action pose " << point.label
                       << " is outside the independent final-pose tolerance: position="
                       << position_error << " m (limit "
                       << point.position_tolerance_m << " m), yaw="
                       << yaw_error * 57.29577951308232 << " deg (limit "
                       << point.yaw_tolerance_rad * 57.29577951308232
                       << " deg). The simulated action will not start.");
      return false;
    }
    publishEvent("ACTION_POSE_VERIFIED", point.label, details);
    return true;
  }

  bool currentPoseWithinRouteTolerance(const RoutePoint& point,
                                       bool& pose_valid,
                                       std::string& details) {
    pose_valid = false;
    Pose2D current_map_pose{};
    std::string localization_error;
    if (!localizationIsFresh(localization_error, &current_map_pose)) {
      details = "localization_invalid=" + localization_error;
      return false;
    }
    pose_valid = true;

    const Pose2D map_goal = fieldToMap(point.pose);
    return poseWithinRouteTolerance(current_map_pose, map_goal, point, details);
  }

  bool poseWithinRouteTolerance(const Pose2D& current_map_pose,
                                const Pose2D& map_goal,
                                const RoutePoint& point,
                                std::string& details) const {
    const double position_error = std::hypot(
        current_map_pose.x - map_goal.x, current_map_pose.y - map_goal.y);
    const double yaw_error = point.has_yaw
                                 ? std::fabs(normalizeYaw(
                                       current_map_pose.yaw - map_goal.yaw))
                                 : 0.0;
    const bool within_tolerance =
        position_error <= point.position_tolerance_m &&
        (!point.has_yaw || yaw_error <= point.yaw_tolerance_rad);

    std::ostringstream stream;
    stream << "position_error_m=" << position_error
           << ",position_limit_m=" << point.position_tolerance_m
           << ",yaw_required=" << (point.has_yaw ? "true" : "false");
    if (point.has_yaw) {
      stream << ",yaw_error_deg=" << yaw_error * 57.29577951308232
             << ",yaw_limit_deg="
             << point.yaw_tolerance_rad * 57.29577951308232;
    }
    details = stream.str();
    return within_tolerance;
  }

  restaurant_navigation_safety::FootprintSpec precisionFootprint() const {
    return restaurant_navigation_safety::FootprintSpec{
        footprint_.radius_m,
        footprint_.safety_margin_m +
            motion_control_.precision_approach.safety.extra_clearance_m};
  }

  bool precisionScanMotionIsSafe(double linear_mps, std::string& error,
                                 bool& obstruction) {
    obstruction = false;
    const restaurant_route_config::PrecisionSafetyConfig& safety =
        motion_control_.precision_approach.safety;
    if (!scan_ || last_scan_received_wall_.isZero()) {
      error = "没有可用的 scan_filtered";
      return false;
    }
    const double scan_age_s =
        (ros::WallTime::now() - last_scan_received_wall_).toSec();
    if (!std::isfinite(scan_age_s) || scan_age_s < 0.0 ||
        scan_age_s > safety.scan_stale_timeout_s) {
      error = "scan_filtered 已陈旧 " + std::to_string(scan_age_s) + "s";
      return false;
    }
    geometry_msgs::TransformStamped transform_message;
    try {
      transform_message = tf_buffer_.lookupTransform(
          "base_footprint", scan_->header.frame_id,
          scan_->header.stamp.isZero() ? ros::Time(0) : scan_->header.stamp,
          ros::Duration(0.05));
    } catch (const tf2::TransformException& exception) {
      error = exception.what();
      return false;
    }
    tf2::Transform base_from_scan;
    tf2::fromMsg(transform_message.transform, base_from_scan);
    const restaurant_navigation_safety::FootprintSpec hard_footprint =
        precisionFootprint();
    if (!restaurant_navigation_safety::laserSweepIsClear(
            *scan_, base_from_scan, linear_mps,
            hard_footprint.radius_m + hard_footprint.safety_margin_m,
            safety.forward_lookahead_time_s,
            safety.forward_lookahead_min_m,
            safety.scan_range_m,
            safety.minimum_valid_scan_points, error)) {
      obstruction = error.find("扫掠圆内有障碍") != std::string::npos;
      return false;
    }
    return true;
  }

  bool failPrecisionMotion(const RoutePoint& point,
                           const std::string& phase,
                           const std::string& reason,
                           bool recoverable) {
    publishStop();
    last_move_failure_ = recoverable
                             ? MoveFailureKind::kRecoverableNavigation
                             : MoveFailureKind::kUnrecoverable;
    publishEvent("PRECISION_PHASE_END", point.label,
                 "phase=" + phase + ",failed=" + reason);
    publishEvent("NAV_END", point.label,
                 "mode=precision_approach,phase=" + phase +
                     ",failed=" + reason);
    ROS_ERROR_STREAM("精确进场 " << point.label << " 的 " << phase
                     << " 阶段失败：" << reason);
    return false;
  }

  bool precisionCurrentPoseIsSafe(const Pose2D& current_map,
                                  double linear_mps,
                                  std::string& error,
                                  bool& obstruction) {
    obstruction = false;
    if (!map_) {
      error = "静态地图不可用";
      return false;
    }
    if (!restaurant_navigation_safety::footprintIsClear(
            *map_, current_map, precisionFootprint(), occupied_threshold_,
            error)) {
      obstruction = true;
      return false;
    }
    return precisionScanMotionIsSafe(linear_mps, error, obstruction);
  }

  bool precisionOdomStepIsValid(const Pose2D& previous,
                                const Pose2D& current,
                                std::string& error) const {
    const restaurant_route_config::PrecisionSafetyConfig& safety =
        motion_control_.precision_approach.safety;
    const double distance =
        std::hypot(current.x - previous.x, current.y - previous.y);
    const double yaw_change =
        std::fabs(normalizeYaw(current.yaw - previous.yaw));
    if (!std::isfinite(distance) || !std::isfinite(yaw_change) ||
        distance > safety.odom_jump_threshold_m ||
        yaw_change > safety.odom_yaw_jump_threshold_rad) {
      error = "odom jump: distance=" + std::to_string(distance) +
              "m,yaw_deg=" +
              std::to_string(radiansToDegrees(yaw_change));
      return false;
    }
    error.clear();
    return true;
  }

  double effectivePrecisionPositionTolerance(const RoutePoint& point) const {
    return std::max(
        motion_control_.precision_approach.translation.completion_tolerance_m,
        point.position_tolerance_m);
  }

  double effectivePrecisionYawTolerance(const RoutePoint& point,
                                        const std::string& phase) const {
    const double controller_tolerance =
        motion_control_.precision_approach.rotation.tolerance_rad;
    return phase == "final_rotation"
               ? std::max(controller_tolerance, point.yaw_tolerance_rad)
               : controller_tolerance;
  }

  static double expectedRotationDuration(
      double angle_rad,
      const restaurant_route_config::PrecisionRotationConfig& rotation) {
    const double distance = std::fabs(angle_rad);
    const double acceleration_distance =
        rotation.max_angular_speed_rps * rotation.max_angular_speed_rps /
        rotation.max_angular_accel_rps2;
    double motion_s = 0.0;
    if (distance <= acceleration_distance) {
      motion_s = 2.0 * std::sqrt(
          distance / rotation.max_angular_accel_rps2);
    } else {
      motion_s =
          2.0 * rotation.max_angular_speed_rps /
              rotation.max_angular_accel_rps2 +
          (distance - acceleration_distance) /
              rotation.max_angular_speed_rps;
    }
    // 固定配置是最短保护时间；大角度旋转按速度和加速度自动延长。运动学时间
    // 乘 1.25 覆盖 P 控制末段减速，再留 1s 给 ROS 调度、制动和停车复核。
    return std::max(
        rotation.timeout_s, motion_s * 1.25 + rotation.settle_s + 1.0);
  }

  bool rotatePrecision(const RoutePoint& point,
                       double target_map_yaw,
                       const std::string& phase,
                       const ros::WallTime& point_deadline) {
    const restaurant_route_config::PrecisionApproachConfig& precision =
        motion_control_.precision_approach;
    const restaurant_route_config::PrecisionRotationConfig& rotation =
        precision.rotation;
    Pose2D initial_map{};
    std::string error;
    if (!localizationIsFresh(error, &initial_map)) {
      return failPrecisionMotion(
          point, phase, "localization_invalid:" + error,
          isRelocalizableLocalizationError(error));
    }
    const double completion_tolerance_rad =
        effectivePrecisionYawTolerance(point, phase);
    const double initial_yaw_error =
        normalizeYaw(target_map_yaw - initial_map.yaw);
    const double allowed_s = allowedPointMotionSeconds(
        expectedRotationDuration(initial_yaw_error, rotation), point_deadline);
    if (!(allowed_s > 0.0)) {
      const bool point_timeout = pointDeadlineExpired(point_deadline);
      return failPrecisionMotion(
          point, phase,
          point_timeout ? "point_timeout_expired" : "route_budget_expired",
          point_timeout);
    }
    Pose2D previous_odom{};
    if (!lookupBasePose(
            "odom_combined", previous_odom, error,
            precision.safety.odom_stale_timeout_s)) {
      return failPrecisionMotion(point, phase, "odom_invalid:" + error, false);
    }

    publishEvent(
        "PRECISION_PHASE_START", point.label,
        "phase=" + phase + ",target_yaw_deg=" +
            std::to_string(radiansToDegrees(target_map_yaw)) +
            ",initial_yaw_error_deg=" +
            std::to_string(radiansToDegrees(initial_yaw_error)) +
            ",completion_tolerance_deg=" +
            std::to_string(radiansToDegrees(completion_tolerance_rad)) +
            ",allowed_s=" + std::to_string(allowed_s) +
            ",forward_only=true");
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(allowed_s);
    ros::WallTime settled_since;
    double commanded_angular_rps = 0.0;
    double adaptive_min_angular_rps = rotation.min_angular_speed_rps;
    double best_abs_yaw_error = std::fabs(initial_yaw_error);
    Pose2D progress_reference_odom = previous_odom;
    ros::WallTime last_progress_wall = ros::WallTime::now();
    const double progress_threshold_rad = std::max(
        degreesToRadians(0.2), completion_tolerance_rad * 0.1);
    const double deadzone_probe_s = std::max(0.6, rotation.settle_s * 2.0);
    const double maximum_command_step =
        rotation.max_angular_accel_rps2 / precision.control_frequency_hz;
    ros::WallRate rate(precision.control_frequency_hz);
    while (ros::ok() && ros::WallTime::now() < deadline &&
           remainingPointSeconds(point_deadline) > 0.0 &&
           remainingRouteSeconds() > 0.0) {
      ros::spinOnce();
      Pose2D current_map{};
      if (!localizationIsFresh(error, &current_map)) {
        return failPrecisionMotion(
            point, phase, "localization_invalid:" + error,
            isRelocalizableLocalizationError(error));
      }
      Pose2D current_odom{};
      if (!lookupBasePose(
              "odom_combined", current_odom, error,
              precision.safety.odom_stale_timeout_s) ||
          !precisionOdomStepIsValid(previous_odom, current_odom, error)) {
        return failPrecisionMotion(point, phase, "odom_invalid:" + error, false);
      }
      previous_odom = current_odom;
      bool obstruction = false;
      if (!precisionCurrentPoseIsSafe(
              current_map, 0.0, error, obstruction)) {
        return failPrecisionMotion(
            point, phase, "safety_stop:" + error, obstruction);
      }

      const double yaw_error =
          normalizeYaw(target_map_yaw - current_map.yaw);
      const double abs_yaw_error = std::fabs(yaw_error);
      if (abs_yaw_error <= completion_tolerance_rad) {
        commanded_angular_rps = clampValue(
            0.0, commanded_angular_rps - maximum_command_step,
            commanded_angular_rps + maximum_command_step);
        if (std::fabs(commanded_angular_rps) <= 1e-6) {
          publishStop();
          if (settled_since.isZero()) {
            settled_since = ros::WallTime::now();
          }
          if ((ros::WallTime::now() - settled_since).toSec() >=
              rotation.settle_s) {
            publishEvent(
                "PRECISION_PHASE_END", point.label,
                "phase=" + phase + ",succeeded,yaw_error_deg=" +
                    std::to_string(radiansToDegrees(yaw_error)));
            return true;
          }
        } else {
          settled_since = ros::WallTime();
          geometry_msgs::Twist braking_command;
          braking_command.angular.z = commanded_angular_rps;
          cmd_vel_pub_.publish(braking_command);
        }
        rate.sleep();
        continue;
      }
      settled_since = ros::WallTime();

      const ros::WallTime now = ros::WallTime::now();
      if (best_abs_yaw_error - abs_yaw_error >= progress_threshold_rad) {
        best_abs_yaw_error = abs_yaw_error;
        progress_reference_odom = current_odom;
        last_progress_wall = now;
      } else if ((now - last_progress_wall).toSec() >= deadzone_probe_s) {
        const double odom_rotation = std::fabs(normalizeYaw(
            current_odom.yaw - progress_reference_odom.yaw));
        if (odom_rotation < progress_threshold_rad &&
            adaptive_min_angular_rps < rotation.max_angular_speed_rps) {
          const double previous_minimum = adaptive_min_angular_rps;
          adaptive_min_angular_rps = std::min(
              rotation.max_angular_speed_rps,
              std::max(
                  adaptive_min_angular_rps + 0.02,
                  adaptive_min_angular_rps * 1.25));
          publishEvent(
              "PRECISION_ROTATION_DEADZONE_BOOST", point.label,
              "phase=" + phase + ",yaw_error_deg=" +
                  std::to_string(radiansToDegrees(yaw_error)) +
                  ",odom_progress_deg=" +
                  std::to_string(radiansToDegrees(odom_rotation)) +
                  ",minimum_rps=" + std::to_string(previous_minimum) +
                  "->" + std::to_string(adaptive_min_angular_rps));
        }
        best_abs_yaw_error = abs_yaw_error;
        progress_reference_odom = current_odom;
        last_progress_wall = now;
      }

      double requested_angular_rps = clampValue(
          rotation.proportional_gain * yaw_error,
          -rotation.max_angular_speed_rps,
          rotation.max_angular_speed_rps);
      // 只要仍在允许误差外，就必须跨过实车最低有效转速；旧代码在 2~4°
      // 之间会发布约 0.077rad/s，wheel odom 完全不动却空等到超时。
      if (std::fabs(requested_angular_rps) < adaptive_min_angular_rps) {
        requested_angular_rps =
            std::copysign(adaptive_min_angular_rps, yaw_error);
      }
      commanded_angular_rps = clampValue(
          requested_angular_rps,
          commanded_angular_rps - maximum_command_step,
          commanded_angular_rps + maximum_command_step);
      geometry_msgs::Twist command;
      command.linear.x = 0.0;
      command.angular.z = commanded_angular_rps;
      cmd_vel_pub_.publish(command);
      rate.sleep();
    }
    publishStop();
    Pose2D final_map{};
    if (localizationIsFresh(error, &final_map)) {
      const double final_yaw_error =
          normalizeYaw(target_map_yaw - final_map.yaw);
      if (std::fabs(final_yaw_error) <= completion_tolerance_rad) {
        publishEvent(
            "PRECISION_PHASE_END", point.label,
            "phase=" + phase +
                ",succeeded_at_deadline,yaw_error_deg=" +
                std::to_string(radiansToDegrees(final_yaw_error)) +
                ",completion_tolerance_deg=" +
                std::to_string(radiansToDegrees(completion_tolerance_rad)));
        return true;
      }
    }
    return failPrecisionMotion(
        point, phase,
        pointDeadlineExpired(point_deadline) ? "point_timeout_expired"
                                             : "bounded_timeout",
        true);
  }

  bool translatePrecision(const RoutePoint& point,
                          const Pose2D& target_map,
                          double travel_heading_map,
                          const ros::WallTime& point_deadline) {
    const restaurant_route_config::PrecisionApproachConfig& precision =
        motion_control_.precision_approach;
    const restaurant_route_config::PrecisionTranslationConfig& translation =
        precision.translation;
    Pose2D start_map{};
    std::string error;
    if (!localizationIsFresh(error, &start_map)) {
      return failPrecisionMotion(
          point, "forward_translation",
          "localization_invalid:" + error,
          isRelocalizableLocalizationError(error));
    }
    const double target_dx = target_map.x - start_map.x;
    const double target_dy = target_map.y - start_map.y;
    const double segment_distance = std::hypot(target_dx, target_dy);
    if (!std::isfinite(segment_distance)) {
      return failPrecisionMotion(
          point, "forward_translation",
          "segment_distance_is_not_finite", false);
    }
    if (!map_) {
      return failPrecisionMotion(
          point, "forward_translation", "static_map_unavailable", false);
    }
    if (!restaurant_navigation_safety::straightPathIsClear(
            *map_, start_map, travel_heading_map, segment_distance,
            precision.safety.static_path_step_m, precisionFootprint(),
            occupied_threshold_, error)) {
      return failPrecisionMotion(
          point, "forward_translation",
          "static_path_blocked:" + error, true);
    }

    Pose2D start_odom{};
    if (!lookupBasePose(
            "odom_combined", start_odom, error,
            precision.safety.odom_stale_timeout_s)) {
      return failPrecisionMotion(
          point, "forward_translation", "odom_invalid:" + error, false);
    }
    Pose2D previous_odom = start_odom;
    const double completion_tolerance_m =
        effectivePrecisionPositionTolerance(point);
    const double expected_s =
        segment_distance / translation.max_linear_speed_mps;
    const double allowed_s = allowedPointMotionSeconds(
        expected_s * translation.timeout_scale +
            translation.timeout_margin_s,
        point_deadline);
    if (!(allowed_s > 0.0)) {
      const bool point_timeout = pointDeadlineExpired(point_deadline);
      return failPrecisionMotion(
          point, "forward_translation",
          point_timeout ? "point_timeout_expired" : "route_budget_expired",
          point_timeout);
    }
    publishEvent(
        "PRECISION_PHASE_START", point.label,
        "phase=forward_translation,distance_m=" +
            std::to_string(segment_distance) +
            ",max_linear_speed_mps=" +
            std::to_string(translation.max_linear_speed_mps) +
            ",completion_tolerance_m=" +
            std::to_string(completion_tolerance_m) +
            ",forward_only=true");

    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(allowed_s);
    const double maximum_command_step =
        translation.max_linear_accel_mps2 /
        precision.control_frequency_hz;
    const double maximum_angular_command_step =
        precision.rotation.max_angular_accel_rps2 /
        precision.control_frequency_hz;
    double commanded_linear_mps = 0.0;
    double commanded_angular_rps = 0.0;
    ros::WallRate rate(precision.control_frequency_hz);
    while (ros::ok() && ros::WallTime::now() < deadline &&
           remainingPointSeconds(point_deadline) > 0.0 &&
           remainingRouteSeconds() > 0.0) {
      ros::spinOnce();
      Pose2D current_map{};
      if (!localizationIsFresh(error, &current_map)) {
        return failPrecisionMotion(
            point, "forward_translation",
            "localization_invalid:" + error,
            isRelocalizableLocalizationError(error));
      }
      Pose2D current_odom{};
      if (!lookupBasePose(
              "odom_combined", current_odom, error,
              precision.safety.odom_stale_timeout_s) ||
          !precisionOdomStepIsValid(previous_odom, current_odom, error)) {
        return failPrecisionMotion(
            point, "forward_translation", "odom_invalid:" + error, false);
      }
      previous_odom = current_odom;

      const double odom_dx = current_odom.x - start_odom.x;
      const double odom_dy = current_odom.y - start_odom.y;
      const double odom_progress =
          odom_dx * std::cos(start_odom.yaw) +
          odom_dy * std::sin(start_odom.yaw);
      const double odom_lateral =
          -odom_dx * std::sin(start_odom.yaw) +
          odom_dy * std::cos(start_odom.yaw);
      if (!std::isfinite(odom_progress) || !std::isfinite(odom_lateral) ||
          odom_progress < -0.02 ||
          std::fabs(odom_lateral) > translation.lateral_abort_m) {
        return failPrecisionMotion(
            point, "forward_translation",
            "odom_deviation:progress_m=" + std::to_string(odom_progress) +
                ",lateral_m=" + std::to_string(odom_lateral), true);
      }

      const double remaining_dx = target_map.x - current_map.x;
      const double remaining_dy = target_map.y - current_map.y;
      const double remaining_distance =
          std::hypot(remaining_dx, remaining_dy);
      const double remaining_along =
          remaining_dx * std::cos(travel_heading_map) +
          remaining_dy * std::sin(travel_heading_map);
      const double map_lateral =
          -remaining_dx * std::sin(travel_heading_map) +
          remaining_dy * std::cos(travel_heading_map);
      if (remaining_distance <= completion_tolerance_m) {
        publishStop();
        publishEvent(
            "PRECISION_PHASE_END", point.label,
            "phase=forward_translation,succeeded,position_error_m=" +
                std::to_string(remaining_distance) +
                ",commanded_reverse=false");
        return true;
      }
      if (!std::isfinite(remaining_along) ||
          remaining_along < -completion_tolerance_m ||
          std::fabs(map_lateral) > translation.lateral_abort_m) {
        return failPrecisionMotion(
            point, "forward_translation",
            "map_deviation:remaining_m=" +
                std::to_string(remaining_along) +
                ",lateral_m=" + std::to_string(map_lateral), true);
      }
      const double heading_error =
          normalizeYaw(travel_heading_map - current_map.yaw);
      if (std::fabs(heading_error) > translation.heading_abort_rad) {
        return failPrecisionMotion(
            point, "forward_translation",
            "heading_error_deg=" +
                std::to_string(radiansToDegrees(heading_error)), true);
      }

      const double lookahead_distance = std::min(
          std::max(
              commanded_linear_mps *
                  precision.safety.forward_lookahead_time_s,
              precision.safety.forward_lookahead_min_m),
          std::max(0.0, remaining_along));
      if (!map_) {
        return failPrecisionMotion(
            point, "forward_translation", "static_map_unavailable", false);
      }
      if (!restaurant_navigation_safety::straightPathIsClear(
              *map_, current_map, travel_heading_map, lookahead_distance,
              precision.safety.static_path_step_m, precisionFootprint(),
              occupied_threshold_, error)) {
        return failPrecisionMotion(
            point, "forward_translation",
            "static_lookahead_blocked:" + error, true);
      }
      bool obstruction = false;
      if (!precisionScanMotionIsSafe(
              commanded_linear_mps, error, obstruction)) {
        return failPrecisionMotion(
            point, "forward_translation",
            "safety_stop:" + error, obstruction);
      }

      const double requested_linear_mps = std::min(
          translation.max_linear_speed_mps,
          std::max(
              translation.min_linear_speed_mps,
              translation.proportional_gain * remaining_along));
      commanded_linear_mps = clampValue(
          requested_linear_mps,
          commanded_linear_mps - maximum_command_step,
          commanded_linear_mps + maximum_command_step);
      const double requested_angular_rps = clampValue(
          translation.heading_gain * heading_error,
          -translation.max_heading_correction_rps,
          translation.max_heading_correction_rps);
      commanded_angular_rps = clampValue(
          requested_angular_rps,
          commanded_angular_rps - maximum_angular_command_step,
          commanded_angular_rps + maximum_angular_command_step);
      geometry_msgs::Twist command;
      command.linear.x = std::max(0.0, commanded_linear_mps);
      command.angular.z = commanded_angular_rps;
      cmd_vel_pub_.publish(command);
      rate.sleep();
    }
    publishStop();
    Pose2D final_map{};
    if (localizationIsFresh(error, &final_map)) {
      const double final_position_error = std::hypot(
          target_map.x - final_map.x, target_map.y - final_map.y);
      if (final_position_error <= completion_tolerance_m) {
        publishEvent(
            "PRECISION_PHASE_END", point.label,
            "phase=forward_translation,succeeded_at_deadline,position_error_m=" +
                std::to_string(final_position_error) +
                ",completion_tolerance_m=" +
                std::to_string(completion_tolerance_m) +
                ",commanded_reverse=false");
        return true;
      }
    }
    return failPrecisionMotion(
        point, "forward_translation",
        pointDeadlineExpired(point_deadline) ? "point_timeout_expired"
                                             : "bounded_timeout",
        true);
  }

  bool movePrecision(const RoutePoint& point,
                     bool verify_action_pose = false) {
    last_move_failure_ = MoveFailureKind::kNone;
    const ros::WallTime point_deadline =
        point.timeout_s > 0.0
            ? ros::WallTime::now() + ros::WallDuration(point.timeout_s)
            : ros::WallTime();
    move_base_.cancelAllGoals();
    publishStop();
    publishEvent(
        "NAV_START", point.label,
        "mode=precision_approach,executor=rotate_straight_rotate,"
        "forward_only=true,point_timeout_s=" +
            (point.timeout_s > 0.0 ? std::to_string(point.timeout_s)
                                   : std::string("unlimited")));
    if (!point.has_yaw) {
      return failPrecisionMotion(
          point, "preflight", "target_yaw_missing", false);
    }

    const Pose2D target_map = fieldToMap(point.pose);
    Pose2D current_map{};
    std::string error;
    if (!localizationIsFresh(error, &current_map)) {
      return failPrecisionMotion(
          point, "preflight", "localization_invalid:" + error,
          isRelocalizableLocalizationError(error));
    }
    double dx = target_map.x - current_map.x;
    double dy = target_map.y - current_map.y;
    double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance)) {
      return failPrecisionMotion(
          point, "preflight", "segment_distance_is_not_finite", false);
    }

    const double completion_tolerance_m =
        effectivePrecisionPositionTolerance(point);
    if (distance > completion_tolerance_m) {
      double travel_heading = std::atan2(dy, dx);
      if (!map_) {
        return failPrecisionMotion(
            point, "preflight", "static_map_unavailable", false);
      }
      if (!restaurant_navigation_safety::straightPathIsClear(
              *map_, current_map, travel_heading, distance,
              motion_control_.precision_approach.safety.static_path_step_m,
              precisionFootprint(), occupied_threshold_, error)) {
        return failPrecisionMotion(
            point, "preflight", "static_path_blocked:" + error, true);
      }
      const double direct_correction_limit_rad = std::min(
          motion_control_.precision_approach.translation.heading_abort_rad,
          motion_control_.precision_approach.rotation.tolerance_rad * 2.5);
      const double initial_heading_error = std::fabs(
          normalizeYaw(travel_heading - current_map.yaw));
      if (initial_heading_error <= direct_correction_limit_rad) {
        publishEvent(
            "PRECISION_PHASE_END", point.label,
            "phase=initial_rotation,skipped_to_forward_correction,yaw_error_deg=" +
                std::to_string(radiansToDegrees(initial_heading_error)) +
                ",correction_limit_deg=" +
                std::to_string(radiansToDegrees(direct_correction_limit_rad)));
      } else if (!rotatePrecision(
                     point, travel_heading, "initial_rotation",
                     point_deadline)) {
        return false;
      }
      if (!localizationIsFresh(error, &current_map)) {
        return failPrecisionMotion(
            point, "initial_rotation",
            "post_rotation_localization_invalid:" + error,
            isRelocalizableLocalizationError(error));
      }
      dx = target_map.x - current_map.x;
      dy = target_map.y - current_map.y;
      distance = std::hypot(dx, dy);
      if (distance > completion_tolerance_m) {
        const double refined_heading = std::atan2(dy, dx);
        const double refined_heading_error = std::fabs(
            normalizeYaw(refined_heading - current_map.yaw));
        if (refined_heading_error > direct_correction_limit_rad) {
          if (!rotatePrecision(
                  point, refined_heading, "initial_rotation_refine",
                  point_deadline)) {
            return false;
          }
        } else if (refined_heading_error >
                   motion_control_.precision_approach.rotation.tolerance_rad) {
          publishEvent(
              "PRECISION_PHASE_END", point.label,
              "phase=initial_rotation_refine,skipped_to_forward_correction,"
              "yaw_error_deg=" +
                  std::to_string(radiansToDegrees(refined_heading_error)));
        }
        travel_heading = refined_heading;
        if (!translatePrecision(
                point, target_map, travel_heading, point_deadline)) {
          return false;
        }
      }
    }
    if (!rotatePrecision(
            point, target_map.yaw, "final_rotation", point_deadline)) {
      return false;
    }

    if (verify_action_pose) {
      publishEvent("ACTION_POSE_SETTLE", point.label,
                   "duration_s=" + std::to_string(action_goal_settle_s_));
      if (!holdStopped(
              point.label, "precision_action_pose_settle",
              action_goal_settle_s_) ||
          !refreshActionLocalization(point) ||
          !verifyActionGoalPose(target_map, point)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishEvent(
            "NAV_END", point.label,
            "mode=precision_approach,action_pose_verification_failed");
        return false;
      }
    }
    last_move_failure_ = MoveFailureKind::kNone;
    publishEvent(
        "NAV_END", point.label,
        "succeeded,mode=precision_approach,commanded_reverse=false");
    return true;
  }

  bool executeMotionMode(const RoutePoint& point,
                         bool verify_action_pose = false) {
    if (point.motion_mode == "precision_approach") {
      return movePrecision(point, verify_action_pose);
    }
    return point.has_yaw
               ? moveTo(point.pose, point, verify_action_pose)
               : moveTransit(point);
  }

  bool moveTo(const Pose2D& field_pose, const RoutePoint& point,
               bool verify_action_pose = false) {
    const std::string& label = point.label;
    last_move_failure_ = MoveFailureKind::kNone;
    const double configured_timeout =
        point.timeout_s > 0.0
            ? point.timeout_s
            : std::numeric_limits<double>::infinity();
    const double remaining = remainingRouteSeconds();
    const double allowed = std::min(configured_timeout, remaining);
    if (!(allowed > 0.0)) {
      last_move_failure_ = MoveFailureKind::kUnrecoverable;
      publishEvent("NAV_END", label, "route_budget_expired");
      ROS_ERROR_STREAM("Route time budget expired before " << label << ".");
      return false;
    }
    if (!configureTebForPoint(point)) {
      last_move_failure_ = MoveFailureKind::kUnrecoverable;
      publishEvent("NAV_END", label, "teb_point_configuration_failed");
      return false;
    }

    const Pose2D map_pose = fieldToMap(field_pose);
    move_base_msgs::MoveBaseGoal goal;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, map_pose.yaw);
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = map_pose.x;
    goal.target_pose.pose.position.y = map_pose.y;
    goal.target_pose.pose.orientation = tf2::toMsg(orientation);

    std::string initial_localization_error;
    Pose2D initial_map_pose{};
    if (!localizationIsFresh(initial_localization_error, &initial_map_pose)) {
      const bool relocalizable_jump =
          initial_localization_error.find("localization jump:") == 0;
      last_move_failure_ = relocalizable_jump
                               ? MoveFailureKind::kRecoverableNavigation
                               : MoveFailureKind::kUnrecoverable;
      publishStop();
      publishEvent("NAV_END", label,
                   relocalizable_jump
                       ? "initial_localization_jump_recovery"
                       : "initial_localization_stale");
      ROS_ERROR_STREAM("Refusing to send goal " << label
                       << " because initial localization is invalid: "
                       << initial_localization_error);
      return false;
    }
    const double initial_position_error =
        std::hypot(initial_map_pose.x - map_pose.x,
                   initial_map_pose.y - map_pose.y);
    bool approach_limited = false;

    ROS_INFO_STREAM("Navigating to " << label << " at field pose (" << field_pose.x << ", "
                    << field_pose.y << ", yaw=" << field_pose.yaw << "), map pose ("
                    << map_pose.x << ", " << map_pose.y << ", yaw=" << map_pose.yaw << ").");
    publishEvent(
        "NAV_START", label,
        "move_base,point_timeout_s=" +
            (point.timeout_s > 0.0 ? std::to_string(point.timeout_s)
                                   : std::string("unlimited")) +
            ",initial_position_error_m=" +
            std::to_string(initial_position_error));
    // 短距离普通目标可能在第一次 0.1 秒 action 轮询前就完成。发送目标前
    // 先按当前真实定位判断是否已经进入末段，避免这一类目标绕过减速。
    if (initial_position_error <= approach_slowdown_distance_m_) {
      if (!configureTebForApproach(point)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishStop();
        publishEvent("NAV_END", label,
                     "teb_initial_approach_configuration_failed");
        return false;
      }
      approach_limited = true;
    }
    move_base_.sendGoal(goal);
    // timeout_s=0 且整场时限也关闭时，allowed 为正无穷。不要把无穷值传给
    // ros::WallDuration；零 WallTime 明确表示“不设点级总截止时间”。
    const ros::WallTime deadline =
        std::isfinite(allowed)
            ? ros::WallTime::now() + ros::WallDuration(allowed)
            : ros::WallTime();
    ros::WallTime last_progress_wall = ros::WallTime::now();
    double best_position_error = std::numeric_limits<double>::infinity();
    double best_yaw_error = std::numeric_limits<double>::infinity();
    bool finished = false;
    bool accepted_by_tolerance = false;
    while (ros::ok() &&
           (deadline.isZero() || ros::WallTime::now() < deadline)) {
      if (move_base_.waitForResult(ros::Duration(0.1))) {
        finished = true;
        break;
      }
      std::string localization_error;
      Pose2D current_map_pose{};
      if (!localizationIsFresh(localization_error, &current_map_pose)) {
        const bool relocalizable_jump =
            localization_error.find("localization jump:") == 0;
        last_move_failure_ = relocalizable_jump
                                 ? MoveFailureKind::kRecoverableNavigation
                                 : MoveFailureKind::kUnrecoverable;
        move_base_.cancelGoal();
        publishStop();
        publishEvent("NAV_END", label,
                     relocalizable_jump ? "localization_jump_recovery"
                                        : "localization_stale");
        ROS_ERROR_STREAM("Stopped while navigating to " << label
                         << " because localization is stale: " << localization_error);
        return false;
      }
      const double position_error = std::hypot(
          current_map_pose.x - map_pose.x, current_map_pose.y - map_pose.y);
      if (!approach_limited &&
          position_error <= approach_slowdown_distance_m_) {
        if (!configureTebForApproach(point)) {
          last_move_failure_ = MoveFailureKind::kUnrecoverable;
          move_base_.cancelGoal();
          publishStop();
          publishEvent("NAV_END", label,
                       "teb_approach_configuration_failed");
          return false;
        }
        approach_limited = true;
      }
      std::string tolerance_details;
      if (poseWithinRouteTolerance(
              current_map_pose, map_pose, point, tolerance_details)) {
        accepted_by_tolerance = true;
        move_base_.cancelGoal();
        publishStop();
        publishEvent(
            "NAV_GOAL_TOLERANCE_ACCEPTED", label,
            "stage=active_goal," + tolerance_details);
        break;
      }
      if (localization_recovery_config_.enabled) {
        const double yaw_error = std::fabs(
            normalizeYaw(current_map_pose.yaw - map_pose.yaw));
        const bool position_progress =
            !std::isfinite(best_position_error) ||
            position_error <= best_position_error -
                                  localization_recovery_config_.stall_progress_m;
        const bool yaw_progress =
            point.has_yaw &&
            position_error <= std::max(0.25, point.position_tolerance_m * 2.0) &&
            (!std::isfinite(best_yaw_error) ||
             yaw_error <= best_yaw_error -
                              localization_recovery_config_.stall_progress_yaw_rad);
        if (position_progress || yaw_progress) {
          best_position_error = std::min(best_position_error, position_error);
          best_yaw_error = std::min(best_yaw_error, yaw_error);
          last_progress_wall = ros::WallTime::now();
        }
        if ((ros::WallTime::now() - last_progress_wall).toSec() >=
            localization_recovery_config_.stall_timeout_s) {
          last_move_failure_ = MoveFailureKind::kRecoverableNavigation;
          move_base_.cancelGoal();
          publishStop();
          publishEvent(
              "NAV_STALL_DETECTED", label,
              "position_error_m=" + std::to_string(position_error) +
                  ",yaw_error_deg=" +
                  std::to_string(yaw_error * 57.29577951308232) +
                  ",no_progress_s=" +
                  std::to_string(
                      localization_recovery_config_.stall_timeout_s));
          return false;
        }
      }
    }
    if (!finished && !accepted_by_tolerance) {
      bool pose_valid = false;
      std::string tolerance_details;
      if (currentPoseWithinRouteTolerance(
              point, pose_valid, tolerance_details)) {
        accepted_by_tolerance = true;
        move_base_.cancelGoal();
        publishStop();
        publishEvent(
            "NAV_GOAL_TOLERANCE_ACCEPTED", label,
            "stage=deadline_final_check," + tolerance_details);
      }
    }
    if (!finished && !accepted_by_tolerance) {
      const bool route_budget_expired = !(remainingRouteSeconds() > 0.0);
      last_move_failure_ = route_budget_expired
                               ? MoveFailureKind::kUnrecoverable
                               : MoveFailureKind::kRecoverableNavigation;
      move_base_.cancelGoal();
      publishStop();
      publishEvent("NAV_END", label,
                   route_budget_expired ? "route_budget_expired"
                                        : "point_timeout_expired");
      ROS_ERROR_STREAM(
          (route_budget_expired ? "Route budget expired while navigating to "
                                : "Point arrival timeout expired while navigating to ")
          << label << ".");
      return false;
    }
    publishStop();
    if (!accepted_by_tolerance &&
        move_base_.getState() != actionlib::SimpleClientGoalState::SUCCEEDED) {
      bool pose_valid = false;
      std::string tolerance_details;
      if (currentPoseWithinRouteTolerance(
              point, pose_valid, tolerance_details)) {
        accepted_by_tolerance = true;
        publishEvent(
            "NAV_GOAL_TOLERANCE_ACCEPTED", label,
            "stage=terminal_state_final_check,state=" +
                move_base_.getState().toString() + "," + tolerance_details);
      }
    }
    if (!accepted_by_tolerance &&
        move_base_.getState() != actionlib::SimpleClientGoalState::SUCCEEDED) {
      last_move_failure_ =
          move_base_.getState() == actionlib::SimpleClientGoalState::ABORTED
              ? MoveFailureKind::kRecoverableNavigation
              : MoveFailureKind::kUnrecoverable;
      publishEvent("NAV_END", label,
                   "failed:" + move_base_.getState().toString());
      ROS_ERROR_STREAM("move_base failed at " << label << ": "
                       << move_base_.getState().toString());
      return false;
    }
    if (verify_action_pose) {
      publishEvent("ACTION_POSE_SETTLE", label,
                   "duration_s=" + std::to_string(action_goal_settle_s_));
      if (!holdStopped(label, "action_pose_settle", action_goal_settle_s_) ||
          !refreshActionLocalization(point) ||
          !verifyActionGoalPose(map_pose, point)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishEvent("NAV_END", label, "action_pose_verification_failed");
        return false;
      }
    }
    publishEvent("NAV_END", label, "succeeded");
    return true;
  }

  bool refreshNavigationForRecovery(const std::string& label) {
    move_base_.cancelAllGoals();
    publishStop();
    if (!verifyOrRelocalizeAgainstStaticMap(label)) {
      publishEvent("NAV_RECOVERY_REFRESH", label,
                   "scan_map_localization_unsafe");
      return false;
    }
    std_srvs::Empty clear_request;
    const ros::WallTime started = ros::WallTime::now();
    if (!clear_costmaps_client_.call(clear_request)) {
      publishEvent("NAV_RECOVERY_REFRESH", label, "clear_costmaps_failed");
      return false;
    }
    const double allowed = std::min(navigation_failure_refresh_timeout_s_,
                                    remainingRouteSeconds());
    if (!(allowed > 0.0)) {
      publishEvent("NAV_RECOVERY_REFRESH", label, "route_budget_expired");
      return false;
    }
    const ros::WallTime deadline = started + ros::WallDuration(allowed);
    ros::WallTime fresh_scan_time;
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publishStop();
      ros::spinOnce();
      if (fresh_scan_time.isZero() && last_scan_received_wall_ > started) {
        fresh_scan_time = last_scan_received_wall_;
      }
      if (!fresh_scan_time.isZero() &&
          (ros::WallTime::now() - fresh_scan_time).toSec() >= 0.35) {
        std::string localization_error;
        if (!localizationIsFresh(localization_error)) {
          publishEvent("NAV_RECOVERY_REFRESH", label, "localization_invalid");
          return false;
        }
        publishEvent("NAV_RECOVERY_REFRESH", label,
                     "fresh_scan_and_costmap_processing_cycles");
        return true;
      }
      rate.sleep();
    }
    publishStop();
    publishEvent("NAV_RECOVERY_REFRESH", label, "fresh_scan_timeout");
    return false;
  }

  bool backtrackToEarlierRoutePoint(std::size_t failed_index,
                                    int first_offset) {
    const int maximum_offset = std::min<int>(
        navigation_failure_max_backtrack_points_,
        static_cast<int>(failed_index));
    for (int offset = std::max(1, first_offset);
         offset <= maximum_offset; ++offset) {
      const RoutePoint& configured_anchor = route_points_[failed_index - offset];
      Pose2D current_map{};
      std::string localization_error;
      if (!localizationIsFresh(localization_error, &current_map)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        return false;
      }
      const Pose2D current_field = mapToField(current_map);
      const double dx = configured_anchor.pose.x - current_field.x;
      const double dy = configured_anchor.pose.y - current_field.y;
      if (std::hypot(dx, dy) <=
          std::max(0.03, configured_anchor.position_tolerance_m)) {
        publishEvent("NAV_RECOVERY_BACKTRACK_END", route_points_[failed_index].label,
                     "already_at=" + configured_anchor.label);
        last_move_failure_ = MoveFailureKind::kNone;
        return true;
      }

      RoutePoint recovery_anchor = configured_anchor;
      recovery_anchor.operation.clear();
      recovery_anchor.label = "recovery_to_" + configured_anchor.label;
      recovery_anchor.position_tolerance_m = std::max(
          0.06, configured_anchor.position_tolerance_m);
      recovery_anchor.yaw_tolerance_rad = std::max(
          0.3490658503988659, configured_anchor.yaw_tolerance_rad);
      Pose2D recovery_pose = configured_anchor.pose;
      recovery_pose.yaw = std::atan2(dy, dx);
      publishEvent("NAV_RECOVERY_BACKTRACK_START",
                   route_points_[failed_index].label,
                   "target=" + configured_anchor.label +
                       ",offset=" + std::to_string(offset));
      if (moveTo(recovery_pose, recovery_anchor)) {
        publishEvent("NAV_RECOVERY_BACKTRACK_END",
                     route_points_[failed_index].label,
                     "reached=" + configured_anchor.label);
        return true;
      }
      publishEvent("NAV_RECOVERY_BACKTRACK_END",
                   route_points_[failed_index].label,
                   "failed=" + configured_anchor.label);
      if (last_move_failure_ != MoveFailureKind::kRecoverableNavigation ||
          !refreshNavigationForRecovery(route_points_[failed_index].label)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        return false;
      }
    }
    return false;
  }

  RouteNavigationResult navigateRoutePointWithRecovery(std::size_t index) {
    const RoutePoint& current = route_points_[index];
    int same_goal_retry = 0;
    int backtrack_cycle = 0;
    int arrival_relocalizations = 0;
    while (ros::ok()) {
      const bool moved = executeMotionMode(
          current, !current.operation.empty());
      if (moved) {
        if (current.operation.empty()) {
          restaurant_localization::VerificationResult arrival_result =
              restaurant_localization::VerificationResult::kUnsafe;
          if (!verifyOrRelocalizeAgainstStaticMap(
                  current.label + "_arrival", &arrival_result)) {
            last_move_failure_ = MoveFailureKind::kUnrecoverable;
            return RouteNavigationResult::kUnsafeStop;
          }
          if (arrival_result ==
              restaurant_localization::VerificationResult::kRelocalized) {
            ++arrival_relocalizations;
            if (arrival_relocalizations == 1) {
              publishEvent(
                  "NAV_ARRIVAL_RELOCALIZED", current.label,
                  "verified_corrections=1,action=repeat_goal");
              continue;
            }
            if (arrival_relocalizations == 2) {
              bool corrected_pose_valid = false;
              std::string tolerance_details;
              if (currentPoseWithinRouteTolerance(
                      current, corrected_pose_valid, tolerance_details)) {
                publishEvent(
                    "NAV_ARRIVAL_RELOCALIZATION_ACCEPTED", current.label,
                    "verified_corrections=2,action=continue_route," +
                        tolerance_details);
                ROS_WARN_STREAM(
                    "点 " << current.label
                            << " 第二次到站定位修正已通过 scan-map 验收，且修正后仍在"
                               "该点容差内；更新锚点后继续路线。"
                            << tolerance_details);
                return RouteNavigationResult::kReached;
              }
              if (!corrected_pose_valid) {
                last_move_failure_ = MoveFailureKind::kUnrecoverable;
                publishEvent("AUTO_SAFE_STOP", current.label,
                             "post_relocalization_pose_invalid:" +
                                 tolerance_details);
                return RouteNavigationResult::kUnsafeStop;
              }
              publishEvent(
                  "NAV_ARRIVAL_RELOCALIZED", current.label,
                  "verified_corrections=2,action=repeat_goal," +
                      tolerance_details);
              continue;
            }
            last_move_failure_ = MoveFailureKind::kUnrecoverable;
            publishEvent(
                "NAV_ARRIVAL_RELOCALIZED", current.label,
                "verified_corrections=" +
                    std::to_string(arrival_relocalizations) +
                    ",action=safe_stop_limit_exceeded");
            publishEvent("AUTO_SAFE_STOP", current.label,
                         "arrival_relocalization_limit_exceeded");
            return RouteNavigationResult::kUnsafeStop;
          }
        }
        return RouteNavigationResult::kReached;
      }
      if (last_move_failure_ != MoveFailureKind::kRecoverableNavigation) {
        return RouteNavigationResult::kUnsafeStop;
      }
      if (!(remainingRouteSeconds() > 0.0)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        return RouteNavigationResult::kUnsafeStop;
      }
      publishEvent("NAV_RECOVERY_START", current.label,
                   "same_goal_retry=" + std::to_string(same_goal_retry) +
                       ",backtrack_cycle=" + std::to_string(backtrack_cycle));
      // 任意可恢复导航失败都先立即取消目标、持续零速并做 scan-map 复核。
      // 这样即使 same_goal_retries 被调成 0，也不会绕过当前位姿重定位而先倒车。
      publishEvent("LOCAL_RELOCALIZATION_TRIGGER", current.label,
                   "recoverable_navigation_failure,action=cancel_stop_verify");
      if (!refreshNavigationForRecovery(current.label)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        return RouteNavigationResult::kUnsafeStop;
      }
      if (same_goal_retry < navigation_failure_same_goal_retries_) {
        ++same_goal_retry;
        publishEvent("NAV_RECOVERY_RETRY", current.label,
                     "same_goal_attempt=" + std::to_string(same_goal_retry) + "/" +
                         std::to_string(navigation_failure_same_goal_retries_));
        continue;
      }

      same_goal_retry = 0;
      if (backtrack_cycle < navigation_failure_backtrack_cycles_) {
        ++backtrack_cycle;
        if (backtrackToEarlierRoutePoint(
                index, std::min(backtrack_cycle,
                                navigation_failure_max_backtrack_points_))) {
          if (!refreshNavigationForRecovery(current.label)) {
            last_move_failure_ = MoveFailureKind::kUnrecoverable;
            return RouteNavigationResult::kUnsafeStop;
          }
          publishEvent("NAV_RECOVERY_RETRY", current.label,
                       "after_backtrack_cycle=" + std::to_string(backtrack_cycle));
          continue;
        }
        if (last_move_failure_ != MoveFailureKind::kRecoverableNavigation) {
          return RouteNavigationResult::kUnsafeStop;
        }
      }

      publishEvent("NAV_RECOVERY_EXHAUSTED", current.label,
                   "bounded_retries_exhausted");
      if (!refreshNavigationForRecovery(current.label)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        return RouteNavigationResult::kUnsafeStop;
      }
      if (index + 1 == route_points_.size()) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishEvent("AUTO_SAFE_STOP", current.label,
                     "final_home_goal_cannot_be_skipped");
        return RouteNavigationResult::kUnsafeStop;
      }
      last_move_failure_ = MoveFailureKind::kNone;
      publishEvent("AUTO_ROUTE_SKIP", current.label,
                   "localization_verified_but_goal_unreachable");
      return RouteNavigationResult::kSkipped;
    }
    last_move_failure_ = MoveFailureKind::kUnrecoverable;
    return RouteNavigationResult::kUnsafeStop;
  }

  bool moveTransit(const RoutePoint& target) {
    const Pose2D& target_field_pose = target.pose;
    const std::string& label = target.label;
    Pose2D path_aligned_pose = target_field_pose;
    Pose2D current_map_pose{};
    std::string localization_error;
    if (!localizationIsFresh(localization_error, &current_map_pose)) {
      last_move_failure_ = isRelocalizableLocalizationError(localization_error)
                               ? MoveFailureKind::kRecoverableNavigation
                               : MoveFailureKind::kUnrecoverable;
      publishEvent("NAV_END", label,
                   "transit_heading_localization_invalid:" +
                       localization_error);
      return false;
    }
    const Pose2D current_field_pose = mapToField(current_map_pose);
    const double dx = target_field_pose.x - current_field_pose.x;
    const double dy = target_field_pose.y - current_field_pose.y;
    if (std::hypot(dx, dy) < 1e-6) {
      path_aligned_pose.yaw = current_field_pose.yaw;
    } else {
      path_aligned_pose.yaw = std::atan2(dy, dx);
    }
    ROS_INFO_STREAM("Transit point " << label << " uses path-aligned yaw="
                    << path_aligned_pose.yaw << " rad; configured yaw is ignored.");
    return moveTo(path_aligned_pose, target);
  }

  bool holdStopped(const std::string& point, const std::string& action, double duration_s) {
    if (remainingRouteSeconds() < duration_s) {
      publishEvent("ACTION_END", point, action + ":route_budget_expired");
      ROS_ERROR_STREAM("Route time budget cannot fit " << point << " " << action << ".");
      return false;
    }
    publishEvent("ACTION_START", point, action);
    ROS_INFO_STREAM("Simulating " << point << " " << action << " while stopped for " << duration_s
                    << " second(s).");
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(duration_s);
    ros::WallRate rate(20.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publishStop();
      ros::spinOnce();
      rate.sleep();
    }
    publishStop();
    publishEvent("ACTION_END", point, ros::ok() ? action + ":succeeded" : action + ":interrupted");
    return ros::ok();
  }

  void publishEvent(const std::string& event_type, const std::string& point,
                    const std::string& action) const {
    std_msgs::String event;
    event.data = event_type + "\t" + point + "\t" + action;
    event_pub_.publish(event);
  }

  void publishTerminalEvent(const std::string& event_type, const std::string& point,
                            const std::string& action) const {
    publishEvent(event_type, point, action);
    ros::WallDuration(0.2).sleep();
  }

  void publishStop() const {
    cmd_vel_pub_.publish(geometry_msgs::Twist());
  }

  int fail(const std::string& stage) {
    move_base_.cancelAllGoals();
    publishStop();
    restoreTebDefaults(stage + " failure cleanup");
    if (segment_test_enabled_) {
      publishTerminalEvent(
          "SEGMENT_TEST_FAIL", stage,
          "start_label=" + segment_start_label_ +
              ",finish_label=" + segment_finish_label_ +
              ",speed_profile=" + segment_speed_profile_);
      ROS_ERROR_STREAM("SEGMENT_TEST_FAIL：" << stage
                       << "。保持零速并封口日志后结束专项测试。");
      holdStopped(stage, "segment_test_log_finalize",
                  segment_final_zero_hold_s_);
      return 2;
    }
    publishEvent("FAULT_HOLD", stage,
                 "navigation_only_stopped_without_process_exit");
    ROS_ERROR_STREAM("Navigation-only route entered a stopped fault hold at " << stage
                     << "; the process and launch remain alive until operator shutdown.");
    ros::WallRate hold_rate(10.0);
    while (ros::ok()) {
      publishStop();
      ros::spinOnce();
      hold_rate.sleep();
    }
    return 0;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  MoveBaseClient move_base_;
  ros::Publisher cmd_vel_pub_;
  ros::Publisher event_pub_;
  ros::Subscriber map_sub_;
  ros::Subscriber amcl_pose_sub_;
  ros::Subscriber scan_sub_;
  ros::Subscriber wheel_odom_sub_;
  ros::ServiceServer start_service_;
  ros::ServiceClient teb_reconfigure_client_;
  ros::ServiceClient amcl_nomotion_update_client_;
  ros::ServiceClient clear_costmaps_client_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  restaurant_localization::LocalRelocalizer local_relocalizer_;
  nav_msgs::OccupancyGrid::ConstPtr map_;
  sensor_msgs::LaserScan::ConstPtr scan_;
  nav_msgs::Odometry::ConstPtr wheel_odom_;

  bool parameters_valid_;
  restaurant_route_config::MotionControlConfig motion_control_{};
  bool route_confirmed_ = false;
  bool auto_start_ = false;
  bool segment_test_enabled_ = false;
  std::string segment_start_label_ = "5.3";
  std::string segment_finish_label_ = "6.1";
  std::string segment_setup_label_;
  std::string segment_speed_profile_ = "C";
  double segment_recovery_hold_timeout_s_ = 20.0;
  double segment_final_zero_hold_s_ = 1.2;
  double segment_cruise_max_vel_x_ = 0.25;
  double segment_cruise_max_vel_x_backwards_ = 0.12;
  double segment_cruise_max_vel_theta_ = 0.60;
  bool start_requested_;
  bool ready_to_start_;
  bool route_started_;
  int occupied_threshold_ = 50;
  double startup_timeout_s_ = 20.0;
  double map_timeout_s_ = 15.0;
  double localization_timeout_s_ = 20.0;
  double localization_stale_timeout_s_ = 1.0;
  double localization_jump_threshold_m_ = 0.25;
  double localization_jump_threshold_rad_ = 0.80;
  // 0 表示不限制整条路线总时长；每个导航目标和停车动作仍有独立超时。
  double route_timeout_s_ = 0.0;
  double simulated_do_pause_s_ = 1.0;
  double action_goal_settle_s_ = 0.5;
  double action_goal_max_vel_x_ = 0.08;
  double action_goal_max_vel_x_backwards_ = 0.06;
  double action_goal_max_vel_theta_ = 0.25;
  double approach_slowdown_distance_m_ = 0.30;
  double approach_max_vel_x_ = 0.10;
  double approach_max_vel_x_backwards_ = 0.08;
  double approach_max_vel_theta_ = 0.30;
  int action_localization_refresh_count_ = 3;
  double action_localization_refresh_timeout_s_ = 1.5;
  restaurant_localization::RecoveryConfig localization_recovery_config_;
  int navigation_failure_same_goal_retries_ = 1;
  int navigation_failure_backtrack_cycles_ = 2;
  int navigation_failure_max_backtrack_points_ = 3;
  double navigation_failure_backoff_m_ = 0.08;
  double navigation_failure_backoff_speed_mps_ = 0.06;
  double navigation_failure_refresh_timeout_s_ = 1.2;
  std::string footprint_model_ = "circular";
  restaurant_navigation_safety::FootprintSpec footprint_{0.15, 0.01};
  double field_size_x_m_ = 3.0;
  double field_size_y_m_ = 3.0;
  ros::WallTime route_deadline_;
  ros::WallTime last_scan_received_wall_;

  // 比赛目标统一使用物理场地坐标系：左下角为原点，向右为 +x，向上为 +y。
  // 该位姿负责转换到 SLAM/AMCL 的 map 坐标系，无需旋转已保存的地图图像。
  Pose2D field_origin_in_map_{};
  Pose2D start_pose_{};
  Pose2D last_localization_pose_{};
  ros::Time last_localization_stamp_;
  bool localization_reference_valid_ = false;
  MoveFailureKind last_move_failure_ = MoveFailureKind::kNone;
  std::uint64_t amcl_update_count_ = 0;
  double amcl_position_std_m_ = std::numeric_limits<double>::infinity();
  double amcl_yaw_std_rad_ = std::numeric_limits<double>::infinity();
  bool teb_defaults_valid_ = false;
  double teb_default_xy_tolerance_m_ = 0.03;
  double teb_default_yaw_tolerance_rad_ = 0.12;
  double teb_default_max_vel_x_ = 0.25;
  double teb_default_max_vel_x_backwards_ = 0.12;
  double teb_default_max_vel_theta_ = 0.60;
  std::vector<RoutePoint> route_points_;
};

}  // namespace

int main(int argc, char** argv) {
  // 在 rosconsole 初始化前启用 run.sh 提供的 C.UTF-8，避免中文日志
  // 被 log4cxx 按默认 ASCII locale 转换成问号。
  std::setlocale(LC_ALL, "");
  ros::init(argc, argv, "restaurant_navigation");
  RestaurantNavigationOnly navigation;
  return navigation.run();
}
