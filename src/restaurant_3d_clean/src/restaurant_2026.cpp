#include <actionlib/client/simple_action_client.h>
#include <apriltag_ros/AprilTagDetectionArray.h>
#include <dynamic_reconfigure/BoolParameter.h>
#include <dynamic_reconfigure/DoubleParameter.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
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
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <upros_message/ArmPosition.h>
#include <upros_message/ClawPosition.h>
#include <upros_message/ServoPosition.h>
#include <XmlRpcValue.h>

#include "restaurant_3d_clean/navigation_safety.hpp"
#include "restaurant_3d_clean/localization_recovery.hpp"
#include "restaurant_3d_clean/arm_sequence.hpp"
#include "restaurant_3d_clean/route_config.hpp"
#include "restaurant_3d_clean/trash_drop_region.hpp"

#include <algorithm>
#include <clocale>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <future>
#include <memory>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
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
  // 停车坐标可以来自绝对 x/y 或任意合法 ref；机械臂对象不能依赖这种写法。
  // task_reference_* 来自显式 task_ref；省略时按停车坐标选择最近的同类物体。
  std::string task_reference_name;
  restaurant_route_config::ReferencePoint task_reference_point;
};

using ArmPoint = restaurant_trash_drop::ArmPoint;
using ArmSequenceStep = restaurant_arm_sequence::Step;

struct VisionPickTarget {
  // upros ArmPosition 服务的实机约定：x 向车体右侧为正，y 向前为正，单位 mm。
  // arm_base_link 则遵循 ROS，横向 y 向左为正；两者只能在下方两个边界函数转换。
  double x;
  double y;
};

static double robotLeftMetersFromArmServiceXMillimeters(
    double arm_x_right_mm) {
  return -arm_x_right_mm / 1000.0;
}

static double armServiceXMillimetersFromRobotLeftMeters(
    double robot_left_m) {
  return -robot_left_m * 1000.0;
}

struct ArmReachabilityMargin {
  double link_margin_mm;
  double joint_margin_deg;
};

struct TagSample {
  ros::Time stamp;
  ros::WallTime received_wall;
  std::string frame_id;
  double x;
  double y;
  double z;
};

struct MotionSnapshot {
  bool valid;
  Pose2D map_pose;
  Pose2D odom_pose;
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

class Restaurant2026Clean {
 public:
  Restaurant2026Clean()
      : nh_(),
        pnh_("~"),
        move_base_("move_base", true),
        tf_listener_(tf_buffer_),
        local_relocalizer_(nh_, tf_buffer_),
        expected_tag_id_(-1),
        tag_visible_(false),
        parameters_valid_(false),
        start_requested_(false),
        ready_to_start_(false),
        route_started_(false) {
    cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
    event_pub_ = nh_.advertise<std_msgs::String>("/restaurant_run/event", 20, true);
    map_sub_ = nh_.subscribe("/map", 1, &Restaurant2026Clean::mapCallback, this);
    local_costmap_sub_ = nh_.subscribe(
        "/move_base/local_costmap/costmap", 1,
        &Restaurant2026Clean::localCostmapCallback, this);
    scan_sub_ = nh_.subscribe(
        "/scan_filtered", 1, &Restaurant2026Clean::scanCallback, this);
    wheel_odom_sub_ = nh_.subscribe(
        "/wheel_odom", 20, &Restaurant2026Clean::wheelOdomCallback, this);
    amcl_pose_sub_ = nh_.subscribe(
        "/amcl_pose", 5, &Restaurant2026Clean::amclPoseCallback, this);
    start_service_ = pnh_.advertiseService("start", &Restaurant2026Clean::startCallback, this);

    arm_position_client_ = nh_.serviceClient<upros_message::ArmPosition>(
        "/upros_arm_control/arm_position_service");
    arm_position_stream_client_ = nh_.serviceClient<upros_message::ArmPosition>(
        "/upros_arm_control/arm_position_stream_service", true);
    claw_position_client_ = nh_.serviceClient<upros_message::ClawPosition>(
        "/upros_arm_control/claw_position_service");
    servo_position_client_ = nh_.serviceClient<upros_message::ServoPosition>(
        "/upros_arm_control/servo_position_service");
    clear_costmaps_client_ = nh_.serviceClient<std_srvs::Empty>("/move_base/clear_costmaps");
    global_obstacle_layer_client_ = nh_.serviceClient<dynamic_reconfigure::Reconfigure>(
        "/move_base/global_costmap/obstacle_layer/set_parameters");
    local_obstacle_layer_client_ = nh_.serviceClient<dynamic_reconfigure::Reconfigure>(
        "/move_base/local_costmap/obstacle_layer/set_parameters");
    teb_reconfigure_client_ = nh_.serviceClient<dynamic_reconfigure::Reconfigure>(
        "/move_base/TebLocalPlannerROS/set_parameters");
    amcl_nomotion_update_client_ = nh_.serviceClient<std_srvs::Empty>(
        "/request_nomotion_update");

    parameters_valid_ = loadParameters();
    if (parameters_valid_ && use_vision_alignment_) {
      tag_sub_ = nh_.subscribe("tag_detections", 1, &Restaurant2026Clean::tagCallback, this);
    }
  }

  int run() {
    publishEvent("SYSTEM", "startup", "full_task_node_started");
    publishEvent(
        "BASE_CONTROL_CAPABILITY", "startup",
        "ros_host_command=velocity,mcu_wheel_speed_pi=unverified,"
        "motor_current_feedback=unverified,current_loop_modified=false");
    if (!parameters_valid_) {
      return fail("parameter validation");
    }
    if (!route_confirmed_) {
      ROS_ERROR("Full-task route is provisional. Recheck every goal on the current map, then "
                "launch with confirm_route:=true.");
      return fail("unconfirmed route");
    }
    publishEvent("PRECHECK_START", "startup", "dependencies_map_localization_and_goals");
    if (!waitForDependencies()) {
      return fail("full-task dependency preflight");
    }

    // 机械臂在完整任务预检期间就直接进入 YAML 定义的紧凑回收姿态。
    // 这样进入 WAIT_START 时已经放下，裁判开始后不会先摆臂再导航；
    // 整个过程从不调用会让机械臂竖直展开的 zero_service。
    if (!setObstacleLayersEnabled(false, "initialization")) {
      return fail("initial obstacle-layer pause");
    }
    // 不读取或判断机械臂当前关节状态，直接执行 idle binding。
    // 服务调用成功只表示命令已被驱动接受，不把它描述成机械臂状态检测。
    if (!foldArm("initialization")) {
      return fail("initial arm fold command");
    }
    // 首次安全折叠仍优先执行；折叠完成后再确认新 stream 入口存在，防止
    // restaurant_2026 已更新而 upros_arm 仍是旧二进制，直到抓取中途才暴露。
    if (!arm_position_stream_client_.waitForExistence(
            ros::Duration(startup_timeout_s_))) {
      ROS_ERROR("机械臂内部插值服务未就绪；请重新构建并启动最新 upros_arm。");
      return fail("arm path stream service preflight");
    }
    if (!restoreNavigationPerception("initialization")) {
      return fail("initial navigation perception restore");
    }
    // 静态路线检查也不能挡在首次回收命令前面。机械臂回收并刷新导航感知后，
    // 再验证全部目标；检查失败时底盘保持零速，但机械臂已经处于可操作的回收姿态。
    if (!validateRouteAgainstMap()) {
      return fail("full-task route preflight");
    }

    publishEvent("PRECHECK_END", "home", "passed");

    // 规则要求吹哨前底盘保持静止。机械臂此时已经处于回收姿态，
    // 直到操作员在裁判吹哨后显式调用开始服务才发送导航目标。
    ready_to_start_ = true;
    if (auto_start_) {
      ROS_WARN("auto_start is enabled; the full task will start without a service trigger.");
      start_requested_ = true;
    } else {
      publishEvent("WAIT_START", "home", "waiting_for_start_service");
      ROS_INFO("Full-task preflight passed. After the referee starts the match, call: "
               "rosservice call /restaurant_2026/start");
    }
    if (!waitForStart()) {
      return fail("start wait");
    }

    route_started_ = true;
    if (route_timeout_s_ > 0.0) {
      route_deadline_ = ros::WallTime::now() + ros::WallDuration(route_timeout_s_);
      ROS_INFO_STREAM("Starting the full competition route with a "
                      << route_timeout_s_ << " second total budget.");
    } else {
      ROS_INFO("Starting the full competition route without a total time limit.");
    }
    publishEvent("ROUTE_START", "home", "full_task");

    int completed_tasks = 0;
    bool carrying_trash = false;
    // 与仅导航、RViz marker 和日志严格共用 route_points；第一行只用于起点检查。
    for (std::size_t index = 1; index < route_points_.size(); ++index) {
      const RoutePoint& current = route_points_[index];
      active_vision_handoff_ = false;
      active_trash_drop_plan_ = restaurant_trash_drop::DropPlan();
      last_direct_base_forward_motion_m_ = 0.0;
      const RouteNavigationResult navigation_result =
          current.operation == "drop_trash" && trash_bin_drop_region_enabled_
              ? approachTrashBinDropRegion(index)
              : navigateRoutePointWithRecovery(index);
      if (navigation_result == RouteNavigationResult::kUnsafeStop) {
        return fail(current.label);
      }
      if (navigation_result == RouteNavigationResult::kSkipped) {
        publishEvent("ACTION_SKIP", current.label,
                     current.operation.empty()
                         ? "navigation_goal_unreachable"
                         : current.operation + ":navigation_goal_unreachable");
        // 没有真正到达目标时绝不执行机械臂、do 或 pause；直接尝试下一条路线。
        // 下一点的过渡航向会从机器人实时位姿计算，不依赖被跳过点。
        continue;
      }
      if (carrying_trash && current.operation == "pick_trash") {
        // 上一个投放点不可达时，底盘仍可借此点规划到下一投放路线，但不得
        // 暂停障碍层、伸臂或执行动作后退出；保持现有载荷直接继续。
        publishEvent("ACTION_SKIP", current.label,
                     "pick_trash:previous_payload_still_carried");
        continue;
      }
      if (!current.operation.empty()) {
        if (active_vision_handoff_) {
          // Tag 已经把底盘对中到标称抓取窗口；机械臂随后只使用 YAML 标称目标。
          // 不能再叠加面向地图动作点的 AMCL 补偿，否则会把底盘修正重复算一次。
          active_arm_correction_x_mm_ = 0.0;
          active_arm_correction_y_mm_ = 0.0;
          active_arm_correction_valid_ = true;
          publishEvent("ARM_POSE_COMPENSATION", current.label,
                       "vision_handoff_base_centered_use_nominal_arm_target");
        } else if (current.operation == "drop_trash" &&
                   trash_bin_drop_region_enabled_ &&
                   active_trash_drop_plan_.valid) {
          // 区域选点已经按实时桶心相对位姿生成并预查完整机械臂路径，不能再叠加
          // 面向唯一停车点的旧补偿，否则会把桶内候选偏移计算两次。
          active_arm_correction_x_mm_ = 0.0;
          active_arm_correction_y_mm_ = 0.0;
          active_arm_correction_valid_ = true;
          publishEvent("ARM_POSE_COMPENSATION", current.label,
                       "trash_drop_region_plan_already_resolved");
        } else if (!prepareArmPoseCompensation(current)) {
          return fail(current.label + " arm pose compensation");
        }
        // 默认从整个动作开始记录；带视觉抓取时 grabObject() 会在底盘对准结束后
        // 覆盖为真正的机械臂起点，避免把主动视觉移动误报成机械臂扰动。
        action_arm_motion_start_ = captureMotionSnapshot();
        if (!setObstacleLayersEnabled(false, current.label)) {
          return fail(current.label + " obstacle-layer pause");
        }
        last_action_base_forward_adjustment_m_ = 0.0;
        const bool operation_succeeded =
            executeRouteOperation(current, carrying_trash, completed_tasks);
        const MotionSnapshot arm_motion_end = captureMotionSnapshot();
        const bool perception_succeeded = restoreNavigationPerception(current.label);
        reportArmMotionPoseShift(action_arm_motion_start_, arm_motion_end, current.label);
        if (!operation_succeeded) {
          return fail(current.label + " do");
        }
        if (!perception_succeeded) {
          return fail(current.label + " perception restore");
        }
        {
          // collect_cup → pick_trash_blind：2cm 间距由路点坐标差实现，
          // precision_approach 会精确执行"直走+旋转"，不需要额外 cmd_vel 前推。
          // 下一个路点在 3cm 以内时跳过撤退。
          const bool next_point_nearby =
              index + 1 < route_points_.size() &&
              std::abs(route_points_[index + 1].pose.x - current.pose.x) < 0.04 &&
              std::abs(route_points_[index + 1].pose.y - current.pose.y) < 0.04;
          if (next_point_nearby) {
            publishEvent("RETREAT_SKIP", current.label,
                         "next_point_nearby:" +
                             route_points_[index + 1].label);
          } else if (!retreatDirectBaseMotion(
                         current,
                         last_direct_base_forward_motion_m_ +
                             last_action_base_forward_adjustment_m_)) {
            return fail(current.label + " protected retreat");
          }
        }
      } else if (!executeRouteOperation(current, carrying_trash, completed_tasks)) {
        return fail(current.label + " do");
      }
      if (current.pause_s > 0.0 &&
          !waitStopped(current.pause_s, current.label + " configured pause")) {
        return fail(current.label + " pause");
      }
    }

    const std::string& finish_label = route_points_.back().label;
    if (carrying_trash) {
      return fail("route ended while carrying trash");
    }
    if (!foldArm(finish_label)) {
      return fail("return to start area");
    }

    publishStop();
    restoreTebDefaults("route completed");
    ROS_INFO_STREAM("Restaurant 2026 sequence returned home after " << completed_tasks
                    << " successful cleaning tasks.");
    if (completed_tasks > 0) {
      publishTerminalEvent("ROUTE_END", finish_label,
                           "succeeded_tasks:" + std::to_string(completed_tasks));
      ROS_INFO("Full task completed; keeping the task node alive and the base stopped until "
               "the operator stops the session.");
      ros::WallRate hold_rate(10.0);
      while (ros::ok()) {
        publishStop();
        ros::spinOnce();
        hold_rate.sleep();
      }
      return 0;
    }
    // 即使路线配置异常地没有产生任何清洁计分，也不能让任务节点以非零状态退出。
    // 进入统一故障保持后持续发布零速度，保留 launch、RViz 和日志供现场排查。
    return fail("no cleaning task succeeded");
  }

 private:
  bool loadParameters() {
    pnh_.param("route_confirmed", route_confirmed_, false);
    pnh_.param("auto_start", auto_start_, false);
    pnh_.param("use_vision_alignment", use_vision_alignment_, true);

    bool ok = true;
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
      action_goal_same_point_retries_ =
          motion_control_.action_arrival.same_point_retries;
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
    if (!pnh_.getParam("local_costmap_collision_threshold",
                       local_costmap_collision_threshold_)) {
      ROS_ERROR("Required integer parameter is missing: ~local_costmap_collision_threshold");
      ok = false;
    }
    ok = requireFiniteParameter("local_costmap_stale_timeout_s",
                                local_costmap_stale_timeout_s_) && ok;
    ok = requireFiniteParameter("post_action_sensor_timeout_s",
                                post_action_sensor_timeout_s_) && ok;
    ok = requireFiniteParameter("post_action_retreat_speed_mps",
                                post_action_retreat_speed_mps_) && ok;
    ok = requireFiniteParameter("protected_reverse_completion_tolerance_m",
                                protected_reverse_completion_tolerance_m_) && ok;
    ok = requireFiniteParameter("protected_reverse_timeout_margin_s",
                                protected_reverse_timeout_margin_s_) && ok;
    pnh_.param("arm_pose_compensation_enabled", arm_pose_compensation_enabled_, true);
    pnh_.param("trash_bin_drop_region/enabled",
               trash_bin_drop_region_enabled_, true);
    ok = requireFiniteParameter("trash_bin_drop_region/safe_drop_radius_mm",
                                trash_drop_region_config_.safe_drop_radius_mm) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/candidate_step_mm",
                                trash_drop_region_config_.candidate_step_mm) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/preferred_arm_radius_mm",
                                trash_drop_region_config_.preferred_arm_radius_mm) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/base_distance_min_m",
                                trash_bin_base_distance_min_m_) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/base_distance_max_m",
                                trash_bin_base_distance_max_m_) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/approach_speed_mps",
                                trash_bin_approach_speed_mps_) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/yaw_tolerance_deg",
                                trash_bin_yaw_tolerance_deg_) && ok;
    ok = requireFiniteParameter("trash_bin_drop_region/timeout_margin_s",
                                trash_bin_approach_timeout_margin_s_) && ok;
    ok = requireFiniteParameter("tag_timeout_s", tag_timeout_s_) && ok;
    ok = requireFiniteParameter("tag_max_age_s", tag_max_age_s_) && ok;
    ok = requireFiniteParameter("arm_settle_s", arm_settle_s_) && ok;
    ok = requireFiniteParameter("grip_settle_s", grip_settle_s_) && ok;
    ok = requireFiniteParameter("arm_service_timeout_s", arm_service_timeout_s_) && ok;
    ok = requireFiniteParameter("pick_path_step_mm", pick_path_step_mm_) && ok;
    ok = requireFiniteParameter("pick_path_period_s", pick_path_period_s_) && ok;
    ok = requireFiniteParameter("pick_path_final_settle_s", pick_path_final_settle_s_) && ok;
    ok = requireIntegerParameter("vision_pick_post_pulse_frames",
                                 vision_pick_post_pulse_frames_) && ok;
    ok = requireFiniteParameter("vision_pick_angular_pulse_min_s",
                                vision_pick_angular_pulse_min_s_) && ok;
    ok = requireFiniteParameter("vision_pick_linear_pulse_min_s",
                                vision_pick_linear_pulse_min_s_) && ok;
    ok = requireFiniteParameter("vision_pick_linear_pulse_max_s",
                                vision_pick_linear_pulse_max_s_) && ok;
    ok = requireFiniteParameter("vision_pick_angular_pulse_max_s",
                                vision_pick_angular_pulse_max_s_) && ok;
    ok = requireFiniteParameter("vision_pick_post_pulse_timeout_s",
                                vision_pick_post_pulse_timeout_s_) && ok;
    ok = requireFiniteParameter("vision_pick_alignment_timeout_s",
                                vision_pick_alignment_timeout_s_) && ok;
    ok = requireFiniteParameter("vision_pick_final_verification_timeout_s",
                                vision_pick_final_verification_timeout_s_) && ok;
    ok = requireIntegerParameter("vision_pick_alignment_recheck_max",
                                 vision_pick_alignment_recheck_max_) && ok;
    ok = requireFiniteParameter("vision_pick_max_yaw_deg",
                                vision_pick_max_yaw_deg_) && ok;
    ok = requireFiniteParameter("vision_pick_scan_stale_timeout_s",
                                vision_pick_scan_stale_timeout_s_) && ok;
    ok = requireFiniteParameter("vision_pick_odom_stale_timeout_s",
                                vision_pick_odom_stale_timeout_s_) && ok;
    ok = requireFiniteParameter("vision_pick_robot_radius_m",
                                vision_pick_robot_radius_m_) && ok;
    ok = requireFiniteParameter("vision_pick_safety_margin_m",
                                vision_pick_safety_margin_m_) && ok;
    ok = requireIntegerParameter("vision_pick_measurement_frames",
                                 vision_pick_measurement_frames_) && ok;
    ok = requireFiniteParameter("vision_pick_tag_batch_max_gap_s",
                                vision_pick_tag_batch_max_gap_s_) && ok;
    pnh_.param("vision_pick_handoff_enabled",
               vision_pick_handoff_enabled_, true);
    ok = requireFiniteParameter("vision_pick_handoff_timeout_s",
                                vision_pick_handoff_timeout_s_) && ok;
    ok = requireFiniteParameter("vision_pick_coarse_lateral_threshold_m",
                                vision_pick_coarse_lateral_threshold_m_) && ok;
    ok = requireFiniteParameter("vision_pick_coarse_angular_pulse_max_s",
                                 vision_pick_coarse_angular_pulse_max_s_) && ok;
    ok = requireFiniteParameter("vision_pick_coarse_distance_threshold_m",
                                 vision_pick_coarse_distance_threshold_m_) && ok;
    ok = requireFiniteParameter("vision_pick_coarse_linear_pulse_max_s",
                                 vision_pick_coarse_linear_pulse_max_s_) && ok;
    ok = requireIntegerParameter("vision_pick_coarse_post_pulse_frames",
                                  vision_pick_coarse_post_pulse_frames_) && ok;
    if (!pnh_.getParam("vision_geometry/arm_frame", vision_arm_frame_) ||
        vision_arm_frame_.empty()) {
      ROS_ERROR("Required non-empty parameter is missing: ~vision_geometry/arm_frame");
      ok = false;
    }
    ok = requireFiniteParameter("vision_geometry/trash_tag_to_object_forward_m",
                                trash_tag_to_object_forward_m_) && ok;
    ok = requireFiniteParameter("vision_geometry/cup_tag_to_object_forward_m",
                                cup_tag_to_object_forward_m_) && ok;
    ok = requireFiniteParameter("vision_geometry/tag_to_object_left_m",
                                tag_to_object_left_m_) && ok;
    ok = requireFiniteParameter("vision_geometry/cup_grasp_left_offset_m",
                                cup_grasp_left_offset_m_) && ok;
    ok = requireFiniteParameter("vision_geometry/trash_grasp_left_offset_m",
                                trash_grasp_left_offset_m_) && ok;
    ok = requireFiniteParameter("tag_lateral_tolerance_m", tag_lateral_tolerance_m_) && ok;
    ok = requireFiniteParameter("tag_distance_tolerance_m", tag_distance_tolerance_m_) && ok;
    ok = requireFiniteParameter("tag_heading_gain", tag_heading_gain_) && ok;
    ok = requireFiniteParameter("tag_distance_gain", tag_distance_gain_) && ok;
    ok = requireFiniteParameter("min_align_linear_mps", min_align_linear_mps_) && ok;
    ok = requireFiniteParameter("min_align_angular_rps", min_align_angular_rps_) && ok;
    ok = requireFiniteParameter("max_align_linear_mps", max_align_linear_mps_) && ok;
    ok = requireFiniteParameter("max_align_angular_rps", max_align_angular_rps_) && ok;
    ok = requireFiniteParameter("tag_max_alignment_yaw_rad",
                                 tag_max_alignment_yaw_rad_) && ok;
    field_origin_in_map_ = loadPose("field_origin_in_map", -50.0, 50.0,
                                    -50.0, 50.0, ok);
    route_points_ = loadRoutePoints(ok);
    if (!route_points_.empty()) {
      start_pose_ = route_points_.front().pose;
    }
    cup_vision_target_ = loadVisionPickTarget("vision_pick_targets/cup", ok);
    trash_vision_target_ = loadVisionPickTarget("vision_pick_targets/trash", ok);
    XmlRpc::XmlRpcValue raw_arm_sequences;
    XmlRpc::XmlRpcValue raw_arm_bindings;
    std::string arm_config_error;
    if (!pnh_.getParam("arm_sequences", raw_arm_sequences) ||
        !restaurant_arm_sequence::parseSequences(
            raw_arm_sequences, arm_sequences_, arm_config_error)) {
      ROS_ERROR_STREAM("机械臂动作表配置错误：" << arm_config_error);
      ok = false;
    }
    if (!pnh_.getParam("arm_bindings", raw_arm_bindings) ||
        !restaurant_arm_sequence::parseBindings(
            raw_arm_bindings, arm_bindings_, arm_config_error)) {
      ROS_ERROR_STREAM("机械臂 binding 配置错误：" << arm_config_error);
      ok = false;
    }
    if (ok) {
      deriveArmSequenceTemplates();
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
    if (local_costmap_collision_threshold_ < 99 ||
        local_costmap_collision_threshold_ > 100) {
      ROS_ERROR_STREAM("Parameter ~local_costmap_collision_threshold is outside [99, 100]: "
                       << local_costmap_collision_threshold_);
      ok = false;
    }
    ok = validateRange("local_costmap_stale_timeout_s",
                       local_costmap_stale_timeout_s_, 0.2, 5.0) && ok;
    ok = validateRange("post_action_sensor_timeout_s",
                       post_action_sensor_timeout_s_, 0.2, 3.0) && ok;
    ok = validateRange("post_action_retreat_speed_mps",
                       post_action_retreat_speed_mps_, 0.03, 0.12) && ok;
    ok = validateRange("protected_reverse_completion_tolerance_m",
                       protected_reverse_completion_tolerance_m_, 0.001, 0.01) && ok;
    ok = validateRange("protected_reverse_timeout_margin_s",
                       protected_reverse_timeout_margin_s_, 0.2, 3.0) && ok;
    ok = validateRange("trash_bin_drop_region/safe_drop_radius_mm",
                       trash_drop_region_config_.safe_drop_radius_mm,
                       5.0, 80.0) && ok;
    ok = validateRange("trash_bin_drop_region/candidate_step_mm",
                       trash_drop_region_config_.candidate_step_mm,
                       1.0, 20.0) && ok;
    ok = validateRange("trash_bin_drop_region/preferred_arm_radius_mm",
                       trash_drop_region_config_.preferred_arm_radius_mm,
                       250.0, 330.0) && ok;
    ok = validateRange("trash_bin_drop_region/base_distance_min_m",
                       trash_bin_base_distance_min_m_, 0.26, 0.40) && ok;
    ok = validateRange("trash_bin_drop_region/base_distance_max_m",
                       trash_bin_base_distance_max_m_, 0.28, 0.45) && ok;
    if (trash_bin_base_distance_min_m_ >= trash_bin_base_distance_max_m_) {
      ROS_ERROR("垃圾桶区域的最小车心距离必须小于最大车心距离。");
      ok = false;
    }
    ok = validateRange("trash_bin_drop_region/approach_speed_mps",
                       trash_bin_approach_speed_mps_, 0.02, 0.10) && ok;
    ok = validateRange("trash_bin_drop_region/yaw_tolerance_deg",
                       trash_bin_yaw_tolerance_deg_, 1.0, 20.0) && ok;
    ok = validateRange("trash_bin_drop_region/timeout_margin_s",
                       trash_bin_approach_timeout_margin_s_, 0.5, 5.0) && ok;
    ok = validateRange("tag_timeout_s", tag_timeout_s_, 0.1, 120.0) && ok;
    ok = validateRange("tag_max_age_s", tag_max_age_s_, 0.02, 2.0) && ok;
    if (arm_settle_s_ < 0.0) {
      ROS_ERROR("Parameter ~arm_settle_s must be non-negative.");
      ok = false;
    }
    if (grip_settle_s_ < 0.0) {
      ROS_ERROR("Parameter ~grip_settle_s must be non-negative.");
      ok = false;
    }
    ok = validateRange("arm_service_timeout_s", arm_service_timeout_s_, 0.2, 30.0) && ok;
    if (pick_path_step_mm_ <= 0.0) {
      ROS_ERROR("Parameter ~pick_path_step_mm must be positive.");
      ok = false;
    }
    if (pick_path_period_s_ <= 0.0) {
      ROS_ERROR("Parameter ~pick_path_period_s must be positive.");
      ok = false;
    }
    if (pick_path_final_settle_s_ < 0.0) {
      ROS_ERROR("Parameter ~pick_path_final_settle_s must be non-negative.");
      ok = false;
    }
    if (vision_pick_post_pulse_frames_ < 3 || vision_pick_post_pulse_frames_ > 10) {
      ROS_ERROR_STREAM("vision_pick_post_pulse_frames 必须位于 [3,10]："
                       << vision_pick_post_pulse_frames_);
      ok = false;
    }
    ok = validateRange("vision_pick_angular_pulse_min_s",
                       vision_pick_angular_pulse_min_s_, 0.04, 0.25) && ok;
    ok = validateRange("vision_pick_linear_pulse_min_s",
                       vision_pick_linear_pulse_min_s_, 0.04, 0.25) && ok;
    ok = validateRange("vision_pick_linear_pulse_max_s",
                       vision_pick_linear_pulse_max_s_, 0.05, 0.50) && ok;
    ok = validateRange("vision_pick_angular_pulse_max_s",
                       vision_pick_angular_pulse_max_s_, 0.05, 0.50) && ok;
    if (vision_pick_linear_pulse_min_s_ > vision_pick_linear_pulse_max_s_ ||
        vision_pick_angular_pulse_min_s_ > vision_pick_angular_pulse_max_s_) {
      ROS_ERROR("视觉对准最短脉冲不得大于对应最长脉冲。");
      ok = false;
    }
    ok = validateRange("vision_pick_post_pulse_timeout_s",
                       vision_pick_post_pulse_timeout_s_, 0.4, 3.0) && ok;
    ok = validateNonnegative("vision_pick_alignment_timeout_s",
                             vision_pick_alignment_timeout_s_) && ok;
    ok = validateRange("vision_pick_final_verification_timeout_s",
                       vision_pick_final_verification_timeout_s_, 2.0, 20.0) && ok;
    if (vision_pick_alignment_recheck_max_ < 1 ||
        vision_pick_alignment_recheck_max_ > 10) {
      ROS_ERROR_STREAM("vision_pick_alignment_recheck_max 必须位于 [1,10]："
                       << vision_pick_alignment_recheck_max_);
      ok = false;
    }
    ok = validateRange("vision_pick_max_yaw_deg",
                       vision_pick_max_yaw_deg_, 1.0, 90.0) && ok;
    ok = validateRange("vision_pick_scan_stale_timeout_s",
                       vision_pick_scan_stale_timeout_s_, 0.05, 1.0) && ok;
    ok = validateRange("vision_pick_odom_stale_timeout_s",
                       vision_pick_odom_stale_timeout_s_, 0.05, 1.5) && ok;
    ok = validateRange("vision_pick_robot_radius_m",
                       vision_pick_robot_radius_m_, 0.10, 0.30) && ok;
    ok = validateRange("vision_pick_safety_margin_m",
                       vision_pick_safety_margin_m_, 0.005, 0.10) && ok;
    if (vision_pick_measurement_frames_ < 5 || vision_pick_measurement_frames_ > 50) {
      ROS_ERROR_STREAM("vision_pick_measurement_frames 必须位于 [5,50]："
                       << vision_pick_measurement_frames_);
      ok = false;
    }
    ok = validateRange("vision_pick_tag_batch_max_gap_s",
                       vision_pick_tag_batch_max_gap_s_, 0.15, 2.0) && ok;
    ok = validateRange("vision_pick_handoff_timeout_s",
                       vision_pick_handoff_timeout_s_, 0.2, 3.0) && ok;
    ok = validateRange("vision_pick_coarse_lateral_threshold_m",
                       vision_pick_coarse_lateral_threshold_m_, 0.005, 0.08) && ok;
    ok = validateRange("vision_pick_coarse_angular_pulse_max_s",
                        vision_pick_coarse_angular_pulse_max_s_, 0.18, 0.60) && ok;
    if (vision_pick_coarse_angular_pulse_max_s_ <
        vision_pick_angular_pulse_max_s_) {
      ROS_ERROR("视觉粗调最长旋转脉冲不得小于精调最长旋转脉冲。");
      ok = false;
    }
    ok = validateRange("vision_pick_coarse_distance_threshold_m",
                       vision_pick_coarse_distance_threshold_m_, 0.01, 0.20) && ok;
    ok = validateRange("vision_pick_coarse_linear_pulse_max_s",
                       vision_pick_coarse_linear_pulse_max_s_, 0.20, 1.50) && ok;
    if (vision_pick_coarse_linear_pulse_max_s_ <
        vision_pick_linear_pulse_max_s_) {
      ROS_ERROR("视觉粗调最长直线脉冲不得小于精调最长直线脉冲。");
      ok = false;
    }
    if (vision_pick_coarse_post_pulse_frames_ < 1 ||
        vision_pick_coarse_post_pulse_frames_ >
            vision_pick_post_pulse_frames_) {
      ROS_ERROR_STREAM("视觉粗调复核帧数必须位于 [1,"
                       << vision_pick_post_pulse_frames_ << "]："
                       << vision_pick_coarse_post_pulse_frames_);
      ok = false;
    }
    ok = validateRange("vision_geometry/trash_tag_to_object_forward_m",
                       trash_tag_to_object_forward_m_, 0.0, 0.10) && ok;
    ok = validateRange("vision_geometry/cup_tag_to_object_forward_m",
                       cup_tag_to_object_forward_m_, 0.0, 0.10) && ok;
    ok = validateRange("vision_geometry/tag_to_object_left_m",
                       tag_to_object_left_m_, -0.10, 0.10) && ok;
    ok = validateRange("vision_geometry/cup_grasp_left_offset_m",
                       cup_grasp_left_offset_m_, -0.05, 0.05) && ok;
    ok = validateRange("vision_geometry/trash_grasp_left_offset_m",
                       trash_grasp_left_offset_m_, -0.05, 0.05) && ok;
    ok = validateRange("tag_lateral_tolerance_m", tag_lateral_tolerance_m_, 0.001, 0.02) && ok;
    ok = validateRange("tag_distance_tolerance_m", tag_distance_tolerance_m_, 0.001, 0.02) && ok;
    ok = validateRange("tag_heading_gain", tag_heading_gain_, 0.0, 20.0) && ok;
    ok = validateRange("tag_distance_gain", tag_distance_gain_, 0.0, 20.0) && ok;
    ok = validateRange("min_align_linear_mps", min_align_linear_mps_, 0.001, 0.10) && ok;
    ok = validateRange("min_align_angular_rps", min_align_angular_rps_, 0.01, 1.0) && ok;
    ok = validateRange("max_align_linear_mps", max_align_linear_mps_, 0.001, 1.0) && ok;
    ok = validateRange("max_align_angular_rps", max_align_angular_rps_, 0.001, 3.0) && ok;
    if (min_align_linear_mps_ > max_align_linear_mps_ ||
        min_align_angular_rps_ > max_align_angular_rps_) {
      ROS_ERROR("Tag 对准的最小速度不得大于最大速度。");
      ok = false;
    }
    ok = validateRange("tag_max_alignment_yaw_rad",
                       tag_max_alignment_yaw_rad_, 0.05, 1.57) && ok;
    if (std::isfinite(localization_jump_threshold_deg)) {
      localization_jump_threshold_rad_ = degreesToRadians(localization_jump_threshold_deg);
    }
    if (std::isfinite(trash_bin_yaw_tolerance_deg_)) {
      trash_bin_yaw_tolerance_rad_ =
          degreesToRadians(trash_bin_yaw_tolerance_deg_);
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

  bool requireIntegerParameter(const std::string& key, int& value) {
    if (!pnh_.getParam(key, value)) {
      ROS_ERROR_STREAM("Required integer parameter is missing: ~" << key);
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
      ROS_ERROR("~route_points must contain at least start and finish points.");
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
                       0.0, 0.0, "", restaurant_route_config::ReferencePoint{0.0, 0.0}};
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
          }
          entry_ok = point.has_yaw && entry_ok;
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
          ROS_ERROR_STREAM("route_points[" << index << "] pause_s must be numeric.");
          entry_ok = false;
        }
      } else {
        ROS_ERROR_STREAM("route_points[" << index << "] has an invalid YAML type.");
        entry_ok = false;
      }

      if (!std::isfinite(point.pose.x) || !std::isfinite(point.pose.y) ||
          !std::isfinite(point.pose.yaw) || !std::isfinite(point.pause_s) ||
          !std::isfinite(point.timeout_s) ||
          point.pose.x < 0.0 || point.pose.x > field_size_x_m_ ||
          point.pose.y < 0.0 || point.pose.y > field_size_y_m_ ||
          point.pause_s < 0.0 || point.timeout_s < 0.0 || point.label.empty()) {
        ROS_ERROR_STREAM("route_points[" << index << "] contains an invalid value.");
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
                         << " 必须同时填写固定 yaw_deg，才能安全执行机械臂动作。");
        entry_ok = false;
      }
      if (entry.getType() == XmlRpc::XmlRpcValue::TypeStruct &&
          operation_supported) {
        std::string task_reference_error;
        if (!restaurant_route_config::resolveRoutePointTaskReference(
                entry, reference_points, index, point.operation,
                point.pose.x, point.pose.y, point.task_reference_name,
                point.task_reference_point, task_reference_error)) {
          ROS_ERROR_STREAM(task_reference_error);
          entry_ok = false;
        }
      }
      ok = entry_ok && ok;
      points.push_back(point);
    }
    return points;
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

  Pose2D loadFieldPose(const std::string& key, bool& ok) {
    return loadPose(key, 0.0, field_size_x_m_, 0.0, field_size_y_m_, ok);
  }

  static double normalizeYaw(double yaw) {
    return std::atan2(std::sin(yaw), std::cos(yaw));
  }

  static bool isRelocalizableLocalizationError(const std::string& error) {
    return error.find("localization jump:") == 0;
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
    const double cosine = std::cos(field_origin_in_map_.yaw);
    const double sine = std::sin(field_origin_in_map_.yaw);
    const double dx = map_pose.x - field_origin_in_map_.x;
    const double dy = map_pose.y - field_origin_in_map_.y;
    return Pose2D{
        cosine * dx + sine * dy,
        -sine * dx + cosine * dy,
        normalizeYaw(map_pose.yaw - field_origin_in_map_.yaw)};
  }

  VisionPickTarget loadVisionPickTarget(const std::string& key, bool& ok) {
    VisionPickTarget target{};
    XmlRpc::XmlRpcValue value;
    if (!pnh_.getParam(key, value) ||
        value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
      ROS_ERROR_STREAM("~" << key << " 必须是只包含 x/y 的 YAML mapping。");
      ok = false;
      return target;
    }
    const std::set<std::string> allowed = {"x", "y"};
    for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
      if (allowed.count(iterator->first) == 0) {
        ROS_ERROR_STREAM("~" << key << " 包含未知字段：" << iterator->first);
        ok = false;
      }
    }
    if (!value.hasMember("x") || !xmlRpcNumber(value["x"], target.x) ||
        !std::isfinite(target.x) || target.x < -400.0 || target.x > 400.0) {
      ROS_ERROR_STREAM("~" << key << "/x 必须位于 [-400,400]mm。");
      ok = false;
    }
    if (!value.hasMember("y") || !xmlRpcNumber(value["y"], target.y) ||
        !std::isfinite(target.y) || target.y < 50.0 || target.y > 400.0) {
      ROS_ERROR_STREAM("~" << key << "/y 必须位于 [50,400]mm。");
      ok = false;
    }
    if (std::hypot(target.x, target.y) < 1e-6) {
      ROS_ERROR_STREAM("~" << key << " 的标称抓取半径不得为零。");
      ok = false;
    }
    return target;
  }

  bool waitForDependencies() {
    const ros::Duration timeout(startup_timeout_s_);
    ROS_INFO_STREAM("Waiting up to " << startup_timeout_s_
                    << " seconds for each required server.");
    if (!move_base_.waitForServer(timeout)) {
      ROS_ERROR("move_base action server did not become available.");
      return false;
    }
    // 启动阶段不做机械臂状态/服务集合预检；后续直接执行 idle binding。
    // 每条真实机械臂命令仍保留自身的有界服务调用，失败时立即停车退出。
    if (!clear_costmaps_client_.waitForExistence(timeout) ||
        !global_obstacle_layer_client_.waitForExistence(timeout) ||
        !local_obstacle_layer_client_.waitForExistence(timeout) ||
        !teb_reconfigure_client_.waitForExistence(timeout) ||
        !amcl_nomotion_update_client_.waitForExistence(timeout)) {
      ROS_ERROR("move_base costmap、TEB 动态配置或 AMCL 无运动更新服务未就绪。");
      return false;
    }
    if (!captureTebDefaults()) {
      return false;
    }
    ros::WallRate wait_rate(20.0);
    if (use_vision_alignment_) {
      const ros::WallTime vision_deadline =
          ros::WallTime::now() + ros::WallDuration(startup_timeout_s_);
      while (ros::ok() && last_tag_message_received_wall_.isZero() &&
             ros::WallTime::now() < vision_deadline) {
        ros::spinOnce();
        publishStop();
        wait_rate.sleep();
      }
      if (last_tag_message_received_wall_.isZero()) {
        ROS_ERROR("Vision mode is enabled but no AprilTag detection-array messages were "
                  "received; check camera, image_proc, camera_info and apriltag_ros.");
        return false;
      }
    } else {
      ROS_INFO("Vision alignment is disabled; each YAML do will use its configured arm XYZ "
               "immediately after the navigation goal succeeds.");
    }

    const ros::WallTime map_deadline = ros::WallTime::now() + ros::WallDuration(map_timeout_s_);
    while (ros::ok() && (!map_ || !local_costmap_ || !scan_ || !wheel_odom_) &&
           ros::WallTime::now() < map_deadline) {
      ros::spinOnce();
      publishStop();
      wait_rate.sleep();
    }
    if (!map_ || !local_costmap_ || !scan_ || !wheel_odom_) {
      ROS_ERROR("预检未取得地图、局部代价地图、/scan_filtered 或 /wheel_odom；真实停车门禁无法启动。");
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
        !std::isfinite(scan_->angle_increment) || !(scan_->angle_increment > 0.0) ||
        !std::isfinite(scan_field_of_view) || scan_field_of_view < 5.5) {
      ROS_ERROR("/scan_filtered must provide a valid near-360-degree LaserScan for protected "
                "post-action retreat.");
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
              // 这里故意不检查 local costmap。静止场景的 OccupancyGrid 内容不变时
              // 可以不重复发布，不能因消息时间刚超过门限而阻止首次回收机械臂。
              // 回收完成后的 restoreNavigationPerception() 会清图、等待新雷达和
              // move_base 内部更新周期，并在收到新栅格时执行车心硬碰撞检查。
              ROS_INFO_STREAM("AMCL start pose stable for " << stable_start_samples
                              << " unique TF samples. Position error="
                              << last_position_error << " m, yaw error="
                              << last_yaw_error << " rad.");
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

  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& map) {
    map_ = map;
    local_relocalizer_.updateMap(map, occupied_threshold_,
                                 localization_recovery_config_);
  }

  void localCostmapCallback(const nav_msgs::OccupancyGrid::ConstPtr& map) {
    local_costmap_ = map;
    last_local_costmap_received_wall_ = ros::WallTime::now();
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
    last_amcl_pose_received_wall_ = ros::WallTime::now();
    ++amcl_update_count_;
  }

  bool startCallback(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response) {
    if (!ready_to_start_) {
      response.success = false;
      response.message = "full-task preflight has not completed";
      return true;
    }
    if (route_started_ || start_requested_) {
      response.success = false;
      response.message = "full task has already been started";
      return true;
    }
    start_requested_ = true;
    response.success = true;
    response.message = "full-task start accepted";
    return true;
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
    // 两个目标之间的实际轨迹由 move_base 根据全局/局部代价地图规划；预检只判断
    // 每个目标姿态能否容纳完整车体。动作点与前一点也不存在额外的距离或直线约束。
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

  bool localizationIsHealthy(std::string& error, Pose2D* current_output = nullptr) {
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform("map", "base_footprint", ros::Time(0),
                                     ros::Duration(0.1));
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
              // /initialpose 会有意改变 map->odom；旧的逐帧突跳参考不能把这次
              // 受验证的修正误判成故障。修正后立即从新 TF 重新建立参考。
              localization_reference_valid_ = false;
              last_localization_stamp_ = ros::Time(0);
            });
    if (result_output != nullptr) {
      *result_output = result;
    }
    if (result == restaurant_localization::VerificationResult::kUnsafe) {
      publishEvent("AUTO_SAFE_STOP", label,
                   "scan_map_localization_could_not_be_verified");
      return false;
    }
    std::string localization_error;
    if (!localizationIsHealthy(localization_error)) {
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

  bool localCostmapIsClear(std::string& error) {
    if (!local_costmap_) {
      error = "local costmap is unavailable";
      return false;
    }
    if (local_costmap_->header.stamp.isZero()) {
      error = "local costmap has a zero timestamp";
      return false;
    }
    const double age_s = (ros::Time::now() - local_costmap_->header.stamp).toSec();
    if (!std::isfinite(age_s) || age_s < -0.5 || age_s > local_costmap_stale_timeout_s_) {
      error = "local costmap age is " + std::to_string(age_s) + " s";
      return false;
    }
    const std::string frame = local_costmap_->header.frame_id;
    if (frame.empty()) {
      error = "local costmap frame is empty";
      return false;
    }
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform(frame, "base_footprint", local_costmap_->header.stamp,
                                     ros::Duration(0.1));
      const Pose2D local_pose{
          transform.transform.translation.x,
          transform.transform.translation.y,
          tf2::getYaw(transform.transform.rotation)};
      if (!std::isfinite(local_pose.x) || !std::isfinite(local_pose.y) ||
          !std::isfinite(local_pose.yaw)) {
        error = "local costmap transform contains a non-finite pose";
        return false;
      }
      return restaurant_navigation_safety::costmapCenterIsClear(
          *local_costmap_, local_pose, local_costmap_collision_threshold_, error);
    } catch (const tf2::TransformException& exception) {
      error = exception.what();
      return false;
    }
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
    return configureTeb(
        point.position_tolerance_m, point.yaw_tolerance_rad,
        teb_default_max_vel_x_, teb_default_max_vel_x_backwards_,
        teb_default_max_vel_theta_,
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

  bool configureObstacleLayer(ros::ServiceClient& client, const std::string& layer_name,
                              bool enabled) {
    dynamic_reconfigure::Reconfigure service;
    dynamic_reconfigure::BoolParameter parameter;
    parameter.name = "enabled";
    parameter.value = enabled;
    service.request.config.bools.push_back(parameter);
    if (!client.call(service)) {
      ROS_ERROR_STREAM("Failed to set " << layer_name << " enabled="
                       << (enabled ? "true" : "false") << ".");
      return false;
    }
    for (const auto& returned : service.response.config.bools) {
      if (returned.name == "enabled") {
        if (returned.value != enabled) {
          ROS_ERROR_STREAM(layer_name << " returned enabled="
                           << (returned.value ? "true" : "false")
                           << " after requesting " << (enabled ? "true" : "false") << ".");
          return false;
        }
        return true;
      }
    }
    ROS_ERROR_STREAM(layer_name << " did not confirm its enabled state.");
    return false;
  }

  bool setObstacleLayersEnabled(bool enabled, const std::string& label) {
    publishStop();
    const bool global_ok = configureObstacleLayer(
        global_obstacle_layer_client_, "global obstacle layer", enabled);
    const bool local_ok = configureObstacleLayer(
        local_obstacle_layer_client_, "local obstacle layer", enabled);
    if (!global_ok || !local_ok) {
      if (!enabled) {
        // 只暂停了一层时必须立即尝试恢复，不能带着半套实时避障继续任务。
        configureObstacleLayer(global_obstacle_layer_client_, "global obstacle layer", true);
        configureObstacleLayer(local_obstacle_layer_client_, "local obstacle layer", true);
        obstacle_layers_suspended_ = false;
      }
      publishEvent("PERCEPTION_ERROR", label,
                   enabled ? "obstacle_layers_resume_failed" :
                             "obstacle_layers_pause_failed");
      return false;
    }
    obstacle_layers_suspended_ = !enabled;
    publishEvent(enabled ? "PERCEPTION_RESUME" : "PERCEPTION_PAUSE", label,
                 enabled ? "dynamic_obstacle_layers_enabled" :
                           "arm_motion_excluded_from_dynamic_obstacles");
    return true;
  }

  bool waitForFreshNavigationPerception(const std::string& label) {
    std_srvs::Empty clear_request;
    if (!clear_costmaps_client_.call(clear_request)) {
      publishEvent("PERCEPTION_ERROR", label, "clear_costmaps_failed");
      ROS_ERROR_STREAM("Could not clear stale arm observations after " << label << ".");
      return false;
    }
    const ros::WallTime refresh_started = ros::WallTime::now();
    // 预检期间机械臂会先执行 idle binding，再刷新雷达与局部代价地图；弱电脑
    // 在 clear_costmaps 后重建静态层可能超过动作间的 1.2s 快速等待，因此此时
    // 复用 startup_timeout_s_，但新雷达和新 costmap 一到就立即放行，并非固定等满。
    // 比赛开始后才使用较短的动作恢复上限，并受剩余路线预算裁剪。
    const double allowed = route_started_
                               ? std::min(post_action_sensor_timeout_s_,
                                          remainingRouteSeconds())
                               : startup_timeout_s_;
    if (!(allowed > 0.0)) {
      publishEvent("PERCEPTION_ERROR", label, "route_budget_expired");
      return false;
    }
    const ros::WallTime deadline = refresh_started + ros::WallDuration(allowed);
    ros::WallTime first_fresh_scan;
    double local_costmap_update_hz = 3.0;
    if (!nh_.getParam("/move_base/local_costmap/update_frequency",
                      local_costmap_update_hz) ||
        !std::isfinite(local_costmap_update_hz) || local_costmap_update_hz <= 0.0) {
      local_costmap_update_hz = 3.0;
    }
    // costmap 在栅格内容不变时可以只维持内部更新，而不重复发布完整 OccupancyGrid。
    // 收到新雷达后等待三个内部更新周期（0.5~1.0s），即可确认 move_base 有机会
    // 消费恢复后的雷达；若期间收到新完整 costmap，仍执行更严格的车心硬碰撞复核。
    const double costmap_processing_wait_s = std::max(
        0.5, std::min(1.0, 3.0 / local_costmap_update_hz));
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publishStop();
      ros::spinOnce();
      if (first_fresh_scan.isZero() && last_scan_received_wall_ > refresh_started) {
        first_fresh_scan = last_scan_received_wall_;
      }
      const bool fresh_costmap_after_scan = !first_fresh_scan.isZero() &&
          last_local_costmap_received_wall_ > first_fresh_scan;
      if (fresh_costmap_after_scan) {
        std::string costmap_error;
        if (!localCostmapIsClear(costmap_error)) {
          publishEvent("PERCEPTION_ERROR", label, "fresh_costmap_hard_blocked");
          ROS_ERROR_STREAM("Fresh local costmap is unsafe after " << label << ": "
                           << costmap_error);
          return false;
        }
        publishEvent("PERCEPTION_READY", label, "fresh_scan_and_local_costmap");
        return true;
      }
      if (!first_fresh_scan.isZero() &&
          (ros::WallTime::now() - first_fresh_scan).toSec() >=
              costmap_processing_wait_s) {
        publishEvent("PERCEPTION_READY", label,
                     "fresh_scan_and_costmap_processing_cycles");
        ROS_INFO_STREAM("Fresh scan received after " << label
                        << "; the full local OccupancyGrid was unchanged and not republished. "
                        << "Waited " << costmap_processing_wait_s
                        << " s for move_base internal costmap processing.");
        return true;
      }
      rate.sleep();
    }
    publishStop();
    publishEvent("PERCEPTION_ERROR", label, "fresh_sensor_timeout");
    const ros::WallTime timed_out_at = ros::WallTime::now();
    const bool fresh_scan_seen = last_scan_received_wall_ > refresh_started;
    const bool fresh_costmap_seen = last_local_costmap_received_wall_ > refresh_started;
    const double scan_age_s = last_scan_received_wall_.isZero()
                                  ? -1.0
                                  : (timed_out_at - last_scan_received_wall_).toSec();
    const double costmap_age_s = last_local_costmap_received_wall_.isZero()
                                     ? -1.0
                                     : (timed_out_at - last_local_costmap_received_wall_).toSec();
    ROS_ERROR_STREAM("No fresh scan and local costmap arrived within " << allowed
                     << " s after " << label
                     << ". fresh_scan_seen=" << (fresh_scan_seen ? "true" : "false")
                     << ", fresh_costmap_seen=" << (fresh_costmap_seen ? "true" : "false")
                     << ", scan_age_s=" << scan_age_s
                     << ", costmap_age_s=" << costmap_age_s
                     << ", costmap_processing_wait_s=" << costmap_processing_wait_s << ".");
    return false;
  }

  bool restoreNavigationPerception(const std::string& label) {
    if (!setObstacleLayersEnabled(true, label)) {
      return false;
    }
    return waitForFreshNavigationPerception(label);
  }

  bool lookupBasePose(const std::string& frame, Pose2D& pose, std::string& error,
                      double maximum_age_s = -1.0) {
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform(frame, "base_footprint", ros::Time(0),
                                     ros::Duration(0.1));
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
      if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw)) {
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

  MotionSnapshot captureMotionSnapshot() {
    MotionSnapshot snapshot{};
    std::string map_error;
    std::string odom_error;
    const bool map_ok = lookupBasePose("map", snapshot.map_pose, map_error);
    const bool odom_ok = lookupBasePose("odom_combined", snapshot.odom_pose, odom_error);
    snapshot.valid = map_ok && odom_ok;
    if (!snapshot.valid) {
      ROS_WARN_STREAM("Could not capture arm-motion localization snapshot: map=" << map_error
                      << "; odom=" << odom_error);
    }
    return snapshot;
  }

  void reportArmMotionPoseShift(const MotionSnapshot& before, const MotionSnapshot& after,
                                const std::string& label) {
    if (!before.valid || !after.valid) {
      return;
    }
    const double map_distance = std::hypot(after.map_pose.x - before.map_pose.x,
                                           after.map_pose.y - before.map_pose.y);
    const double odom_distance = std::hypot(after.odom_pose.x - before.odom_pose.x,
                                            after.odom_pose.y - before.odom_pose.y);
    if (map_distance > 0.03 || odom_distance > 0.02) {
      const std::string detail = "map_shift_m=" + std::to_string(map_distance) +
                                 ",odom_shift_m=" + std::to_string(odom_distance);
      publishEvent("ARM_BASE_SHIFT", label, detail);
      if (map_distance > 0.03 && odom_distance <= 0.02) {
        ROS_WARN_STREAM(label << " changed the map pose by " << map_distance
                        << " m while odometry changed only " << odom_distance
                        << " m; the short exit will use odometry rather than AMCL distance.");
      } else {
        ROS_WARN_STREAM(label << " disturbed the reported base pose during arm motion: "
                        << detail << ".");
      }
    }
  }

  bool laserRetreatCorridorIsClear(double remaining_distance_m, std::string& error) {
    if (!scan_ || last_scan_received_wall_.isZero()) {
      error = "没有可用的 scan_filtered";
      return false;
    }
    const double scan_age_s = (ros::WallTime::now() - last_scan_received_wall_).toSec();
    const double maximum_scan_age_s = std::min(0.50, post_action_sensor_timeout_s_);
    if (!std::isfinite(scan_age_s) || scan_age_s < 0.0 || scan_age_s > maximum_scan_age_s) {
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

    // 不重新检查当前圆的最前缘；退出方向是车后方，首个被检查的未来车心
    // 已后移 2cm。这样允许机器人从边界附近向外离开，但任何后方硬障碍仍会急停。
    const double first_center_x = -std::min(0.02, remaining_distance_m);
    const double final_center_x = -remaining_distance_m;
    const double minimum_center_x = std::min(first_center_x, final_center_x);
    const double maximum_center_x = std::max(first_center_x, final_center_x);
    const double hard_radius = footprint_.radius_m + footprint_.safety_margin_m;
    double angle = scan_->angle_min;
    for (std::size_t index = 0; index < scan_->ranges.size(); ++index, angle += scan_->angle_increment) {
      const double range = static_cast<double>(scan_->ranges[index]);
      if (!std::isfinite(range) || range < scan_->range_min || range > scan_->range_max) {
        continue;
      }
      const tf2::Vector3 scan_point(range * std::cos(angle), range * std::sin(angle), 0.0);
      const tf2::Vector3 base_point = base_from_scan * scan_point;
      const double nearest_center_x = clampValue(base_point.x(), minimum_center_x,
                                                 maximum_center_x);
      const double distance_to_swept_centers = std::hypot(
          base_point.x() - nearest_center_x, base_point.y());
      if (distance_to_swept_centers <= hard_radius + 1e-6) {
        error = "后退扫掠圆检测到硬障碍：base=(" + std::to_string(base_point.x()) +
                ", " + std::to_string(base_point.y()) + ")m";
        return false;
      }
    }
    error.clear();
    return true;
  }

  bool staticReverseCorridorIsClear(double distance_m, std::string& error) {
    if (!map_ || !std::isfinite(distance_m) || distance_m <= 0.0) {
      error = "没有有效静态地图或后退距离";
      return false;
    }
    Pose2D start_map{};
    if (!lookupBasePose("map", start_map, error)) {
      return false;
    }
    // 当前 footprint 可能正被局部实时回波标成致命格；恢复的目的就是离开该处。
    // 静态图从后方 2cm 的首个未来车心开始检查，随后按半格间距扫到终点。
    const double first_distance = std::min(0.02, distance_m);
    const double spacing = std::max(
        0.005, static_cast<double>(map_->info.resolution) * 0.5);
    const std::size_t sample_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(
               std::max(0.0, distance_m - first_distance) / spacing)));
    for (std::size_t sample = 0; sample <= sample_count; ++sample) {
      const double ratio = static_cast<double>(sample) / sample_count;
      const double distance = first_distance + ratio * (distance_m - first_distance);
      const Pose2D pose{
          start_map.x - distance * std::cos(start_map.yaw),
          start_map.y - distance * std::sin(start_map.yaw),
          start_map.yaw};
      std::string footprint_error;
      if (!restaurant_navigation_safety::footprintIsClear(
              *map_, pose, footprint_, occupied_threshold_, footprint_error)) {
        error = "静态地图后退路径在 " + std::to_string(distance) +
                "m 处被阻塞：" + footprint_error;
        return false;
      }
    }
    error.clear();
    return true;
  }

  bool protectedReverseDistance(const std::string& label, double distance_m,
                                double speed_mps,
                                const std::string& event_prefix) {
    if (!std::isfinite(distance_m) || distance_m < 0.02 ||
        !std::isfinite(speed_mps) || speed_mps <= 0.0) {
      publishEvent(event_prefix + "_END", label, "invalid_distance_or_speed");
      return false;
    }
    std::string static_error;
    if (!staticReverseCorridorIsClear(distance_m, static_error)) {
      publishEvent(event_prefix + "_END", label, "static_path_blocked");
      ROS_ERROR_STREAM("Protected reverse for " << label
                       << " is blocked by the static map: " << static_error);
      return false;
    }

    move_base_.cancelAllGoals();
    publishStop();
    Pose2D start_odom{};
    std::string odom_error;
    if (!lookupBasePose("odom_combined", start_odom, odom_error)) {
      publishEvent(event_prefix + "_END", label, "odom_unavailable");
      ROS_ERROR_STREAM("Cannot start protected reverse for " << label << ": "
                       << odom_error);
      return false;
    }
    const double expected_duration = distance_m / speed_mps;
    const double allowed = std::min(
        std::max(2.0, expected_duration * 2.5 +
                          protected_reverse_timeout_margin_s_),
        remainingRouteSeconds());
    if (!(allowed > 0.0)) {
      publishEvent(event_prefix + "_END", label, "route_budget_expired");
      return false;
    }
    publishEvent(
        event_prefix + "_START", label,
        "distance_m=" + std::to_string(distance_m) +
            ",completion_tolerance_m=" +
            std::to_string(protected_reverse_completion_tolerance_m_) +
            ",timeout_s=" + std::to_string(allowed));

    const ros::WallTime deadline =
        std::isfinite(allowed)
            ? ros::WallTime::now() + ros::WallDuration(allowed)
            : ros::WallTime();
    Pose2D previous_odom = start_odom;
    double commanded_speed_mps = 0.0;
    ros::WallRate rate(20.0);
    while (ros::ok() &&
           (deadline.isZero() || ros::WallTime::now() < deadline)) {
      ros::spinOnce();
      std::string localization_error;
      if (!localizationIsHealthy(localization_error)) {
        publishStop();
        publishEvent(event_prefix + "_END", label, "localization_invalid");
        ROS_ERROR_STREAM("Localization failed during protected reverse for " << label
                         << ": " << localization_error);
        return false;
      }
      Pose2D current_odom{};
      if (!lookupBasePose("odom_combined", current_odom, odom_error)) {
        publishStop();
        publishEvent(event_prefix + "_END", label, "odom_lost");
        ROS_ERROR_STREAM("Odometry failed during protected reverse: " << odom_error);
        return false;
      }
      const double odom_step = std::hypot(current_odom.x - previous_odom.x,
                                          current_odom.y - previous_odom.y);
      if (!std::isfinite(odom_step) || odom_step > 0.08) {
        publishStop();
        publishEvent(event_prefix + "_END", label, "odom_jump");
        ROS_ERROR_STREAM("Odometry jumped " << odom_step
                         << " m during protected reverse.");
        return false;
      }
      previous_odom = current_odom;
      const double dx = current_odom.x - start_odom.x;
      const double dy = current_odom.y - start_odom.y;
      const double progress = -(dx * std::cos(start_odom.yaw) +
                                dy * std::sin(start_odom.yaw));
      const double lateral = -dx * std::sin(start_odom.yaw) +
                              dy * std::cos(start_odom.yaw);
      if (!std::isfinite(progress) || !std::isfinite(lateral) ||
          progress < -0.02 || std::fabs(lateral) > 0.06) {
        publishStop();
        publishEvent(event_prefix + "_END", label, "motion_deviation");
        ROS_ERROR_STREAM("Protected reverse deviated from its start heading: progress="
                         << progress << " m, lateral=" << lateral << " m.");
        return false;
      }
      // 上层已经在准备点前预留 1cm 停车余量；这里再允许 5mm 以内的里程计
      // 离散误差，避免实车已经安全退完约 94%～99% 却因一个采样周期进入故障保持。
      if (progress + protected_reverse_completion_tolerance_m_ >= distance_m) {
        publishStop();
        publishEvent(event_prefix + "_END", label,
                     "succeeded_m=" + std::to_string(progress) +
                         ",requested_m=" + std::to_string(distance_m) +
                         ",completion_tolerance_m=" +
                         std::to_string(protected_reverse_completion_tolerance_m_));
        return true;
      }
      const double remaining = distance_m - std::max(0.0, progress);
      std::string laser_error;
      if (!laserRetreatCorridorIsClear(remaining, laser_error)) {
        publishStop();
        publishEvent(event_prefix + "_END", label, "laser_hard_stop");
        ROS_ERROR_STREAM("Protected reverse stopped for " << label << ": "
                         << laser_error);
        return false;
      }
      geometry_msgs::Twist command;
      const double target_speed = std::min(
          speed_mps, std::max(0.03, remaining * 1.5));
      commanded_speed_mps = std::min(target_speed, commanded_speed_mps + 0.015);
      command.linear.x = -commanded_speed_mps;
      const double yaw_error = normalizeYaw(current_odom.yaw - start_odom.yaw);
      command.angular.z = clampValue(-1.5 * yaw_error, -0.25, 0.25);
      cmd_vel_pub_.publish(command);
      rate.sleep();
    }
    publishStop();
    publishEvent(event_prefix + "_END", label, "timed_out");
    ROS_ERROR_STREAM("Protected reverse timed out for " << label << ".");
    return false;
  }

  bool retreatDirectBaseMotion(const RoutePoint& current,
                               double forward_motion_m) {
    if (!std::isfinite(forward_motion_m)) {
      publishEvent("RETREAT_END", current.label, "direct_motion_non_finite");
      ROS_ERROR_STREAM("Cannot retreat after " << current.label
                       << ": recorded direct base motion is non-finite.");
      return false;
    }
    const double retreat_distance = std::max(0.0, forward_motion_m);
    // move_base 的路径可能弯曲，绝不能把“上一点到动作点”的坐标连线当作可倒放
    // 轨迹。这里只撤销本程序亲自下发并记录的直线前移：视觉对中或垃圾桶短直进。
    publishEvent(
        "RETREAT_PLAN", current.label,
        "recorded_direct_forward_m=" + std::to_string(retreat_distance));
    const double stop_tolerance_m = 0.01;
    const double commanded_distance = std::max(0.0, retreat_distance - stop_tolerance_m);
    if (commanded_distance < 0.02) {
      publishEvent("RETREAT_SKIP", current.label, "no_direct_forward_motion_to_undo");
      return true;
    }
    return protectedReverseDistance(current.label, commanded_distance,
                                    post_action_retreat_speed_mps_, "RETREAT");
  }

  void tagCallback(const apriltag_ros::AprilTagDetectionArray::ConstPtr& message) {
    last_tag_message_received_wall_ = ros::WallTime::now();
    if (expected_tag_id_ < 0) {
      return;
    }

    bool found = false;
    double nearest_z = 0.0;
    const ros::Time now = ros::Time::now();
    for (const auto& detection : message->detections) {
      if (!detection.id.empty() && detection.id.front() == expected_tag_id_) {
        const double candidate_x = detection.pose.pose.pose.position.x;
        const double candidate_z = detection.pose.pose.pose.position.z;
        const ros::Time candidate_stamp = detection.pose.header.stamp;
        const std::string& candidate_frame = detection.pose.header.frame_id;
        const bool timestamp_is_fresh = !candidate_stamp.isZero() && now >= candidate_stamp &&
            (now - candidate_stamp).toSec() <= tag_max_age_s_;
        if (std::isfinite(candidate_x) && std::isfinite(candidate_z) && candidate_z > 0.0 &&
            timestamp_is_fresh && !candidate_frame.empty() &&
            (!found || candidate_z < nearest_z)) {
          nearest_z = candidate_z;
          tag_x_ = candidate_x;
          tag_z_ = candidate_z;
          tag_pose_camera_.header = detection.pose.header;
          tag_pose_camera_.header.stamp = candidate_stamp;
          tag_pose_camera_.pose = detection.pose.pose.pose;
          last_tag_detection_stamp_ = candidate_stamp;
          found = true;
        }
      }
    }
    tag_visible_ = found;
    if (found) {
      last_tag_seen_ = last_tag_detection_stamp_;
      if (tag_history_.empty() ||
          tag_history_.back().stamp != last_tag_detection_stamp_) {
        tag_history_.push_back(TagSample{
            last_tag_detection_stamp_, ros::WallTime::now(),
            tag_pose_camera_.header.frame_id, tag_x_,
            tag_pose_camera_.pose.position.y, tag_z_});
        while (tag_history_.size() > 200) {
          tag_history_.pop_front();
        }
      }
    }
  }

  bool refreshActionLocalization(const RoutePoint& point) {
    publishStop();
    publishEvent("LOCALIZATION_REFRESH_START", point.label,
                 "requested_updates=" +
                     std::to_string(action_localization_refresh_count_));
    double allowed = action_localization_refresh_timeout_s_;
    if (route_started_) {
      allowed = std::min(allowed, remainingRouteSeconds());
    }
    if (!(allowed > 0.0)) {
      publishEvent("LOCALIZATION_REFRESH_END", point.label, "route_budget_expired");
      return false;
    }

    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(allowed);
    ros::WallRate rate(50.0);
    for (int index = 0; index < action_localization_refresh_count_; ++index) {
      const std::uint64_t previous_update_count = amcl_update_count_;
      std_srvs::Empty request;
      if (!amcl_nomotion_update_client_.call(request)) {
        publishEvent("LOCALIZATION_REFRESH_END", point.label,
                     "request_nomotion_update_failed");
        ROS_ERROR_STREAM("点 " << point.label << " 调用 AMCL 无运动更新失败。");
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
        ROS_ERROR_STREAM("点 " << point.label
                         << " 在 AMCL 无运动更新后没有收到新的 /amcl_pose。");
        return false;
      }
      publishEvent("LOCALIZATION_REFRESH_SAMPLE", point.label,
                   "sample=" + std::to_string(index + 1) + "/" +
                       std::to_string(action_localization_refresh_count_) +
                       ",position_std_m=" + std::to_string(amcl_position_std_m_) +
                       ",yaw_std_deg=" +
                       std::to_string(amcl_yaw_std_rad_ * 57.29577951308232));
    }

    // AMCL 协方差很小并不等于雷达真的与墙体重合；动作前必须再用静态地图
    // 独立复核。发现渐进漂移时会在停车状态下自动局部重定位并连续验收。
    if (!verifyOrRelocalizeAgainstStaticMap(point.label)) {
      publishEvent("LOCALIZATION_REFRESH_END", point.label,
                   "scan_map_verification_failed");
      return false;
    }
    std::string localization_error;
    if (!localizationIsHealthy(localization_error)) {
      publishEvent("LOCALIZATION_REFRESH_END", point.label, "localization_invalid");
      ROS_ERROR_STREAM("点 " << point.label
                       << " 完成无运动更新后定位仍无效：" << localization_error);
      return false;
    }
    publishEvent("LOCALIZATION_REFRESH_END", point.label,
                 "succeeded,position_std_m=" + std::to_string(amcl_position_std_m_) +
                     ",yaw_std_deg=" +
                     std::to_string(amcl_yaw_std_rad_ * 57.29577951308232));
    return true;
  }

  bool verifyActionGoalPose(const Pose2D& map_goal, const RoutePoint& point,
                             bool& outside_tolerance) {
    outside_tolerance = false;
    Pose2D current_map_pose{};
    std::string localization_error;
    if (!localizationIsHealthy(localization_error, &current_map_pose)) {
      publishEvent("ACTION_POSE_ERROR", point.label, "localization_invalid");
      ROS_ERROR_STREAM("Cannot verify the final action pose at " << point.label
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
      outside_tolerance = true;
      publishEvent("ACTION_POSE_ERROR", point.label, details);
      ROS_ERROR_STREAM("Action pose " << point.label << " is outside the independent final-pose "
                       << "tolerance: position=" << position_error << " m (limit "
                       << point.position_tolerance_m << " m), yaw="
                       << yaw_error * 57.29577951308232 << " deg (limit "
                       << point.yaw_tolerance_rad * 57.29577951308232
                       << " deg). The arm will not run.");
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
    if (!localizationIsHealthy(localization_error, &current_map_pose)) {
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

  static std::pair<double, double> objectInBaseAxes(
      const Pose2D& base_field_pose,
      const restaurant_route_config::ReferencePoint& object_field_point) {
    const double dx = object_field_point.x - base_field_pose.x;
    const double dy = object_field_point.y - base_field_pose.y;
    const double forward = std::cos(base_field_pose.yaw) * dx +
                           std::sin(base_field_pose.yaw) * dy;
    const double left = -std::sin(base_field_pose.yaw) * dx +
                        std::cos(base_field_pose.yaw) * dy;
    return std::make_pair(left, forward);
  }

  bool prepareArmPoseCompensation(const RoutePoint& point) {
    active_arm_correction_x_mm_ = 0.0;
    active_arm_correction_y_mm_ = 0.0;
    active_arm_correction_valid_ = false;
    if (point.operation.empty()) {
      return true;
    }
    if (!arm_pose_compensation_enabled_) {
      active_arm_correction_valid_ = true;
      publishEvent("ARM_POSE_COMPENSATION", point.label, "disabled,use_configured_xyz");
      return true;
    }
    if (point.task_reference_name.empty()) {
      publishEvent("ARM_POSE_COMPENSATION_ERROR", point.label,
                   "missing_task_reference");
      ROS_ERROR_STREAM("点 " << point.label
                       << " 没有解析出任务物体基准，无法计算机械臂相对补偿。");
      return false;
    }

    Pose2D current_map_pose{};
    std::string localization_error;
    if (!localizationIsHealthy(localization_error, &current_map_pose)) {
      publishEvent("ARM_POSE_COMPENSATION_ERROR", point.label, "localization_invalid");
      ROS_ERROR_STREAM("点 " << point.label
                       << " 计算机械臂补偿前定位无效：" << localization_error);
      return false;
    }
    const Pose2D current_field_pose = mapToField(current_map_pose);
    const std::pair<double, double> nominal =
        objectInBaseAxes(point.pose, point.task_reference_point);
    const std::pair<double, double> actual =
        objectInBaseAxes(current_field_pose, point.task_reference_point);
    const double correction_left_m = actual.first - nominal.first;
    const double correction_forward_m = actual.second - nominal.second;
    const double arm_x_right_correction_mm =
        armServiceXMillimetersFromRobotLeftMeters(correction_left_m);
    const double correction_m = std::hypot(correction_left_m, correction_forward_m);
    const double base_position_error_m = std::hypot(
        current_field_pose.x - point.pose.x, current_field_pose.y - point.pose.y);
    const double base_yaw_error_rad = std::fabs(
        normalizeYaw(current_field_pose.yaw - point.pose.yaw));
    const std::string details =
        "task_reference=" + point.task_reference_name +
        ",base_position_error_m=" + std::to_string(base_position_error_m) +
        ",base_yaw_error_deg=" +
        std::to_string(base_yaw_error_rad * 57.29577951308232) +
        ",base_correction_left_mm=" +
        std::to_string(correction_left_m * 1000.0) +
        ",arm_x_right_correction_mm=" +
        std::to_string(arm_x_right_correction_mm) +
        ",arm_y_forward_mm=" + std::to_string(correction_forward_m * 1000.0) +
        ",correction_m=" + std::to_string(correction_m);
    if (!std::isfinite(correction_m)) {
      publishEvent("ARM_POSE_COMPENSATION_ERROR", point.label, details);
      ROS_ERROR_STREAM("点 " << point.label << " 的机械臂平面补偿不是有限数。");
      return false;
    }
    // field/ROS 几何是左正；已由实机位置服务确认 ArmPosition.x 是右正。
    // 只在此边界取反，YAML 中已标定的固定机械臂 x 不得再次取反。
    active_arm_correction_x_mm_ = arm_x_right_correction_mm;
    active_arm_correction_y_mm_ = correction_forward_m * 1000.0;
    active_arm_correction_valid_ = true;
    publishEvent("ARM_POSE_COMPENSATION", point.label, details);
    ROS_INFO_STREAM("点 " << point.label
                    << " 机械臂相对补偿：车体左向残差="
                    << correction_left_m * 1000.0
                    << "mm，ArmPosition.x(右正)="
                    << active_arm_correction_x_mm_ << "mm，前向 y="
                    << active_arm_correction_y_mm_ << "mm。");
    return true;
  }

  void deriveArmSequenceTemplates() {
    trash_drop_template_valid_ = false;
    std::vector<ArmSequenceStep> sequence;
    std::string sequence_name;
    std::string error;
    if (!restaurant_arm_sequence::boundSequence(
            "drop_trash", arm_bindings_, arm_sequences_, sequence,
            sequence_name, error)) {
      ROS_WARN_STREAM("暂不能派生垃圾桶 task-frame 模板：" << error);
      return;
    }
    for (const ArmSequenceStep& step : sequence) {
      if (!step.task_frame ||
          (step.action != restaurant_arm_sequence::Action::kMove &&
           step.action != restaurant_arm_sequence::Action::kPath)) {
        continue;
      }
      trash_drop_pose_ = step.points.front();
      trash_drop_template_valid_ = true;
      break;
    }
    if (!trash_drop_template_valid_) {
      ROS_WARN("drop_trash binding 没有 frame: task 的移动点；"
               "普通动作表仍可执行，但桶内动态选点不可用。");
    }
  }

  bool buildTrashDropPlan(double bin_left_m, double bin_forward_m,
                          restaurant_trash_drop::DropPlan& plan,
                          std::string& error) const {
    if (!trash_drop_template_valid_) {
      error = "drop_trash binding 缺少 frame: task 的投放模板";
      return false;
    }
    return restaurant_trash_drop::findDropPlan(
        armServiceXMillimetersFromRobotLeftMeters(bin_left_m),
        bin_forward_m * 1000.0,
        trash_drop_pose_, trash_drop_region_config_,
        [this](double shift_x_mm, double shift_y_mm,
               std::string& sequence_error) {
          std::vector<ArmSequenceStep> resolved;
          std::string sequence_name;
          if (!resolveBoundArmSequence(
                  "drop_trash", shift_x_mm, shift_y_mm, 0.0,
                  resolved, sequence_name, sequence_error)) {
            return false;
          }
          return validateArmSequence(
              resolved, "arm_sequences/" + sequence_name,
              sequence_error);
        },
        plan, error);
  }

  RouteNavigationResult approachTrashBinDropRegion(std::size_t index) {
    const RoutePoint& current = route_points_[index];
    active_trash_drop_plan_ = restaurant_trash_drop::DropPlan();
    last_direct_base_forward_motion_m_ = 0.0;
    current_point_ = current.label;
    move_base_.cancelAllGoals();
    publishStop();

    if (current.operation != "drop_trash" ||
        current.task_reference_name != "bin" || !current.has_yaw) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "invalid_operation_heading_or_task_reference");
      ROS_ERROR_STREAM("垃圾桶区域接近要求 drop_trash、固定 yaw_deg，且内部任务基准"
                       "必须解析为 bin：" << current.label);
      return RouteNavigationResult::kUnsafeStop;
    }
    publishEvent("TRASH_DROP_REGION_START", current.label,
                 "staging_localization_and_guarded_forward_approach");

    // 垃圾桶低于雷达，最后短段不能靠实时回波对桶定位。先在外侧准备点用墙体
    // 雷达完成一次静态地图复核，再把桶心固定到 odom；随后即使 AMCL 有毫米级
    // 波动，直进距离和机械臂选点仍使用同一个连续坐标基准。
    if (!verifyOrRelocalizeAgainstStaticMap(current.label + "_bin_staging")) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "staging_localization_unverified");
      return RouteNavigationResult::kUnsafeStop;
    }

    Pose2D start_map{};
    std::string pose_error;
    Pose2D approach_start_odom{};
    if (!localizationIsHealthy(pose_error, &start_map) ||
        !lookupBasePose("odom_combined", approach_start_odom, pose_error,
                        vision_pick_odom_stale_timeout_s_)) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "staging_pose_unavailable:" + pose_error);
      ROS_ERROR_STREAM("垃圾桶区域接近无法取得准备点位姿：" << pose_error);
      return RouteNavigationResult::kUnsafeStop;
    }
    const Pose2D start_field = mapToField(start_map);
    const std::pair<double, double> bin_at_start =
        objectInBaseAxes(start_field, current.task_reference_point);
    const double initial_bin_distance_m =
        std::hypot(bin_at_start.first, bin_at_start.second);
    if (!std::isfinite(initial_bin_distance_m) ||
        bin_at_start.second <= 0.05) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "bin_not_in_front_at_staging");
      ROS_ERROR_STREAM("准备点的垃圾桶不在车头前方，拒绝盲目直进：left="
                       << bin_at_start.first << "m, forward="
                       << bin_at_start.second << "m。");
      return RouteNavigationResult::kUnsafeStop;
    }

    const double bin_odom_x =
        approach_start_odom.x +
        std::cos(approach_start_odom.yaw) * bin_at_start.second -
        std::sin(approach_start_odom.yaw) * bin_at_start.first;
    const double bin_odom_y =
        approach_start_odom.y +
        std::sin(approach_start_odom.yaw) * bin_at_start.second +
        std::cos(approach_start_odom.yaw) * bin_at_start.first;
    const double desired_odom_yaw = normalizeYaw(
        approach_start_odom.yaw + current.pose.yaw - start_field.yaw);
    const double initial_yaw_error = std::fabs(normalizeYaw(
        desired_odom_yaw - approach_start_odom.yaw));
    if (initial_yaw_error > trash_bin_yaw_tolerance_rad_) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "staging_yaw_outside_tolerance");
      ROS_WARN_STREAM("垃圾桶准备点航向偏差 "
                      << radiansToDegrees(initial_yaw_error)
                      << "° 超过区域直进门限，将跳过本次投放而不在桶前原地转圈。");
      return RouteNavigationResult::kSkipped;
    }

    const double expected_forward_m = std::max(
        0.0, initial_bin_distance_m - trash_bin_base_distance_max_m_);
    const double maximum_forward_m = std::max(
        0.0, initial_bin_distance_m - trash_bin_base_distance_min_m_);
    const double expected_duration_s =
        expected_forward_m / trash_bin_approach_speed_mps_;
    const double allowed_s = std::min(
        std::max(2.0, expected_duration_s * 2.0 +
                          trash_bin_approach_timeout_margin_s_),
        remainingRouteSeconds());
    if (!(allowed_s > 0.0)) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "route_budget_expired_before_start");
      return RouteNavigationResult::kUnsafeStop;
    }
    publishEvent(
        "TRASH_DROP_REGION_START", current.label,
        "initial_bin_distance_m=" + std::to_string(initial_bin_distance_m) +
            ",bin_left_m=" + std::to_string(bin_at_start.first) +
            ",bin_forward_m=" + std::to_string(bin_at_start.second) +
            ",target_distance_range_m=" +
            std::to_string(trash_bin_base_distance_min_m_) + ".." +
            std::to_string(trash_bin_base_distance_max_m_) +
            ",timeout_s=" + std::to_string(allowed_s));

    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(allowed_s);
    ros::WallTime next_candidate_check;
    Pose2D previous_odom = approach_start_odom;
    double progress_m = 0.0;
    double last_rejection_distance_m =
        std::numeric_limits<double>::infinity();

    const auto safely_skip = [&](const std::string& reason)
        -> RouteNavigationResult {
      publishStop();
      active_trash_drop_plan_ = restaurant_trash_drop::DropPlan();
      if (progress_m >= 0.02) {
        if (!protectedReverseDistance(
                current.label, progress_m, trash_bin_approach_speed_mps_,
                "TRASH_DROP_REGION_ROLLBACK")) {
          publishEvent("TRASH_DROP_REGION_END", current.label,
                       reason + ",rollback_failed");
          return RouteNavigationResult::kUnsafeStop;
        }
      }
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   reason + ",safely_skipped");
      return RouteNavigationResult::kSkipped;
    };

    ros::WallRate rate(20.0);
    while (ros::ok() && ros::WallTime::now() < deadline &&
           remainingRouteSeconds() > 0.0) {
      ros::spinOnce();
      Pose2D current_map{};
      std::string safety_error;
      if (!localizationIsHealthy(safety_error, &current_map)) {
        publishStop();
        publishEvent("TRASH_DROP_REGION_END", current.label,
                     "localization_invalid:" + safety_error);
        return RouteNavigationResult::kUnsafeStop;
      }
      Pose2D current_odom{};
      if (!lookupBasePose("odom_combined", current_odom, safety_error,
                          vision_pick_odom_stale_timeout_s_)) {
        publishStop();
        publishEvent("TRASH_DROP_REGION_END", current.label,
                     "odom_invalid:" + safety_error);
        return RouteNavigationResult::kUnsafeStop;
      }
      const double odom_step_m = std::hypot(
          current_odom.x - previous_odom.x,
          current_odom.y - previous_odom.y);
      if (!std::isfinite(odom_step_m) || odom_step_m > 0.08) {
        publishStop();
        publishEvent("TRASH_DROP_REGION_END", current.label, "odom_jump");
        return RouteNavigationResult::kUnsafeStop;
      }
      previous_odom = current_odom;

      const double odom_dx = current_odom.x - approach_start_odom.x;
      const double odom_dy = current_odom.y - approach_start_odom.y;
      progress_m = odom_dx * std::cos(approach_start_odom.yaw) +
                   odom_dy * std::sin(approach_start_odom.yaw);
      const double lateral_m =
          -odom_dx * std::sin(approach_start_odom.yaw) +
           odom_dy * std::cos(approach_start_odom.yaw);
      if (!std::isfinite(progress_m) || !std::isfinite(lateral_m) ||
          progress_m < -0.02) {
        publishStop();
        publishEvent("TRASH_DROP_REGION_END", current.label,
                     "straight_approach_deviation");
        return RouteNavigationResult::kUnsafeStop;
      }
      if (progress_m > maximum_forward_m +
                           protected_reverse_completion_tolerance_m_) {
        return safely_skip("minimum_bin_distance_reached");
      }
      if (std::fabs(lateral_m) > 0.06) {
        return safely_skip("straight_approach_lateral_limit_reached");
      }

      const double bin_dx = bin_odom_x - current_odom.x;
      const double bin_dy = bin_odom_y - current_odom.y;
      const double bin_forward_m =
          std::cos(current_odom.yaw) * bin_dx +
          std::sin(current_odom.yaw) * bin_dy;
      const double bin_left_m =
          -std::sin(current_odom.yaw) * bin_dx +
           std::cos(current_odom.yaw) * bin_dy;
      const double bin_distance_m = std::hypot(bin_left_m, bin_forward_m);
      const double yaw_error_rad = normalizeYaw(
          desired_odom_yaw - current_odom.yaw);
      if (!std::isfinite(bin_distance_m) || bin_forward_m <= 0.05 ||
          std::fabs(yaw_error_rad) > trash_bin_yaw_tolerance_rad_) {
        return safely_skip("bin_geometry_or_yaw_left_safe_envelope");
      }
      if (!restaurant_navigation_safety::footprintIsClear(
              *map_, current_map, footprint_, occupied_threshold_,
              safety_error)) {
        return safely_skip("current_static_footprint_blocked:" + safety_error);
      }

      if (bin_distance_m <= trash_bin_base_distance_max_m_ + 1e-6 &&
          bin_distance_m >= trash_bin_base_distance_min_m_ - 1e-6 &&
          (next_candidate_check.isZero() ||
           ros::WallTime::now() >= next_candidate_check ||
           bin_distance_m <= trash_bin_base_distance_min_m_ + 0.005)) {
        if (!visionScanMotionIsSafe(0.0, safety_error)) {
          return safely_skip("candidate_pose_laser_unsafe:" + safety_error);
        }
        restaurant_trash_drop::DropPlan candidate_plan;
        std::string plan_error;
        if (buildTrashDropPlan(bin_left_m, bin_forward_m,
                               candidate_plan, plan_error)) {
          publishStop();
          active_trash_drop_plan_ = candidate_plan;
          last_direct_base_forward_motion_m_ = std::max(0.0, progress_m);
          last_move_failure_ = MoveFailureKind::kNone;
          publishEvent(
              "TRASH_DROP_REGION_ACCEPTED", current.label,
              "base_distance_m=" + std::to_string(bin_distance_m) +
                  ",bin_left_m=" + std::to_string(bin_left_m) +
                  ",bin_forward_m=" + std::to_string(bin_forward_m) +
                  ",drop_x_mm=" +
                  std::to_string(candidate_plan.drop_pose.x) +
                  ",drop_y_mm=" +
                  std::to_string(candidate_plan.drop_pose.y) +
                  ",bin_offset_left_mm=" +
                  std::to_string(candidate_plan.bin_offset_left_mm) +
                  ",bin_offset_forward_mm=" +
                  std::to_string(candidate_plan.bin_offset_forward_mm) +
                  ",approach_progress_m=" + std::to_string(progress_m));
          publishEvent("TRASH_DROP_REGION_END", current.label, "succeeded");
          return RouteNavigationResult::kReached;
        }
        if (!std::isfinite(last_rejection_distance_m) ||
            std::fabs(last_rejection_distance_m - bin_distance_m) >= 0.01 ||
            bin_distance_m <= trash_bin_base_distance_min_m_ + 0.005) {
          publishEvent(
              "TRASH_DROP_REGION_CANDIDATE_REJECTED", current.label,
              "base_distance_m=" + std::to_string(bin_distance_m) +
                  ",reason=" + plan_error);
          last_rejection_distance_m = bin_distance_m;
        }
        next_candidate_check =
            ros::WallTime::now() + ros::WallDuration(0.15);
      }

      if (bin_distance_m <= trash_bin_base_distance_min_m_ + 0.002) {
        return safely_skip("no_reachable_arm_path_before_minimum_distance");
      }

      const double lookahead_m = std::max(
          0.01, trash_bin_approach_speed_mps_ * 0.25);
      const Pose2D predicted_map{
          current_map.x + lookahead_m * std::cos(current_map.yaw),
          current_map.y + lookahead_m * std::sin(current_map.yaw),
          current_map.yaw};
      if (!restaurant_navigation_safety::footprintIsClear(
              *map_, predicted_map, footprint_, occupied_threshold_,
              safety_error)) {
        return safely_skip("next_static_footprint_blocked:" + safety_error);
      }
      const double distance_to_minimum_m =
          bin_distance_m - trash_bin_base_distance_min_m_;
      const double commanded_linear_mps = std::min(
          trash_bin_approach_speed_mps_,
          std::max(0.02, distance_to_minimum_m * 0.8));
      if (!visionScanMotionIsSafe(commanded_linear_mps, safety_error)) {
        return safely_skip("laser_hard_stop:" + safety_error);
      }

      geometry_msgs::Twist command;
      command.linear.x = commanded_linear_mps;
      command.angular.z = clampValue(1.5 * yaw_error_rad, -0.18, 0.18);
      cmd_vel_pub_.publish(command);
      rate.sleep();
    }

    publishStop();
    if (!ros::ok() || remainingRouteSeconds() <= 0.0) {
      publishEvent("TRASH_DROP_REGION_END", current.label,
                   "route_budget_or_ros_shutdown");
      return RouteNavigationResult::kUnsafeStop;
    }
    return safely_skip("bounded_approach_timed_out");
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
    if (!localizationIsHealthy(error, &initial_map)) {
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
      if (!localizationIsHealthy(error, &current_map)) {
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
    if (localizationIsHealthy(error, &final_map)) {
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
    if (!localizationIsHealthy(error, &start_map)) {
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
      if (!localizationIsHealthy(error, &current_map)) {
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
      // 精确进场唯一允许的平移命令是正向速度；任何偏差都停车退出，
      // 绝不在本控制器里切换成倒车“补救”。
      command.linear.x = std::max(0.0, commanded_linear_mps);
      command.angular.z = commanded_angular_rps;
      cmd_vel_pub_.publish(command);
      rate.sleep();
    }
    publishStop();
    Pose2D final_map{};
    if (localizationIsHealthy(error, &final_map)) {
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
                     bool verify_action_pose = false,
                     bool* retryable_action_pose_error = nullptr) {
    last_move_failure_ = MoveFailureKind::kNone;
    if (retryable_action_pose_error != nullptr) {
      *retryable_action_pose_error = false;
    }
    current_point_ = point.label;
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
    if (!localizationIsHealthy(error, &current_map)) {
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
      if (!localizationIsHealthy(error, &current_map)) {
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
      if (!waitStopped(
              action_goal_settle_s_,
              point.label + " precision action pose settle")) {
        return failPrecisionMotion(
            point, "action_pose_settle", "stop_hold_failed", false);
      }
      if (!refreshActionLocalization(point)) {
        return failPrecisionMotion(
            point, "action_pose_refresh",
            "localization_refresh_failed", false);
      }
      bool outside_tolerance = false;
      if (!verifyActionGoalPose(target_map, point, outside_tolerance)) {
        if (retryable_action_pose_error != nullptr) {
          *retryable_action_pose_error = outside_tolerance;
        }
        last_move_failure_ = outside_tolerance
                                 ? MoveFailureKind::kNone
                                 : MoveFailureKind::kUnrecoverable;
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
                         bool verify_action_pose = false,
                         bool* retryable_action_pose_error = nullptr) {
    if (point.motion_mode == "precision_approach") {
      return movePrecision(
          point, verify_action_pose, retryable_action_pose_error);
    }
    return point.has_yaw
               ? moveTo(
                     point.pose, point, verify_action_pose,
                     retryable_action_pose_error)
               : moveTransit(point);
  }

  bool moveTo(const Pose2D& field_pose, const RoutePoint& point,
              bool verify_action_pose = false,
              bool* retryable_action_pose_error = nullptr) {
    const std::string& label = point.label;
    last_move_failure_ = MoveFailureKind::kNone;
    if (retryable_action_pose_error != nullptr) {
      *retryable_action_pose_error = false;
    }
    current_point_ = label;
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
    if (!localizationIsHealthy(initial_localization_error, &initial_map_pose)) {
      const bool relocalizable_jump =
          initial_localization_error.find("localization jump:") == 0;
      last_move_failure_ = relocalizable_jump
                               ? MoveFailureKind::kRecoverableNavigation
                               : MoveFailureKind::kUnrecoverable;
      publishStop();
      publishEvent("NAV_END", label,
                   relocalizable_jump
                       ? "initial_localization_jump_recovery"
                       : "initial_localization_invalid");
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
    // timeout_s=0 且整场时限也关闭时，allowed 为正无穷。ROS Duration 不能安全
    // 表示无穷时间，因此统一用零 WallTime 作为“无点级截止时间”的哨兵。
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
      if (!localizationIsHealthy(localization_error, &current_map_pose)) {
        const bool relocalizable_jump =
            localization_error.find("localization jump:") == 0;
        last_move_failure_ = relocalizable_jump
                                 ? MoveFailureKind::kRecoverableNavigation
                                 : MoveFailureKind::kUnrecoverable;
        move_base_.cancelGoal();
        publishStop();
        publishEvent("NAV_END", label,
                     relocalizable_jump ? "localization_jump_recovery"
                                        : "localization_invalid");
        ROS_ERROR_STREAM("Localization became invalid while navigating to " << label
                         << ": " << localization_error);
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
          ROS_WARN_STREAM("Navigation to " << label << " made no measurable progress for "
                          << localization_recovery_config_.stall_timeout_s
                          << " s; entering bounded automatic localization recovery.");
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
      ROS_ERROR_STREAM(
          (route_budget_expired ? "Route budget expired while navigating to "
                                : "Point arrival timeout expired while navigating to ")
          << label << ".");
      move_base_.cancelGoal();
      publishStop();
      publishEvent("NAV_END", label,
                   route_budget_expired ? "route_budget_expired"
                                        : "point_timeout_expired");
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
      publishEvent("NAV_END", label, "failed:" + move_base_.getState().toString());
      ROS_ERROR_STREAM("move_base failed at " << label << ": " << move_base_.getState().toString());
      return false;
    }
    if (verify_action_pose) {
      publishEvent("ACTION_POSE_SETTLE", label,
                   "duration_s=" + std::to_string(action_goal_settle_s_));
      if (!waitStopped(action_goal_settle_s_, label + " action pose settle")) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishEvent("NAV_END", label, "action_pose_settle_failed");
        return false;
      }
      if (!refreshActionLocalization(point)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishEvent("NAV_END", label, "action_localization_refresh_failed");
        return false;
      }
      bool outside_tolerance = false;
      if (!verifyActionGoalPose(map_pose, point, outside_tolerance)) {
        if (retryable_action_pose_error != nullptr) {
          *retryable_action_pose_error = outside_tolerance;
        }
        publishEvent("NAV_END", label, "action_pose_verification_failed");
        return false;
      }
    }
    publishEvent("NAV_END", label, "succeeded");
    return true;
  }

  bool moveToActionWithRecovery(const RoutePoint& current) {
    for (int same_point_attempt = 0;
         same_point_attempt <= action_goal_same_point_retries_;
         ++same_point_attempt) {
      bool retryable_pose_error = false;
      if (executeMotionMode(
              current, true, &retryable_pose_error)) {
        return true;
      }
      if (last_move_failure_ == MoveFailureKind::kRecoverableNavigation) {
        // ABORTED、超时和停滞统一交给通用恢复；它会清图、重定位并让
        // move_base 重新规划，不能假设来路是一条可以盲目倒放的直线。
        return false;
      }
      if (!retryable_pose_error) {
        return false;
      }
      if (same_point_attempt < action_goal_same_point_retries_) {
        publishEvent("ACTION_POSE_RETRY", current.label,
                     "same_point_attempt=" +
                         std::to_string(same_point_attempt + 1) + "/" +
                         std::to_string(action_goal_same_point_retries_));
        ROS_WARN_STREAM("Action pose " << current.label
                        << " is slightly outside tolerance; retrying the same move_base goal ("
                        << same_point_attempt + 1 << "/"
                        << action_goal_same_point_retries_ << ").");
      }
    }

    publishEvent("ACTION_POSE_RECOVERY_EXHAUSTED", current.label,
                 "same_point_retries=" +
                     std::to_string(action_goal_same_point_retries_) +
                     ",handoff=generic_navigation_recovery");
    ROS_ERROR_STREAM("Action pose recovery exhausted at " << current.label
                     << " after same-point retries; handing off to generic navigation recovery.");
    last_move_failure_ = MoveFailureKind::kRecoverableNavigation;
    return false;
  }

  bool refreshNavigationForRecovery(const std::string& label) {
    move_base_.cancelAllGoals();
    publishStop();
    // 先判断“地图偏了”还是“路径真的走不通”。若 scan-map 不一致，停车完成
    // 有界局部重定位；验证成功后才清代价地图并重发目标。
    if (!verifyOrRelocalizeAgainstStaticMap(label)) {
      publishEvent("NAV_RECOVERY_REFRESH", label,
                   "scan_map_localization_unsafe");
      return false;
    }
    std_srvs::Empty clear_request;
    const ros::WallTime started = ros::WallTime::now();
    if (!clear_costmaps_client_.call(clear_request)) {
      publishEvent("NAV_RECOVERY_REFRESH", label, "clear_costmaps_failed");
      ROS_ERROR_STREAM("Navigation recovery could not clear costmaps at " << label << ".");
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
      // 完整 OccupancyGrid 内容不变时可能不重新发布。新雷达到达后仍等待至少
      // 0.35s，让 move_base 的内部 obstacle layer 完成一次清除和重新标记。
      if (!fresh_scan_time.isZero() &&
          (ros::WallTime::now() - fresh_scan_time).toSec() >= 0.35) {
        std::string localization_error;
        if (!localizationIsHealthy(localization_error)) {
          publishEvent("NAV_RECOVERY_REFRESH", label, "localization_invalid");
          ROS_ERROR_STREAM("Navigation recovery localization is invalid at " << label
                           << ": " << localization_error);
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
    ROS_ERROR_STREAM("Navigation recovery did not receive a fresh scan at " << label << ".");
    return false;
  }

  bool visionPickupTarget(const RoutePoint& point, int& tag_id,
                          VisionPickTarget& target) const {
    if (point.operation == "collect_cup") {
      tag_id = 1;
      target = cup_vision_target_;
      return true;
    }
    if (point.operation == "pick_trash") {
      tag_id = 2;
      target = trash_vision_target_;
      return true;
    }
    tag_id = -1;
    return false;
  }

  bool probeVisionHandoff(const RoutePoint& point, int tag_id,
                          const VisionPickTarget& target,
                          const Pose2D& approach_start_odom) {
    publishStop();
    clearTagTracking();
    expected_tag_id_ = tag_id;
    publishEvent("VISION_HANDOFF_PROBE", point.label,
                 "tag=" + std::to_string(tag_id) +
                     ",timeout_s=" +
                     std::to_string(vision_pick_handoff_timeout_s_));

    TagSample sample{};
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(vision_pick_handoff_timeout_s_);
    const bool received = waitForFreshTagMedian(
        ros::Time(0), vision_pick_post_pulse_frames_,
        vision_pick_handoff_timeout_s_, point.label, "vision_handoff_probe",
        sample, deadline, &approach_start_odom, false);
    if (!received) {
      clearTagTracking();
      publishEvent("VISION_HANDOFF_FALLBACK", point.label,
                   "tag_batch_unavailable_use_map_action_goal");
      return false;
    }

    std::pair<double, double> object_arm{};
    std::string transform_error;
    if (!tagObjectInArmAxes(tag_id, sample, object_arm, transform_error)) {
      clearTagTracking();
      publishEvent("VISION_HANDOFF_FALLBACK", point.label,
                   "tag_tf_unavailable_use_map_action_goal," + transform_error);
      ROS_WARN_STREAM("点 " << point.label
                      << " 的 Tag 坐标无法换算到机械臂基座，回退到地图动作点："
                      << transform_error);
      return false;
    }
    const double target_left_m =
        robotLeftMetersFromArmServiceXMillimeters(target.x);
    const double lateral_error_m = object_arm.first - target_left_m;
    const double distance_error_m = object_arm.second - target.y / 1000.0;
    const double required_translation_m =
        std::hypot(lateral_error_m, distance_error_m);
    const double desired_yaw_rad = std::atan2(
        lateral_error_m, std::max(0.05, object_arm.second));
    const double maximum_yaw_rad = std::min(
        degreesToRadians(vision_pick_max_yaw_deg_),
        tag_max_alignment_yaw_rad_);
    const bool finite = std::isfinite(object_arm.first) &&
                        std::isfinite(object_arm.second) &&
                        std::isfinite(required_translation_m) &&
                        std::isfinite(desired_yaw_rad);
    const bool inside_visual_envelope =
        finite && object_arm.second > 0.05 &&
        std::fabs(desired_yaw_rad) <= maximum_yaw_rad + 1e-6;

    std::ostringstream details;
    details << "tag=" << tag_id
            << ",object_left_m=" << object_arm.first
            << ",object_forward_m=" << object_arm.second
            << ",left_error_m=" << lateral_error_m
            << ",forward_error_m=" << distance_error_m
            << ",required_translation_m=" << required_translation_m
            << ",desired_yaw_deg=" << radiansToDegrees(desired_yaw_rad)
            << ",translation_policy=incremental_scan_map_odom_guarded"
            << ",yaw_limit_deg=" << radiansToDegrees(maximum_yaw_rad);
    clearTagTracking();
    if (!inside_visual_envelope) {
      publishEvent("VISION_HANDOFF_FALLBACK", point.label,
                   "outside_visual_motion_envelope," + details.str());
      ROS_INFO_STREAM("点 " << point.label
                      << " 的 Tag 已可见，但目标不在车头前方或所需转角超出视觉运动包络；"
                         "自动继续使用地图动作点。"
                      << details.str());
      return false;
    }

    publishEvent("VISION_HANDOFF_ACCEPTED", point.label,
                 "visual_motion_can_reach_nominal_center," + details.str());
    ROS_INFO_STREAM(
        "点 " << point.label
        << " 在准备点取得连续 Tag，跳过 move_base 最后短段并由视觉把底盘对中："
        << details.str());
    return true;
  }

  bool attemptRoutePointOnce(std::size_t index) {
    const RoutePoint& current = route_points_[index];
    active_vision_handoff_ = false;
    if (!current.operation.empty()) {
      Pose2D approach_start_odom{};
      std::string odom_error;
      const bool approach_start_valid = lookupBasePose(
          "odom_combined", approach_start_odom, odom_error);
      if (!approach_start_valid) {
        ROS_WARN_STREAM("Could not record odometry before approaching " << current.label
                        << ": " << odom_error);
      }
      int handoff_tag_id = -1;
      VisionPickTarget handoff_target{};
      if (approach_start_valid && use_vision_alignment_ &&
          vision_pick_handoff_enabled_ &&
          visionPickupTarget(current, handoff_tag_id, handoff_target)) {
        if (probeVisionHandoff(current, handoff_tag_id, handoff_target,
                             approach_start_odom)) {
          active_vision_handoff_ = true;
          last_move_failure_ = MoveFailureKind::kNone;
          current_point_ = current.label;
          return true;
        }
      }
      return moveToActionWithRecovery(current);
    }
    return executeMotionMode(current);
  }

  bool backtrackToEarlierRoutePoint(std::size_t failed_index,
                                    int first_offset) {
    if (failed_index == 0) {
      return false;
    }
    const int maximum_offset = std::min<int>(
        navigation_failure_max_backtrack_points_,
        static_cast<int>(failed_index));
    for (int offset = std::max(1, first_offset);
         offset <= maximum_offset; ++offset) {
      const RoutePoint& configured_anchor = route_points_[failed_index - offset];
      Pose2D current_map{};
      std::string localization_error;
      if (!localizationIsHealthy(localization_error, &current_map)) {
        last_move_failure_ = MoveFailureKind::kUnrecoverable;
        publishEvent("NAV_RECOVERY_BACKTRACK_END", route_points_[failed_index].label,
                     "localization_invalid");
        return false;
      }
      const Pose2D current_field = mapToField(current_map);
      const double dx = configured_anchor.pose.x - current_field.x;
      const double dy = configured_anchor.pose.y - current_field.y;
      const double distance = std::hypot(dx, dy);
      if (distance <= std::max(0.03, configured_anchor.position_tolerance_m)) {
        publishEvent("NAV_RECOVERY_BACKTRACK_END", route_points_[failed_index].label,
                     "already_at=" + configured_anchor.label);
        last_move_failure_ = MoveFailureKind::kNone;
        return true;
      }

      RoutePoint recovery_anchor = configured_anchor;
      recovery_anchor.operation.clear();
      recovery_anchor.task_reference_name.clear();
      recovery_anchor.task_reference_point =
          restaurant_route_config::ReferencePoint{0.0, 0.0};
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
      if (last_move_failure_ != MoveFailureKind::kRecoverableNavigation) {
        return false;
      }
      if (!refreshNavigationForRecovery(route_points_[failed_index].label)) {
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
      if (attemptRoutePointOnce(index)) {
        // 普通过渡点到站后也用新鲜 scan-map 更新可信 odom 锚点。若这一步
        // 纠正了定位，当前目标是在旧 AMCL 坐标下完成的，必须用新定位再走
        // 一次同一点，不能把修正后的偏差直接带进下一段。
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
                // scan-map 候选已经唯一、完整 footprint 已通过并连续两帧验收。
                // 若第二次修正后的真实位置仍在当前普通点容差内，继续路线比无条件
                // 停机更合理；可信 map/odom 锚点已由重定位器同步更新。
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
              // 第二次修正后若还不在目标容差内，只允许再走一次目标；下一次到站
              // 若无需修正即可完成，若需要第三次修正则触发下面的有限安全上限。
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
        const bool backed_off = protectedReverseDistance(
            current.label, navigation_failure_backoff_m_,
            navigation_failure_backoff_speed_mps_, "NAV_RECOVERY_BACKOFF");
        if (!backed_off) {
          ROS_WARN_STREAM("Short protected backoff was unavailable at " << current.label
                          << "; trying move_base route backtracking without blind motion.");
        }
        const bool backtracked = backtrackToEarlierRoutePoint(
            index, std::min(backtrack_cycle,
                            navigation_failure_max_backtrack_points_));
        if (backtracked) {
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
      // 比赛开始后无人可以调用 /retry。最后再独立验证一次定位：定位可信时
      // 自动放弃这个得分/过渡点并继续；定位无法证明安全时才进入零速终态。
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
      ROS_WARN_STREAM("All bounded attempts to reach " << current.label
                      << " were exhausted. Localization is independently verified, so the "
                         "competition route will skip this point automatically.");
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
    if (!localizationIsHealthy(localization_error, &current_map_pose)) {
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
      // 使用机器人真实位置到目标的切线，而不是 YAML 上一行。这样自动跳过某点后，
      // 下一目标仍会获得正确的顺滑航向，不会朝着被跳过点“倒车入库”。
      path_aligned_pose.yaw = std::atan2(dy, dx);
    }
    return moveTo(path_aligned_pose, target);
  }

  bool executeRouteOperation(const RoutePoint& point, bool& carrying_trash,
                             int& completed_tasks) {
    if (point.operation.empty()) {
      return true;
    }
    if (point.operation == "collect_cup") {
      const bool succeeded = grabObject(
          1, cup_vision_target_, "collect_cup", point.label,
          point.task_reference_name);
      if (succeeded) {
        ++completed_tasks;
        return true;
      }
      return recoverFromTaskFailure(point.label);
    }
    if (point.operation == "pick_trash") {
      if (carrying_trash) {
        // 若上一垃圾桶目标被自动跳过，优先保住夹爪中的垃圾并前往后续投放点；
        // 不能为了第二块垃圾而把当前载荷当成致命状态。
        publishEvent("ACTION_SKIP", point.label,
                     "pick_trash:previous_payload_still_carried");
        ROS_WARN_STREAM("Skipping the pickup at " << point.label
                        << " because a previous trash payload is still carried; the route "
                           "will continue toward the next drop point.");
        return true;
      }
      if (grabObject(
              2, trash_vision_target_, "pick_trash", point.label)) {
        carrying_trash = true;
        return true;
      }
      carrying_trash = false;
      return recoverFromTaskFailure(point.label);
    }
    if (point.operation == "pick_trash_blind") {
      if (carrying_trash) {
        publishEvent("ACTION_SKIP", point.label,
                     "pick_trash_blind:previous_payload_still_carried");
        ROS_WARN_STREAM("Skipping blind pickup at " << point.label
                        << " because a previous trash payload is still carried.");
        return true;
      }
      publishEvent("ACTION_START", point.label, "grab_trash_blind_no_vision");
      publishEvent("PERCEPTION_PAUSE", point.label,
                   "arm_motion_excluded_from_dynamic_obstacles");
      if (executeBoundArmSequence(
              "pick_trash", point.label,
              last_vision_task_offset_x_mm_, last_vision_task_offset_y_mm_, 0.0)) {
        carrying_trash = true;
        publishEvent("ACTION_END", point.label, "grab_trash_blind:succeeded");
        return true;
      }
      carrying_trash = false;
      publishEvent("ACTION_END", point.label, "grab_trash_blind:sequence_failed");
      return recoverFromTaskFailure(point.label);
    }
    if (point.operation == "drop_trash") {
      if (!carrying_trash) {
        publishEvent("ACTION_SKIP", point.label, "trash_drop:no_payload");
        ROS_WARN_STREAM("Skipping " << point.label
                        << " because the matching trash pickup did not succeed.");
        return true;
      }
      const bool succeeded = placeTrash(point.label);
      carrying_trash = false;
      if (succeeded) {
        ++completed_tasks;
        return true;
      }
      return recoverFromTaskFailure(point.label);
    }
    ROS_ERROR_STREAM("执行阶段遇到不受支持的 do 指令：" << point.operation);
    return false;
  }

  double tagObjectForwardOffset(int tag_id) const {
    return tag_id == 1 ? cup_tag_to_object_forward_m_
                       : trash_tag_to_object_forward_m_;
  }

  double tagGraspLeftOffset(int tag_id) const {
    return tag_id == 1 ? cup_grasp_left_offset_m_
                       : trash_grasp_left_offset_m_;
  }

  bool tagObjectInArmAxes(int tag_id, const TagSample& sample,
                          std::pair<double, double>& object_arm,
                          std::string& error) const {
    if (sample.frame_id.empty() || sample.stamp.isZero()) {
      error = "Tag 样本缺少坐标系或时间戳";
      return false;
    }

    geometry_msgs::PointStamped camera_point;
    camera_point.header.frame_id = sample.frame_id;
    camera_point.header.stamp = sample.stamp;
    camera_point.point.x = sample.x;
    camera_point.point.y = sample.y;
    camera_point.point.z = sample.z;
    geometry_msgs::PointStamped arm_point;
    try {
      const geometry_msgs::TransformStamped transform =
          tf_buffer_.lookupTransform(vision_arm_frame_, sample.frame_id,
                                     sample.stamp, ros::Duration(0.10));
      tf2::doTransform(camera_point, arm_point, transform);
    } catch (const tf2::TransformException& exception) {
      error = std::string("相机点无法变换到 ") + vision_arm_frame_ +
              "：" + exception.what();
      return false;
    }
    if (!std::isfinite(arm_point.point.x) ||
        !std::isfinite(arm_point.point.y) ||
        !std::isfinite(arm_point.point.z)) {
      error = "相机到机械臂 TF 得到非有限坐标";
      return false;
    }

    // arm_base_link 遵循 ROS：x 向前、y 向左、z 向上。这里只使用 Tag 中心点；
    // 二维码四元数/角度完全不进入底盘或机械臂控制。物体相对 Tag 的固定几何
    // 也在机械臂坐标系中叠加，避免把相机光学轴误当作机械臂前向。
    object_arm.first = arm_point.point.y + tag_to_object_left_m_ +
                       tagGraspLeftOffset(tag_id);
    object_arm.second = arm_point.point.x + tagObjectForwardOffset(tag_id);
    error.clear();
    return true;
  }

  static double medianValue(std::vector<double> values) {
    if (values.empty()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    std::sort(values.begin(), values.end());
    const std::size_t middle = values.size() / 2;
    if (values.size() % 2 == 1) {
      return values[middle];
    }
    return 0.5 * (values[middle - 1] + values[middle]);
  }

  bool waitForFreshTagMedian(const ros::Time& minimum_stamp, int frame_count,
                             double timeout_s, const std::string& label,
                             const std::string& reason, TagSample& result,
                             const ros::WallTime& hard_deadline = ros::WallTime(),
                             const Pose2D* alignment_start_odom = nullptr,
                             bool timeout_is_error = true) {
    const ros::WallTime started = ros::WallTime::now();
    const ros::WallTime expected_deadline =
        started + ros::WallDuration(timeout_s);
    const ros::WallTime deadline =
        hard_deadline.isZero() ? expected_deadline : hard_deadline;
    std::set<std::uint64_t> seen;
    std::vector<TagSample> samples;
    bool recovery_wait_logged = false;
    int reset_count = 0;
    ros::WallRate rate(30.0);
    while (ros::ok() && ros::WallTime::now() < deadline &&
           remainingRouteSeconds() > 0.0) {
      publishStop();
      ros::spinOnce();
      const ros::WallTime now = ros::WallTime::now();
      if (alignment_start_odom != nullptr) {
        Pose2D current_odom{};
        std::string safety_error;
        if (!visionAlignmentMotionSince(
                *alignment_start_odom, current_odom, safety_error) ||
            !visionScanMotionIsSafe(0.0, safety_error)) {
          publishEvent("TAG_BATCH_SAFETY_FAILED", label,
                       "reason=" + reason + ",error=" + safety_error);
          ROS_ERROR_STREAM("Tag 停车等待安全门禁失败：" << safety_error);
          return false;
        }
      }
      for (const TagSample& sample : tag_history_) {
        if (sample.stamp <= minimum_stamp ||
            (now - sample.received_wall).toSec() > 1.0 ||
            !seen.insert(sample.stamp.toNSec()).second) {
          continue;
        }
        if (!samples.empty()) {
          const double gap_s =
              (sample.received_wall - samples.back().received_wall).toSec();
          if (gap_s > vision_pick_tag_batch_max_gap_s_) {
            publishEvent(
                "TAG_BATCH_RESET", label,
                "reason=" + reason + ",gap_s=" + std::to_string(gap_s) +
                    ",discarded_frames=" + std::to_string(samples.size()) +
                    ",reset_count=" + std::to_string(++reset_count));
            samples.clear();
          }
        }
        samples.push_back(sample);
      }
      if (samples.size() >= static_cast<std::size_t>(frame_count)) {
        const std::size_t first = samples.size() - static_cast<std::size_t>(frame_count);
        std::vector<double> xs;
        std::vector<double> ys;
        std::vector<double> zs;
        xs.reserve(static_cast<std::size_t>(frame_count));
        ys.reserve(static_cast<std::size_t>(frame_count));
        zs.reserve(static_cast<std::size_t>(frame_count));
        ros::Time newest_stamp;
        std::string frame_id;
        for (std::size_t index = first; index < samples.size(); ++index) {
          if (samples[index].frame_id.empty() ||
              (!frame_id.empty() && samples[index].frame_id != frame_id)) {
            publishEvent("TAG_BATCH_FRAME_REJECTED", label,
                         "reason=" + reason + ",frame_id=" +
                             samples[index].frame_id);
            ROS_ERROR_STREAM("Tag 批次包含空坐标系或混合坐标系，拒绝用于底盘对中。");
            return false;
          }
          frame_id = samples[index].frame_id;
          xs.push_back(samples[index].x);
          ys.push_back(samples[index].y);
          zs.push_back(samples[index].z);
          newest_stamp = std::max(newest_stamp, samples[index].stamp);
        }
        result = TagSample{newest_stamp, now, frame_id, medianValue(xs),
                           medianValue(ys), medianValue(zs)};
        publishEvent(
            "TAG_BATCH", label,
            "reason=" + reason + ",frames=" + std::to_string(frame_count) +
                ",tag_x_right_m=" + std::to_string(result.x) +
                ",tag_z_forward_m=" + std::to_string(result.z));
        return true;
      }
      if (!recovery_wait_logged && !hard_deadline.isZero() &&
          now >= expected_deadline && deadline > expected_deadline) {
        publishEvent(
            "TAG_BATCH_RECOVERY_WAIT", label,
            "reason=" + reason +
                ",collected_frames=" + std::to_string(samples.size()) +
                ",required_frames=" + std::to_string(frame_count) +
                ",expected_timeout_s=" + std::to_string(timeout_s) +
                ",remaining_s=" +
                std::to_string(std::max(0.0, (deadline - now).toSec())));
        recovery_wait_logged = true;
      }
      rate.sleep();
    }
    publishStop();
    const double waited_s = (ros::WallTime::now() - started).toSec();
    publishEvent(
        "TAG_BATCH_TIMEOUT", label,
        "reason=" + reason +
            ",collected_frames=" + std::to_string(samples.size()) +
            ",required_frames=" + std::to_string(frame_count) +
            ",waited_s=" + std::to_string(waited_s) +
            ",batch_resets=" + std::to_string(reset_count));
    if (timeout_is_error) {
      ROS_ERROR_STREAM(reason << " 在 " << waited_s << "s 内只取得 "
                       << samples.size() << "/" << frame_count
                       << " 个连续的新 Tag " << expected_tag_id_ << " 帧。");
    } else {
      ROS_INFO_STREAM(reason << " 在 " << waited_s << "s 内未取得 "
                      << frame_count << " 个连续的新 Tag " << expected_tag_id_
                      << " 帧，将自动使用地图末段。当前帧数=" << samples.size() << "。");
    }
    return false;
  }

  bool visionScanMotionIsSafe(double linear_mps, std::string& error) {
    if (!scan_ || last_scan_received_wall_.isZero()) {
      error = "没有可用的 scan_filtered";
      return false;
    }
    const double scan_age_s =
        (ros::WallTime::now() - last_scan_received_wall_).toSec();
    if (!std::isfinite(scan_age_s) || scan_age_s < 0.0 ||
        scan_age_s > vision_pick_scan_stale_timeout_s_) {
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

    const double hard_radius =
        vision_pick_robot_radius_m_ + vision_pick_safety_margin_m_;
    const double lookahead = std::fabs(linear_mps) * 0.5 +
        (std::fabs(linear_mps) > 1e-6 ? 0.02 : 0.0);
    double minimum_center_x = std::min(0.0, linear_mps * 0.5);
    double maximum_center_x = std::max(0.0, linear_mps * 0.5);
    if (linear_mps >= 0.0) {
      maximum_center_x = std::max(maximum_center_x, lookahead);
    } else {
      minimum_center_x = std::min(minimum_center_x, -lookahead);
    }

    int valid_points = 0;
    double angle = scan_->angle_min;
    for (std::size_t index = 0; index < scan_->ranges.size();
         ++index, angle += scan_->angle_increment) {
      const double range = static_cast<double>(scan_->ranges[index]);
      if (!std::isfinite(range) || range < scan_->range_min ||
          range > std::min<double>(scan_->range_max, 1.0)) {
        continue;
      }
      ++valid_points;
      const tf2::Vector3 scan_point(
          range * std::cos(angle), range * std::sin(angle), 0.0);
      const tf2::Vector3 base_point = base_from_scan * scan_point;
      const double nearest_center_x = clampValue(
          base_point.x(), minimum_center_x, maximum_center_x);
      if (std::hypot(base_point.x() - nearest_center_x, base_point.y()) <=
          hard_radius) {
        std::ostringstream stream;
        stream << "扫掠圆内有障碍 base=(" << base_point.x() << ","
               << base_point.y() << ")m，硬半径=" << hard_radius << "m";
        error = stream.str();
        return false;
      }
    }
    if (valid_points < 10) {
      error = "1m 内有效雷达点过少";
      return false;
    }
    return true;
  }

  bool visionAlignmentMotionSince(const Pose2D& start_odom,
                                  Pose2D& current_odom,
                                  std::string& error) {
    if (!lookupBasePose("odom_combined", current_odom, error,
                        vision_pick_odom_stale_timeout_s_)) {
      return false;
    }
    const double translation = std::hypot(
        current_odom.x - start_odom.x, current_odom.y - start_odom.y);
    const double yaw_change = std::fabs(
        normalizeYaw(current_odom.yaw - start_odom.yaw));
    const double maximum_yaw = std::min(
        degreesToRadians(vision_pick_max_yaw_deg_),
        tag_max_alignment_yaw_rad_);
    if (!std::isfinite(translation) || !std::isfinite(yaw_change) ||
        yaw_change > maximum_yaw) {
      std::ostringstream stream;
      stream << "视觉微调里程计无效或累计转角超过上限："
             << translation << "m/" << radiansToDegrees(yaw_change) << "°";
      error = stream.str();
      return false;
    }
    return true;
  }

  bool executeVisionMotionPulse(double linear_mps, double angular_rps,
                                double duration_s, const std::string& label,
                                const std::string& reason,
                                const Pose2D& alignment_start_odom) {
    std::string safety_error;
    if (!visionScanMotionIsSafe(linear_mps, safety_error)) {
      ROS_ERROR_STREAM("视觉微调被雷达硬保护停止：" << safety_error);
      return false;
    }
    publishEvent(
        "ALIGN_PULSE", label,
        "linear_x_mps=" + std::to_string(linear_mps) +
            ",angular_z_rps=" + std::to_string(angular_rps) +
            ",duration_s=" + std::to_string(duration_s) +
            ",reason=" + reason);
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(duration_s);
    ros::WallRate rate(20.0);
    bool succeeded = true;
    while (ros::ok() && ros::WallTime::now() < deadline &&
           remainingRouteSeconds() > 0.0) {
      ros::spinOnce();
      Pose2D current_odom{};
      if (!visionAlignmentMotionSince(
              alignment_start_odom, current_odom, safety_error) ||
          !visionScanMotionIsSafe(linear_mps, safety_error)) {
        ROS_ERROR_STREAM("视觉微调脉冲中止：" << safety_error);
        succeeded = false;
        break;
      }
      Pose2D current_map{};
      if (!localizationIsHealthy(safety_error, &current_map) ||
          !restaurant_navigation_safety::footprintIsClear(
              *map_, current_map, footprint_, occupied_threshold_, safety_error)) {
        ROS_ERROR_STREAM("视觉微调静态地图保护中止：" << safety_error);
        succeeded = false;
        break;
      }
      geometry_msgs::Twist command;
      command.linear.x = linear_mps;
      command.angular.z = angular_rps;
      cmd_vel_pub_.publish(command);
      rate.sleep();
    }
    for (int index = 0; index < 3; ++index) {
      publishStop();
      ros::WallDuration(0.03).sleep();
    }
    return succeeded && ros::ok() && remainingRouteSeconds() > 0.0;
  }

  static double boundedAlignmentCommand(double error, double gain, double minimum,
                                        double maximum, double tolerance) {
    if (std::fabs(error) <= tolerance) {
      return 0.0;
    }
    double command = clampValue(gain * error, -maximum, maximum);
    if (std::fabs(command) < minimum) {
      command = std::copysign(minimum, command);
    }
    return command;
  }

  static void updateVisionForwardAdjustment(
      const Pose2D& start_odom, const Pose2D& current_odom,
      double& forward_adjustment_m) {
    const double dx = current_odom.x - start_odom.x;
    const double dy = current_odom.y - start_odom.y;
    const double candidate =
        dx * std::cos(current_odom.yaw) + dy * std::sin(current_odom.yaw);
    if (std::isfinite(candidate)) {
      // 每次取得新 odom 都立即保存。即使后续 Tag 复核失败，恢复链也能撤销
      // 已经发生的视觉前移，而不是把它错误地当成 0m。
      forward_adjustment_m = candidate;
    }
  }

  bool alignToTag(int tag_id, const VisionPickTarget& target,
                  const std::string& label, double& object_left_mm,
                  double& object_forward_mm, double& forward_adjustment_m) {
    forward_adjustment_m = 0.0;
    publishEvent("ALIGN_START", label, "tag_" + std::to_string(tag_id));
    const double target_left_m =
        robotLeftMetersFromArmServiceXMillimeters(target.x);
    const double target_forward_m = target.y / 1000.0;
    if (!std::isfinite(target_left_m) || !std::isfinite(target_forward_m) ||
        target_forward_m <= 0.05) {
      publishEvent("ALIGN_END", label, "nominal_arm_target_invalid");
      ROS_ERROR_STREAM("标称机械臂抓取中心无效：ArmPosition.x(右正)="
                       << target.x << "mm, base target left=" << target_left_m
                       << "m, forward=" << target_forward_m << "m。");
      return false;
    }
    clearTagTracking();
    expected_tag_id_ = tag_id;
    Pose2D start_odom{};
    std::string motion_error;
    if (!lookupBasePose("odom_combined", start_odom, motion_error,
                        vision_pick_odom_stale_timeout_s_)) {
      publishEvent("ALIGN_END", label, "odom_invalid");
      ROS_ERROR_STREAM("Cannot start Tag alignment: " << motion_error);
      clearTagTracking();
      return false;
    }

    // 对准可能在 Tag 批次、雷达门禁或最终复核处失败。所有这些出口都再次读取
    // 当前里程计并保留已经发生的前向位移，供外层安全恢复撤销；读取失败时保留
    // 最近一次有效值，并单独留下诊断事件，绝不把真实移动强行改回 0。
    const auto finish_alignment = [&](bool succeeded) {
      publishStop();
      Pose2D final_odom{};
      std::string final_odom_error;
      if (lookupBasePose("odom_combined", final_odom, final_odom_error,
                         vision_pick_odom_stale_timeout_s_)) {
        updateVisionForwardAdjustment(
            start_odom, final_odom, forward_adjustment_m);
      } else {
        publishEvent(
            "ALIGNMENT_ODOM_SNAPSHOT_MISSED", label,
            "last_valid_forward_adjustment_m=" +
                std::to_string(forward_adjustment_m) +
                ",error=" + final_odom_error);
      }
      clearTagTracking();
      return succeeded;
    };

    // 0 表示不限制整段视觉微调总时长。单批 Tag 等待、Tag 新鲜度、雷达、
    // odom、累计转角和最终停车复核仍各自保留有限故障看门狗。
    const ros::WallTime motion_deadline =
        vision_pick_alignment_timeout_s_ > 0.0
            ? ros::WallTime::now() +
                  ros::WallDuration(vision_pick_alignment_timeout_s_)
            : ros::WallTime();
    ros::WallTime verification_deadline;
    TagSample sample{};
    if (!waitForFreshTagMedian(
            ros::Time(0), vision_pick_post_pulse_frames_,
            vision_pick_alignment_timeout_s_ > 0.0
                ? std::min(tag_timeout_s_, vision_pick_alignment_timeout_s_)
                : tag_timeout_s_,
            label, "alignment_initial_measurement", sample, motion_deadline,
            &start_odom)) {
      publishEvent("ALIGN_END", label, "initial_tag_batch_failed");
      return finish_alignment(false);
    }

    int recheck_count = 0;
    while (ros::ok() &&
           (motion_deadline.isZero() ||
            ros::WallTime::now() < motion_deadline) &&
           remainingRouteSeconds() > 0.0) {
      Pose2D current_odom{};
      if (!visionAlignmentMotionSince(start_odom, current_odom, motion_error)) {
        publishEvent("ALIGN_END", label, "movement_limit_or_odom_invalid");
        ROS_ERROR_STREAM("Tag alignment stopped: " << motion_error);
        return finish_alignment(false);
      }
      updateVisionForwardAdjustment(
          start_odom, current_odom, forward_adjustment_m);
      std::pair<double, double> object_arm{};
      std::string transform_error;
      if (!tagObjectInArmAxes(tag_id, sample, object_arm, transform_error)) {
        publishEvent("ALIGN_END", label, "tag_tf_failed," + transform_error);
        ROS_ERROR_STREAM("视觉底盘对中无法换算 Tag 坐标：" << transform_error);
        return finish_alignment(false);
      }
      const double lateral_error = object_arm.first - target_left_m;
      const double distance_error = object_arm.second - target_forward_m;
      const bool center_ready =
          std::fabs(lateral_error) <= tag_lateral_tolerance_m_ &&
          std::fabs(distance_error) <= tag_distance_tolerance_m_;

      if (center_ready) {
        publishStop();
        if (verification_deadline.isZero()) {
          const double verification_allowed = std::min(
              vision_pick_final_verification_timeout_s_,
              remainingRouteSeconds());
          if (!(verification_allowed > 0.0)) {
            publishEvent("ALIGN_END", label,
                         "final_verification_route_budget_expired");
            return finish_alignment(false);
          }
          verification_deadline = ros::WallTime::now() +
              ros::WallDuration(verification_allowed);
          publishEvent(
              "ALIGNMENT_VERIFY_START", label,
              "required_frames=" +
                  std::to_string(vision_pick_measurement_frames_) +
                  ",acceptance=nominal_center_window" +
                  ",zero_speed_timeout_s=" +
                  std::to_string(verification_allowed) +
                  ",motion_budget_remaining_s=" +
                  (motion_deadline.isZero()
                       ? std::string("unlimited")
                       : std::to_string(std::max(
                             0.0,
                             (motion_deadline - ros::WallTime::now()).toSec()))));
        }
        TagSample settled_sample{};
        if (!waitForFreshTagMedian(
                sample.stamp, vision_pick_measurement_frames_, 3.0, label,
                "alignment_stopped_median", settled_sample,
                verification_deadline,
                &start_odom)) {
          publishEvent("ALIGN_END", label, "settled_tag_batch_failed");
          return finish_alignment(false);
        }
        std::pair<double, double> settled_object{};
        if (!tagObjectInArmAxes(
                tag_id, settled_sample, settled_object, transform_error)) {
          publishEvent("ALIGN_END", label,
                       "settled_tag_tf_failed," + transform_error);
          ROS_ERROR_STREAM("停车复核无法换算 Tag 坐标：" << transform_error);
          return finish_alignment(false);
        }
        const double settled_lateral_error = settled_object.first - target_left_m;
        const double settled_distance_error = settled_object.second - target_forward_m;
        if (std::fabs(settled_lateral_error) <= tag_lateral_tolerance_m_ &&
            std::fabs(settled_distance_error) <= tag_distance_tolerance_m_) {
          Pose2D end_odom{};
          if (!visionAlignmentMotionSince(start_odom, end_odom, motion_error)) {
            publishEvent("ALIGN_END", label, "final_odom_invalid");
            ROS_ERROR_STREAM("Tag alignment final odometry failed: " << motion_error);
            return finish_alignment(false);
          }
          updateVisionForwardAdjustment(
              start_odom, end_odom, forward_adjustment_m);
          object_left_mm = settled_object.first * 1000.0;
          object_forward_mm = settled_object.second * 1000.0;
          publishEvent(
              "VISION_NAV_ALIGNMENT_ACCEPTED", label,
              "object_left_mm=" + std::to_string(object_left_mm) +
                  ",object_forward_mm=" +
                  std::to_string(object_forward_mm) +
                  ",left_error_mm=" +
                  std::to_string(settled_lateral_error * 1000.0) +
                  ",forward_error_mm=" +
                  std::to_string(settled_distance_error * 1000.0));
          publishEvent(
              "ALIGNMENT_ACCEPTED", label,
              "object_left_mm=" + std::to_string(object_left_mm) +
                  ",object_forward_mm=" + std::to_string(object_forward_mm) +
                  ",left_error_mm=" + std::to_string(settled_lateral_error * 1000.0) +
                  ",forward_error_mm=" + std::to_string(settled_distance_error * 1000.0) +
                  ",base_forward_adjustment_m=" +
                  std::to_string(forward_adjustment_m));
          publishEvent("ALIGN_END", label,
                       "succeeded_nominal_center_stopped_median");
          return finish_alignment(true);
        }

        ++recheck_count;
        publishEvent(
            "ALIGNMENT_RECHECK", label,
            "recheck=" + std::to_string(recheck_count) +
                ",left_error_mm=" +
                std::to_string(settled_lateral_error * 1000.0) +
                ",forward_error_mm=" +
                std::to_string(settled_distance_error * 1000.0));
        if (recheck_count > vision_pick_alignment_recheck_max_) {
          publishEvent("ALIGN_END", label, "settled_recheck_limit");
          ROS_ERROR_STREAM("停车中值反复离开标称抓取中心窗口：左右 "
                           << settled_lateral_error * 1000.0 << "mm，前后 "
                           << settled_distance_error * 1000.0 << "mm。");
          return finish_alignment(false);
        }
        sample = settled_sample;
        continue;
      }

      publishEvent(
          "VISION_NAV_ALIGNMENT_REQUIRED", label,
          "object_left_mm=" + std::to_string(object_arm.first * 1000.0) +
              ",object_forward_mm=" +
              std::to_string(object_arm.second * 1000.0) +
              ",left_error_mm=" + std::to_string(lateral_error * 1000.0) +
              ",forward_error_mm=" + std::to_string(distance_error * 1000.0));

      double linear_mps = 0.0;
      double angular_rps = 0.0;
      double desired_yaw = 0.0;
      double pulse_duration_s = 0.0;
      int post_pulse_frames = vision_pick_post_pulse_frames_;
      std::string phase;
      if (std::fabs(lateral_error) > tag_lateral_tolerance_m_) {
        desired_yaw = std::atan2(
            lateral_error, std::max(0.05, object_arm.second));
        angular_rps = boundedAlignmentCommand(
            desired_yaw, tag_heading_gain_, min_align_angular_rps_,
            max_align_angular_rps_, 0.0);
        const bool use_coarse_rotation =
            std::fabs(lateral_error) >
            vision_pick_coarse_lateral_threshold_m_;
        const double angular_pulse_max_s =
            use_coarse_rotation
                ? vision_pick_coarse_angular_pulse_max_s_
                : vision_pick_angular_pulse_max_s_;
        pulse_duration_s = clampValue(
            std::fabs(desired_yaw / angular_rps),
            vision_pick_angular_pulse_min_s_,
            angular_pulse_max_s);
        phase = use_coarse_rotation ? "center_object_rotate_coarse"
                                    : "center_object_rotate_fine";
        if (use_coarse_rotation) {
          post_pulse_frames = vision_pick_coarse_post_pulse_frames_;
        }
      } else if (std::fabs(distance_error) > tag_distance_tolerance_m_) {
        linear_mps = boundedAlignmentCommand(
            distance_error, tag_distance_gain_, min_align_linear_mps_,
            max_align_linear_mps_, tag_distance_tolerance_m_);
        const bool use_coarse_translation =
            std::fabs(distance_error) >
            vision_pick_coarse_distance_threshold_m_;
        const double linear_pulse_max_s =
            use_coarse_translation
                ? vision_pick_coarse_linear_pulse_max_s_
                : vision_pick_linear_pulse_max_s_;
        pulse_duration_s = clampValue(
            std::fabs(distance_error / linear_mps),
            vision_pick_linear_pulse_min_s_,
            linear_pulse_max_s);
        phase = use_coarse_translation
                    ? "center_object_forward_distance_coarse"
                    : "center_object_forward_distance_fine";
        if (use_coarse_translation) {
          post_pulse_frames = vision_pick_coarse_post_pulse_frames_;
        }
      } else {
        publishEvent("ALIGN_END", label, "center_state_inconsistent");
        ROS_ERROR_STREAM("视觉对中状态不一致，拒绝发送底盘脉冲。");
        return finish_alignment(false);
      }
      const std::string reason =
          phase + ",left_error=" + std::to_string(lateral_error) +
          ",forward_error=" + std::to_string(distance_error) +
          ",desired_yaw_deg=" +
          std::to_string(radiansToDegrees(desired_yaw)) +
          ",angular_rps=" + std::to_string(angular_rps) +
          ",post_pulse_frames=" + std::to_string(post_pulse_frames);
      const bool pulse_succeeded = executeVisionMotionPulse(
          linear_mps, angular_rps, pulse_duration_s, label, reason,
          start_odom);
      Pose2D post_pulse_odom{};
      std::string post_pulse_odom_error;
      if (lookupBasePose("odom_combined", post_pulse_odom,
                         post_pulse_odom_error,
                         vision_pick_odom_stale_timeout_s_)) {
        updateVisionForwardAdjustment(
            start_odom, post_pulse_odom, forward_adjustment_m);
      }
      if (!pulse_succeeded) {
        publishEvent("ALIGN_END", label, "pulse_safety_failed");
        return finish_alignment(false);
      }
      if (!waitForFreshTagMedian(
              sample.stamp, post_pulse_frames,
              vision_pick_post_pulse_timeout_s_, label,
              "post_pulse_measurement", sample, motion_deadline,
              &start_odom)) {
        publishEvent("ALIGN_END", label, "post_pulse_tag_batch_failed");
        return finish_alignment(false);
      }
    }

    publishEvent(
        "ALIGN_END", label,
        motion_deadline.isZero() ? "route_budget_expired_or_shutdown"
                                 : "timed_out_or_lost");
    ROS_ERROR_STREAM("Could not align to Tag " << tag_id << " for " << label
                     << (motion_deadline.isZero()
                             ? " because the route stopped or ROS shut down."
                             : " before the configured alignment timeout."));
    return finish_alignment(false);
  }

  bool armReachabilityMargin(const ArmPoint& point,
                             ArmReachabilityMargin& margin,
                             std::string& error) const {
    margin = ArmReachabilityMargin{
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()};
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      error = "code=ARM_POSE_INVALID;constraint=finite_xyz;"
              "problem=XYZ 含非有限值";
      return false;
    }
    const double theta1 = radiansToDegrees(std::atan2(point.x, point.y));
    if (std::fabs(theta1) > 135.0) {
      std::ostringstream stream;
      stream << "code=ARM_POSE_UNREACHABLE;constraint=joint_abs_max_deg;"
             << "joint=1;actual_deg=" << theta1
             << ";allowed_abs_max_deg=135;problem=底座角超过限制";
      error = stream.str();
      return false;
    }
    const double l0 = 110.0;
    const double l1 = 61.0;
    const double l2 = 81.0;
    const double l3 = 200.0;
    const double y12 = std::hypot(point.y, point.x) - l3;
    const double z12 = point.z - l0;
    if (z12 < -l0) {
      std::ostringstream stream;
      stream << "code=ARM_POSE_UNREACHABLE;constraint=kinematic_table_z_mm;"
             << "actual_z_mm=" << point.z
             << ";problem=目标低于机械臂运动学桌面";
      error = stream.str();
      return false;
    }
    const double distance = std::hypot(y12, z12);
    if (distance < std::fabs(l1 - l2) || distance > l1 + l2 ||
        distance < 1e-9) {
      std::ostringstream stream;
      stream << "code=ARM_POSE_UNREACHABLE;constraint=short_link_distance_mm;"
             << "actual_mm=" << distance
             << ";allowed_min_mm=" << std::fabs(l1 - l2)
             << ";allowed_max_mm=" << l1 + l2
             << ";problem=两短连杆距离超出可达域";
      error = stream.str();
      return false;
    }
    const double ccc = std::acos(clampValue(y12 / distance, -1.0, 1.0));
    const double bb = (distance * distance + l1 * l1 - l2 * l2) /
                      (2.0 * l1 * distance);
    const double aa = (distance * distance + l2 * l2 - l1 * l1) /
                      (2.0 * l2 * distance);
    const double bbb = std::acos(clampValue(bb, -1.0, 1.0));
    const double aaa = std::acos(clampValue(aa, -1.0, 1.0));
    const double z_sign = z12 < 0.0 ? -1.0 : 1.0;
    const double theta2 = radiansToDegrees(
        1.5707963267948966 - (ccc * z_sign + bbb));
    const double theta3 = radiansToDegrees(aaa + bbb);
    const double theta4 = 90.0 - theta2 - theta3;
    if (std::fabs(theta2) > 135.0 || std::fabs(theta3) > 135.0 ||
        std::fabs(theta4) > 135.0) {
      std::ostringstream stream;
      stream << "code=ARM_POSE_UNREACHABLE;constraint=joint_abs_max_deg;"
             << "joint2_deg=" << theta2 << ";joint3_deg=" << theta3
             << ";joint4_deg=" << theta4
             << ";allowed_abs_max_deg=135;problem=关节2/3/4角超过限制";
      error = stream.str();
      return false;
    }
    margin.link_margin_mm = std::min(
        distance - std::fabs(l1 - l2), l1 + l2 - distance);
    margin.joint_margin_deg = std::min(
        {135.0 - std::fabs(theta1), 135.0 - std::fabs(theta2),
         135.0 - std::fabs(theta3), 135.0 - std::fabs(theta4)});
    error.clear();
    return true;
  }

  bool horizontalArmPoseIsReachable(const ArmPoint& point,
                                    std::string& error) const {
    ArmReachabilityMargin margin{};
    return armReachabilityMargin(point, margin, error);
  }

  bool armSegmentIsReachable(const ArmPoint& start, const ArmPoint& end,
                             const std::string& label,
                             std::string& error,
                             double configured_step_mm = -1.0) const {
    const double distance = std::sqrt(
        (end.x - start.x) * (end.x - start.x) +
        (end.y - start.y) * (end.y - start.y) +
        (end.z - start.z) * (end.z - start.z));
    const double step_mm =
        configured_step_mm > 0.0 ? configured_step_mm : pick_path_step_mm_;
    const std::size_t samples = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(distance / step_mm)));
    for (std::size_t index = 0; index <= samples; ++index) {
      const double ratio = static_cast<double>(index) / samples;
      const ArmPoint point{
          start.x + ratio * (end.x - start.x),
          start.y + ratio * (end.y - start.y),
          start.z + ratio * (end.z - start.z)};
      std::string point_error;
      if (!horizontalArmPoseIsReachable(point, point_error)) {
        std::ostringstream stream;
        stream << label << " 插值点 " << index << "/" << samples
               << " 不可达：(" << point.x << "," << point.y << ","
               << point.z << ")mm；" << point_error;
        error = stream.str();
        return false;
      }
    }
    return true;
  }

  bool resolveBoundArmSequence(
      const std::string& binding, double task_offset_x_mm,
      double task_offset_y_mm, double task_offset_z_mm,
      std::vector<ArmSequenceStep>& resolved, std::string& sequence_name,
      std::string& error,
      const std::string& selector = std::string()) const {
    if (!restaurant_arm_sequence::boundSequence(
            binding, arm_bindings_, arm_sequences_, resolved,
            sequence_name, error, selector)) {
      return false;
    }
    for (ArmSequenceStep& step : resolved) {
      if (!step.task_frame) {
        continue;
      }
      for (ArmPoint& point : step.points) {
        point.x += task_offset_x_mm;
        point.y += task_offset_y_mm;
        point.z += task_offset_z_mm;
      }
    }
    return true;
  }

  bool validateArmSequence(
      const std::vector<ArmSequenceStep>& sequence,
      const std::string& parameter, std::string& error) const {
    bool previous_valid = current_arm_pose_valid_;
    ArmPoint previous = current_arm_pose_;
    std::string previous_parameter = "current_arm_pose";
    for (std::size_t index = 0; index < sequence.size(); ++index) {
      const ArmSequenceStep& step = sequence[index];
      const std::string step_parameter =
          parameter + "[" + std::to_string(index) + "]";
      if (step.action == restaurant_arm_sequence::Action::kMove) {
        std::string point_error;
        if (!horizontalArmPoseIsReachable(step.points.front(), point_error)) {
          std::ostringstream stream;
          stream << "code=ARM_SEQUENCE_POINT_INVALID;parameter="
                 << step_parameter << ";name=" << step.name
                 << ";details={" << point_error << "}";
          error = stream.str();
          return false;
        }
        // move 是关节目标运动，并不承诺端点间走笛卡尔直线。
        // 因此这里只检查真实目标，不用一条虚构直线制造“距离太远”错误。
        previous = step.points.front();
        previous_valid = true;
        previous_parameter = step_parameter;
      } else if (step.action == restaurant_arm_sequence::Action::kPath) {
        for (std::size_t point_index = 0;
             point_index < step.points.size(); ++point_index) {
          const ArmPoint& point = step.points[point_index];
          std::string point_error;
          if (!horizontalArmPoseIsReachable(point, point_error)) {
            std::ostringstream stream;
            stream << "code=ARM_SEQUENCE_POINT_INVALID;parameter="
                   << step_parameter << "/points[" << point_index << "]"
                   << ";name=" << step.name << ";details={"
                   << point_error << "}";
            error = stream.str();
            return false;
          }
          if (previous_valid &&
              !armSegmentIsReachable(
                  previous, point,
                  "parameter=" + step_parameter + ";name=" + step.name +
                      ";segment_from=" + previous_parameter,
                  error, step.step_mm)) {
            return false;
          }
          previous = point;
          previous_valid = true;
          previous_parameter =
              step_parameter + "/points[" + std::to_string(point_index) + "]";
        }
      }
    }
    error.clear();
    return true;
  }

  bool executeArmSequence(
      const std::vector<ArmSequenceStep>& sequence,
      const std::string& label, const std::string& sequence_name) {
    for (std::size_t index = 0; index < sequence.size(); ++index) {
      const ArmSequenceStep& step = sequence[index];
      publishEvent(
          "ARM_SEQUENCE_STEP", label,
          "sequence=" + sequence_name + ",index=" +
              std::to_string(index + 1) + "/" +
              std::to_string(sequence.size()) + ",name=" + step.name +
              ",action=" +
              restaurant_arm_sequence::actionName(step.action));
      if (step.action == restaurant_arm_sequence::Action::kMove) {
        if (!callPosition(
                arm_position_client_, step.points.front(), step.name,
                step.settle_s)) {
          return false;
        }
        current_arm_pose_ = step.points.front();
        current_arm_pose_valid_ = true;
      } else if (step.action == restaurant_arm_sequence::Action::kPath) {
        std::vector<ArmPoint> path = step.points;
        bool first_point_already_reached = false;
        if (current_arm_pose_valid_) {
          path.insert(path.begin(), current_arm_pose_);
          first_point_already_reached = true;
        }
        if (!callPositionPath(
                arm_position_client_, arm_position_stream_client_, path, step.name,
                first_point_already_reached, step.step_mm,
                step.period_s, step.settle_s)) {
          return false;
        }
        current_arm_pose_ = step.points.back();
        current_arm_pose_valid_ = true;
      } else if (step.action == restaurant_arm_sequence::Action::kClaw) {
        if (!callClawPosition(
                step.angle, step.speed, step.name, step.settle_s)) {
          return false;
        }
      } else if (step.action == restaurant_arm_sequence::Action::kServo) {
        if (!callServoPosition(
                step.servo_id, step.angle, step.speed, step.name)) {
          return false;
        }
        const double settle_s = step.settle_s >= 0.0 ? step.settle_s : 0.0;
        if (!waitStoppedForArm(settle_s, step.name + " settle")) {
          return false;
        }
      } else if (step.action == restaurant_arm_sequence::Action::kWait) {
        if (!waitStoppedForArm(step.seconds, step.name)) {
          return false;
        }
      } else {
        ROS_ERROR_STREAM("Unexpanded or unknown arm action reached execution: "
                         << restaurant_arm_sequence::actionName(step.action));
        return false;
      }
      publishEvent(
          "ARM_SEQUENCE_STEP_CONFIRMED", label,
          "sequence=" + sequence_name + ",index=" +
              std::to_string(index + 1) + "/" +
              std::to_string(sequence.size()) + ",name=" + step.name +
              ",action=" +
              restaurant_arm_sequence::actionName(step.action) +
              ",next_command_allowed=true");
    }
    return true;
  }

  bool executeBoundArmSequence(
      const std::string& binding, const std::string& label,
      double task_offset_x_mm = 0.0, double task_offset_y_mm = 0.0,
      double task_offset_z_mm = 0.0,
      const std::string& selector = std::string()) {
    std::vector<ArmSequenceStep> sequence;
    std::string sequence_name;
    std::string error;
    if (!resolveBoundArmSequence(
            binding, task_offset_x_mm, task_offset_y_mm,
            task_offset_z_mm, sequence, sequence_name, error, selector)) {
      ROS_ERROR_STREAM("机械臂动作表解析失败；binding=" << binding
                       << ";details={" << error << "}");
      return false;
    }
    if (!validateArmSequence(
            sequence, "arm_sequences/" + sequence_name, error)) {
      ROS_ERROR_STREAM("机械臂动作表预检失败；binding=" << binding
                       << ";details={" << error << "}");
      return false;
    }
    publishEvent(
        "ARM_SEQUENCE_START", label,
        "binding=" + binding + ",sequence=" + sequence_name +
            ",selector=" + (selector.empty() ? "none" : selector) +
            ",task_offset_x_mm=" + std::to_string(task_offset_x_mm) +
            ",task_offset_y_mm=" + std::to_string(task_offset_y_mm) +
            ",task_offset_z_mm=" + std::to_string(task_offset_z_mm));
    const bool succeeded = executeArmSequence(sequence, label, sequence_name);
    publishEvent(
        "ARM_SEQUENCE_END", label,
        "binding=" + binding + ",sequence=" + sequence_name +
            ",selector=" + (selector.empty() ? "none" : selector) +
            ",result=" + (succeeded ? "succeeded" : "failed"));
    return succeeded;
  }

  bool grabObject(
      int tag_id, const VisionPickTarget& nominal_target,
      const std::string& binding, const std::string& label,
      const std::string& selector = std::string()) {
    const std::string action_name =
        use_vision_alignment_ ? "grab_with_vision" :
                                "grab_configured_xyz_with_pose_compensation";
    publishEvent("ACTION_START", label, action_name);

    if (!use_vision_alignment_ && !active_arm_correction_valid_) {
      publishEvent("ACTION_END", label, action_name + ":compensation_unavailable");
      ROS_ERROR_STREAM(label << " 缺少已验证的机械臂相对补偿，拒绝执行。");
      return false;
    }

    last_action_base_forward_adjustment_m_ = 0.0;
    double task_offset_x_mm = 0.0;
    double task_offset_y_mm = 0.0;
    if (use_vision_alignment_) {
      double measured_object_left_mm = 0.0;
      double measured_object_forward_mm = 0.0;
      const bool alignment_succeeded = alignToTag(
          tag_id, nominal_target, label,
          measured_object_left_mm, measured_object_forward_mm,
          last_action_base_forward_adjustment_m_);
      action_arm_motion_start_ = captureMotionSnapshot();
      publishEvent(
          "VISION_BASE_ADJUSTMENT", label,
          "alignment_succeeded=" +
              std::string(alignment_succeeded ? "true" : "false") +
              ",forward_adjustment_m=" +
              std::to_string(last_action_base_forward_adjustment_m_));
      if (!alignment_succeeded) {
        publishEvent("ACTION_END", label, action_name + ":alignment_failed");
        return false;
      }
      publishEvent(
          "VISION_BASE_ALIGNED", label,
          "measured_x_left_mm=" + std::to_string(measured_object_left_mm) +
              ",measured_y_forward_mm=" +
              std::to_string(measured_object_forward_mm) +
              ",binding=" + binding);
      const double measured_left_m = measured_object_left_mm / 1000.0;
      const double nominal_left_m =
          robotLeftMetersFromArmServiceXMillimeters(nominal_target.x);
      task_offset_x_mm = armServiceXMillimetersFromRobotLeftMeters(
          measured_left_m - nominal_left_m);
      task_offset_y_mm =
          measured_object_forward_mm - nominal_target.y;
      if (!std::isfinite(task_offset_x_mm) ||
          !std::isfinite(task_offset_y_mm)) {
        publishEvent("ACTION_END", label,
                     action_name + ":vision_arm_residual_invalid");
        ROS_ERROR_STREAM(label << " 的二维码停车残差不是有限数，拒绝执行机械臂。");
        return false;
      }
      publishEvent(
          "VISION_ARM_RESIDUAL_APPLIED", label,
          "arm_x_right_offset_mm=" + std::to_string(task_offset_x_mm) +
              ",arm_y_forward_offset_mm=" +
              std::to_string(task_offset_y_mm) +
              ",policy=task_frame_reachability_validated");
      last_vision_task_offset_x_mm_ = task_offset_x_mm;
      last_vision_task_offset_y_mm_ = task_offset_y_mm;
    } else {
      publishEvent("ALIGN_SKIP", label,
                   "vision_disabled_use_localization_compensated_task_frame");
      action_arm_motion_start_ = captureMotionSnapshot();
      task_offset_x_mm = active_arm_correction_x_mm_;
      task_offset_y_mm = active_arm_correction_y_mm_;
    }

    if (!executeBoundArmSequence(
            binding, label, task_offset_x_mm, task_offset_y_mm, 0.0,
            selector)) {
      publishEvent("ACTION_END", label, action_name + ":sequence_failed");
      return false;
    }
    publishEvent("ACTION_END", label, action_name + ":succeeded");
    return true;
  }
  bool placeTrash(const std::string& label) {
    ROS_INFO_STREAM("Executing the configured trash-drop arm sequence for "
                    << label << ".");
    publishEvent("ACTION_START", current_point_, "place_trash");

    double offset_x_mm = 0.0;
    double offset_y_mm = 0.0;
    if (trash_bin_drop_region_enabled_) {
      if (!active_trash_drop_plan_.valid || !trash_drop_template_valid_) {
        publishEvent("ACTION_END", current_point_,
                     "place_trash:region_plan_or_template_unavailable");
        ROS_ERROR_STREAM(label
                         << " 没有已验证的桶内方案或 task-frame 投放模板。");
        return false;
      }
      offset_x_mm =
          active_trash_drop_plan_.drop_pose.x - trash_drop_pose_.x;
      offset_y_mm =
          active_trash_drop_plan_.drop_pose.y - trash_drop_pose_.y;
      publishEvent(
          "TRASH_DROP_PLAN_SELECTED", current_point_,
          "offset_x_mm=" + std::to_string(offset_x_mm) +
              ",offset_y_mm=" + std::to_string(offset_y_mm));
    } else {
      if (!active_arm_correction_valid_) {
        publishEvent("ACTION_END", current_point_,
                     "place_trash:compensation_unavailable");
        return false;
      }
      offset_x_mm = active_arm_correction_x_mm_;
      offset_y_mm = active_arm_correction_y_mm_;
    }

    // 垃圾桶附近失败时不得自动折叠扫过桶口；只有整张动作表正常完成后解除。
    arm_recovery_motion_blocked_ = true;
    const bool succeeded = executeBoundArmSequence(
        "drop_trash", label, offset_x_mm, offset_y_mm, 0.0);
    if (succeeded) {
      arm_recovery_motion_blocked_ = false;
      active_trash_drop_plan_ = restaurant_trash_drop::DropPlan();
    }
    publishEvent("ACTION_END", current_point_,
                 succeeded ? "place_trash:succeeded" : "place_trash:failed");
    return succeeded;
  }
  template <typename ServiceType>
  bool callServiceWithTimeout(ros::ServiceClient& client, ServiceType& service,
                              const std::string& action) {
    if (arm_service_timeout_latched_ || arm_command_confirmation_failure_latched_) {
      ROS_ERROR_STREAM("A previous arm command was not confirmed; refusing another arm command during "
                       << action << ".");
      return false;
    }
    // 到达物体并发出第一条 ARM_START 后，导航/视觉的时间预算不得再截断当前
    // 机械臂链。这里仍保留机械臂服务自己的有限看门狗，防止 ROS 服务永久挂起。
    const double allowed = arm_service_timeout_s_;
    if (!(allowed > 0.0) || !std::isfinite(allowed)) {
      ROS_ERROR_STREAM("Invalid arm service timeout before: " << action);
      return false;
    }

    std::shared_ptr<ServiceType> shared_service(new ServiceType(service));
    std::shared_ptr<std::promise<bool> > result_promise(new std::promise<bool>());
    std::future<bool> result_future = result_promise->get_future();
    ros::ServiceClient client_copy = client;
    std::thread worker([shared_service, result_promise, client_copy]() mutable {
      bool succeeded = false;
      try {
        succeeded = client_copy.call(*shared_service);
      } catch (...) {
        succeeded = false;
      }
      try {
        result_promise->set_value(succeeded);
      } catch (...) {
      }
    });

    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(allowed);
    while (ros::ok() && ros::WallTime::now() < deadline &&
           result_future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
      publishStop();
      ros::WallDuration(0.02).sleep();
    }
    if (result_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
      const bool succeeded = result_future.get();
      worker.join();
      service = *shared_service;
      return succeeded;
    }

    client.shutdown();
    if (result_future.wait_for(std::chrono::milliseconds(500)) == std::future_status::ready) {
      result_future.get();
      worker.join();
    } else {
      worker.detach();
    }
    // ROS 1 的同步服务调用无法可靠撤回已经发到服务端的请求。超时后必须锁死
    // 后续机械臂命令并终止整条任务，避免迟到响应与恢复动作交错执行。
    arm_service_timeout_latched_ = true;
    publishEvent("ARM_TIMEOUT", current_point_, action);
    ROS_ERROR_STREAM("ROS service timed out after " << allowed << " s during " << action << ".");
    return false;
  }

  bool waitStopped(double duration_s, const std::string& action,
                   bool enforce_route_budget = true) {
    if (!(duration_s >= 0.0) || !std::isfinite(duration_s)) {
      ROS_ERROR_STREAM("Invalid wait duration during " << action << ".");
      return false;
    }
    if (enforce_route_budget && route_started_ &&
        remainingRouteSeconds() < duration_s) {
      ROS_ERROR_STREAM("Route budget cannot fit " << duration_s << " s during " << action << ".");
      return false;
    }
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(duration_s);
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      if (enforce_route_budget && route_started_ &&
          remainingRouteSeconds() <= 0.0) {
        ROS_ERROR_STREAM("Route budget expired during " << action << ".");
        return false;
      }
      publishStop();
      ros::spinOnce();
      rate.sleep();
    }
    publishStop();
    return ros::ok();
  }

  bool waitStoppedForArm(double duration_s, const std::string& action) {
    // 机械臂工作期间持续发布零速度，但不再读取路线/视觉移动预算。只有 ROS
    // 关闭、非法参数或机械臂服务自己的超时能够中断当前机械臂安全链。
    return waitStopped(duration_s, action, false);
  }

  bool waitArmStreamInterval(double duration_s, const std::string& action) {
    if (!(duration_s >= 0.0) || !std::isfinite(duration_s)) {
      ROS_ERROR_STREAM("Invalid arm stream interval during " << action << ".");
      return false;
    }
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(duration_s);
    while (ros::ok() && ros::WallTime::now() < deadline) {
      publishStop();
      ros::spinOnce();
      const double remaining_s =
          (deadline - ros::WallTime::now()).toSec();
      if (remaining_s > 0.0) {
        ros::WallDuration(std::min(remaining_s, 0.01)).sleep();
      }
    }
    publishStop();
    return ros::ok();
  }

  bool sendPosition(ros::ServiceClient& client, const ArmPoint& point,
                    const std::string& action) {
    upros_message::ArmPosition request;
    request.request.x = point.x;
    request.request.y = point.y;
    request.request.z = point.z;
    if (!callServiceWithTimeout(client, request, action)) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_, action + ":service_failed");
      ROS_ERROR_STREAM("Arm service failed during " << action << ".");
      return false;
    }
    if (request.response.status != 1) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_, action + ":not_confirmed");
      ROS_ERROR_STREAM("Arm position service did not confirm the target during "
                       << action << ": (" << point.x << ", " << point.y << ", "
                       << point.z << "). See the preceding upros_arm_control error "
                       << "for the exact cause.");
      return false;
    }
    return true;
  }

  bool sendStreamPosition(ros::ServiceClient& client, const ArmPoint& point,
                          const std::string& action) {
    upros_message::ArmPosition request;
    request.request.x = point.x;
    request.request.y = point.y;
    request.request.z = point.z;
    if (!callServiceWithTimeout(client, request, action)) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_,
                   action + ":stream_service_failed");
      ROS_ERROR_STREAM("Arm path stream service failed during " << action << ".");
      return false;
    }
    if (request.response.status != 1) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_,
                   action + ":stream_target_rejected");
      ROS_ERROR_STREAM("Arm path stream service rejected the interpolation target during "
                       << action << ": (" << point.x << ", " << point.y << ", "
                       << point.z << ").");
      return false;
    }
    return true;
  }

  bool callPosition(ros::ServiceClient& client, const ArmPoint& point,
                    const std::string& action,
                    double configured_settle_s = -1.0) {
    publishEvent("ARM_START", current_point_, action);
    if (!sendPosition(client, point, action)) {
      publishEvent("ARM_END", current_point_, action + ":failed");
      return false;
    }
    const double settle_s =
        configured_settle_s >= 0.0 ? configured_settle_s : arm_settle_s_;
    if (!waitStoppedForArm(settle_s, action + " settle")) {
      publishEvent("ARM_END", current_point_, action + ":settle_interrupted");
      return false;
    }
    publishEvent("ARM_END", current_point_, action + ":succeeded");
    return true;
  }

  bool callPositionPath(ros::ServiceClient& confirmed_client,
                        ros::ServiceClient& stream_client,
                        const std::vector<ArmPoint>& points,
                        const std::string& action,
                        bool first_point_already_reached = false,
                        double configured_step_mm = -1.0,
                        double configured_period_s = -1.0,
                        double configured_settle_s = -1.0) {
    if (points.empty()) {
      ROS_ERROR_STREAM("Arm path is empty during " << action << ".");
      return false;
    }
    const double step_mm =
        configured_step_mm > 0.0 ? configured_step_mm : pick_path_step_mm_;
    const double period_s =
        configured_period_s > 0.0 ? configured_period_s : pick_path_period_s_;
    const double settle_s = configured_settle_s >= 0.0
        ? configured_settle_s : pick_path_final_settle_s_;

    double total_length = 0.0;
    std::size_t stream_command_count = 0;
    for (std::size_t index = 0; index + 1 < points.size(); ++index) {
      const double dx = points[index + 1].x - points[index].x;
      const double dy = points[index + 1].y - points[index].y;
      const double dz = points[index + 1].z - points[index].z;
      const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
      total_length += length;
      const std::size_t sample_count = std::max<std::size_t>(
          1, static_cast<std::size_t>(std::ceil(length / step_mm)));
      stream_command_count += sample_count - 1;
    }
    const std::size_t explicit_waypoint_count =
        points.size() - (first_point_already_reached ? 1 : 0);
    ROS_INFO_STREAM(action << " uses " << stream_command_count
                           << " non-blocking interpolation commands over "
                           << total_length << " mm; all "
                           << explicit_waypoint_count
                           << " explicit YAML points remain feedback-confirmed. "
                           << period_s
                           << " s is the interval between interpolation commands.");
    publishEvent("ARM_START", current_point_, action + ":continuous_path");

    if (!first_point_already_reached) {
      const std::string waypoint_action =
          action + " explicit waypoint 1/" +
          std::to_string(explicit_waypoint_count);
      publishEvent("ARM_PATH_WAYPOINT_START", current_point_, waypoint_action);
      if (!sendPosition(confirmed_client, points.front(), waypoint_action)) {
        publishEvent("ARM_END", current_point_,
                     action + ":explicit_waypoint_failed");
        return false;
      }
      publishEvent("ARM_PATH_WAYPOINT_CONFIRMED", current_point_,
                   waypoint_action);
    }

    std::size_t stream_command_index = 0;
    for (std::size_t endpoint_index = 1;
         endpoint_index < points.size(); ++endpoint_index) {
      const ArmPoint& start = points[endpoint_index - 1];
      const ArmPoint& end = points[endpoint_index];
      const double dx = end.x - start.x;
      const double dy = end.y - start.y;
      const double dz = end.z - start.z;
      const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
      const std::size_t sample_count = std::max<std::size_t>(
          1, static_cast<std::size_t>(std::ceil(length / step_mm)));

      // 插值采样只负责连续刷新舵机目标，不等待每个采样到位；端点不在此循环
      // 内发送，而是紧接着通过 confirmed service 做新鲜位置反馈门禁。
      for (std::size_t sample = 1; sample < sample_count; ++sample) {
        const double normalized =
            static_cast<double>(sample) / sample_count;
        const double eased =
            normalized * normalized * (3.0 - 2.0 * normalized);
        const ArmPoint target{
            start.x + eased * dx,
            start.y + eased * dy,
            start.z + eased * dz};
        ++stream_command_index;
        if (!sendStreamPosition(
                stream_client, target,
                action + " interpolation " +
                    std::to_string(stream_command_index) + "/" +
                    std::to_string(stream_command_count))) {
          publishEvent("ARM_END", current_point_,
                       action + ":continuous_path_failed");
          return false;
        }
        if (!waitArmStreamInterval(
                period_s, action + " interpolation interval")) {
          publishEvent("ARM_END", current_point_,
                       action + ":interpolation_wait_interrupted");
          return false;
        }
      }

      const std::size_t waypoint_number =
          first_point_already_reached ? endpoint_index : endpoint_index + 1;
      const std::string waypoint_action =
          action + " explicit waypoint " +
          std::to_string(waypoint_number) + "/" +
          std::to_string(explicit_waypoint_count);
      publishEvent("ARM_PATH_WAYPOINT_START", current_point_, waypoint_action);
      if (!sendPosition(confirmed_client, end, waypoint_action)) {
        publishEvent("ARM_END", current_point_,
                     action + ":explicit_waypoint_failed");
        return false;
      }
      publishEvent("ARM_PATH_WAYPOINT_CONFIRMED", current_point_,
                   waypoint_action);
    }

    if (!waitStoppedForArm(settle_s, action + " final settle")) {
      publishEvent("ARM_END", current_point_, action + ":final_settle_interrupted");
      return false;
    }
    publishEvent("ARM_END", current_point_, action + ":continuous_path_succeeded");
    return true;
  }

  bool callClawPosition(int target_angle, int speed,
                        const std::string& action,
                        double configured_settle_s = -1.0) {
    publishEvent("ARM_START", current_point_, action);
    upros_message::ClawPosition request;
    request.request.target_angle = static_cast<int16_t>(target_angle);
    request.request.speed = static_cast<uint16_t>(speed);
    if (!callServiceWithTimeout(claw_position_client_, request, action)) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_, action + ":service_failed");
      publishEvent("ARM_END", current_point_, action + ":service_failed");
      ROS_ERROR_STREAM("Claw service failed during " << action << ".");
      return false;
    }
    if (!request.response.success) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_, action + ":not_confirmed");
      publishEvent("ARM_END", current_point_, action + ":rejected");
      ROS_ERROR_STREAM("Claw rejected target " << target_angle << " at speed " << speed
                       << " during " << action << ".");
      return false;
    }
    const double settle_s =
        configured_settle_s >= 0.0 ? configured_settle_s : grip_settle_s_;
    if (!waitStoppedForArm(settle_s, action + " settle")) {
      publishEvent("ARM_END", current_point_, action + ":settle_interrupted");
      return false;
    }
    publishEvent("ARM_END", current_point_, action + ":succeeded");
    return true;
  }

  bool callServoPosition(int servo_id, int target_angle, int speed,
                         const std::string& action) {
    publishEvent("ARM_START", current_point_, action);
    upros_message::ServoPosition request;
    request.request.servo_id = static_cast<uint8_t>(servo_id);
    request.request.target_angle = static_cast<int16_t>(target_angle);
    request.request.speed = static_cast<uint16_t>(speed);
    if (!callServiceWithTimeout(servo_position_client_, request, action)) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_, action + ":service_failed");
      publishEvent("ARM_END", current_point_, action + ":service_failed");
      ROS_ERROR_STREAM("Servo feedback service failed during " << action << ".");
      return false;
    }
    if (!request.response.success) {
      arm_command_confirmation_failure_latched_ = true;
      publishEvent("ARM_CONFIRMATION_LATCHED", current_point_, action + ":not_confirmed");
      publishEvent("ARM_END", current_point_, action + ":feedback_failed");
      ROS_ERROR_STREAM("Servo " << servo_id << " target " << target_angle
                       << " was not confirmed during " << action
                       << "; actual=" << request.response.actual_angle << ".");
      return false;
    }
    publishEvent("ARM_END", current_point_, action + ":feedback_confirmed");
    return true;
  }

  bool foldArm(const std::string& label) {
    ROS_INFO_STREAM("Executing idle arm binding after " << label << ".");
    return executeBoundArmSequence("idle", "idle after " + label);
  }

  void publishStop() {
    cmd_vel_pub_.publish(geometry_msgs::Twist());
  }

  void clearTagTracking() {
    expected_tag_id_ = -1;
    tag_visible_ = false;
    last_tag_seen_ = ros::Time(0);
    last_tag_detection_stamp_ = ros::Time(0);
    tag_history_.clear();
  }

  bool recoverFromTaskFailure(const std::string& label) {
    publishStop();
    clearTagTracking();
    move_base_.cancelAllGoals();
    if (arm_service_timeout_latched_ || arm_command_confirmation_failure_latched_) {
      ROS_ERROR_STREAM("Cannot continue after an unconfirmed arm command at " << label
                       << "; no further arm command is safe.");
      publishEvent("RECOVER_ABORT", label, "arm_command_unconfirmed_latched");
      return false;
    }
    if (arm_recovery_motion_blocked_) {
      ROS_ERROR_STREAM("Cannot fold the arm after " << label
                       << " because a protected release/retreat sequence did not finish.");
      publishEvent("RECOVER_ABORT", label, "protected_arm_sequence_incomplete");
      return false;
    }
    ROS_WARN_STREAM("Skipping " << label << " and continuing with the remaining scoring tasks.");
    publishEvent("RECOVER", label, "task_failed_continue");
    if (!foldArm(label + " recovery")) {
      ROS_ERROR_STREAM("Recovery failed to fold the arm after " << label << ".");
      return false;
    }
    return true;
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

  int fail(const std::string& label) {
    publishStop();
    clearTagTracking();
    move_base_.cancelAllGoals();
    restoreTebDefaults(label + " failure cleanup");
    if (obstacle_layers_suspended_) {
      // 即使任务即将退出，也恢复 move_base 的实时避障参数，避免同一 ROS 会话中
      // 其他操作者误用一套仍被暂停的 obstacle layer。
      setObstacleLayersEnabled(true, label + " failure cleanup");
    }
    // 故障是持久化状态，不是进程退出条件。保持 ROS、RViz、move_base 和日志在线，
    // 同时以 10Hz 重复发布零速度，直到操作者使用本项目 stop 入口正常结束会话。
    publishEvent("FAULT_HOLD", label, "full_task_stopped_without_process_exit");
    ROS_ERROR_STREAM("Restaurant sequence entered a stopped fault hold at " << label
                     << "; the process and launch will remain alive until operator shutdown.");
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
  ros::Subscriber tag_sub_;
  ros::Subscriber map_sub_;
  ros::Subscriber local_costmap_sub_;
  ros::Subscriber scan_sub_;
  ros::Subscriber wheel_odom_sub_;
  ros::Subscriber amcl_pose_sub_;
  ros::ServiceServer start_service_;
  ros::ServiceClient arm_position_client_;
  ros::ServiceClient arm_position_stream_client_;
  ros::ServiceClient claw_position_client_;
  ros::ServiceClient servo_position_client_;
  ros::ServiceClient clear_costmaps_client_;
  ros::ServiceClient global_obstacle_layer_client_;
  ros::ServiceClient local_obstacle_layer_client_;
  ros::ServiceClient teb_reconfigure_client_;
  ros::ServiceClient amcl_nomotion_update_client_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  restaurant_localization::LocalRelocalizer local_relocalizer_;
  nav_msgs::OccupancyGrid::ConstPtr map_;
  nav_msgs::OccupancyGrid::ConstPtr local_costmap_;
  sensor_msgs::LaserScan::ConstPtr scan_;
  nav_msgs::Odometry::ConstPtr wheel_odom_;

  int expected_tag_id_;
  bool tag_visible_;
  bool parameters_valid_;
  restaurant_route_config::MotionControlConfig motion_control_{};
  bool route_confirmed_ = false;
  bool auto_start_ = false;
  bool use_vision_alignment_ = true;
  bool start_requested_;
  bool ready_to_start_;
  bool route_started_;
  bool arm_service_timeout_latched_ = false;
  bool arm_command_confirmation_failure_latched_ = false;
  bool obstacle_layers_suspended_ = false;
  int occupied_threshold_ = 50;
  int local_costmap_collision_threshold_ = 99;
  std::string current_point_ = "startup";
  ros::Time last_tag_seen_;
  ros::Time last_tag_detection_stamp_;
  ros::WallTime last_tag_message_received_wall_;
  ros::WallTime last_scan_received_wall_;
  ros::WallTime last_local_costmap_received_wall_;
  double tag_x_ = 0.0;
  double tag_z_ = 0.0;
  geometry_msgs::PoseStamped tag_pose_camera_;
  double startup_timeout_s_ = 15.0;
  double map_timeout_s_ = 15.0;
  double localization_timeout_s_ = 20.0;
  double localization_stale_timeout_s_ = 1.0;
  double localization_jump_threshold_m_ = 0.25;
  double localization_jump_threshold_rad_ = 0.80;
  // 0 表示不限制整条路线总时长；各导航、视觉和机械臂动作仍有独立超时。
  double route_timeout_s_ = 0.0;
  double action_goal_settle_s_ = 0.5;
  int action_goal_same_point_retries_ = 2;
  int navigation_failure_same_goal_retries_ = 1;
  int navigation_failure_backtrack_cycles_ = 2;
  int navigation_failure_max_backtrack_points_ = 3;
  double navigation_failure_backoff_m_ = 0.08;
  double navigation_failure_backoff_speed_mps_ = 0.06;
  double navigation_failure_refresh_timeout_s_ = 1.2;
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
  std::string footprint_model_ = "circular";
  restaurant_navigation_safety::FootprintSpec footprint_{0.15, 0.01};
  double field_size_x_m_ = 3.0;
  double field_size_y_m_ = 3.0;
  ros::WallTime route_deadline_;
  double tag_timeout_s_ = 8.0;
  double tag_max_age_s_ = 0.35;
  double arm_settle_s_ = 1.5;
  double grip_settle_s_ = 1.0;
  double arm_service_timeout_s_ = 25.0;
  double pick_path_step_mm_ = 2.5;
  double pick_path_period_s_ = 0.06;
  double pick_path_final_settle_s_ = 0.5;
  int vision_pick_post_pulse_frames_ = 4;
  double vision_pick_angular_pulse_min_s_ = 0.12;
  double vision_pick_linear_pulse_min_s_ = 0.08;
  double vision_pick_linear_pulse_max_s_ = 0.20;
  double vision_pick_angular_pulse_max_s_ = 0.18;
  double vision_pick_post_pulse_timeout_s_ = 1.20;
  double vision_pick_alignment_timeout_s_ = 0.0;
  double vision_pick_final_verification_timeout_s_ = 12.0;
  int vision_pick_alignment_recheck_max_ = 3;
  double vision_pick_max_yaw_deg_ = 25.0;
  double vision_pick_scan_stale_timeout_s_ = 0.30;
  double vision_pick_odom_stale_timeout_s_ = 0.50;
  double vision_pick_robot_radius_m_ = 0.15;
  double vision_pick_safety_margin_m_ = 0.02;
  int vision_pick_measurement_frames_ = 15;
  double vision_pick_tag_batch_max_gap_s_ = 0.50;
  bool vision_pick_handoff_enabled_ = true;
  double vision_pick_handoff_timeout_s_ = 0.8;
  double vision_pick_coarse_lateral_threshold_m_ = 0.015;
  double vision_pick_coarse_angular_pulse_max_s_ = 0.45;
  double vision_pick_coarse_distance_threshold_m_ = 0.04;
  double vision_pick_coarse_linear_pulse_max_s_ = 0.80;
  int vision_pick_coarse_post_pulse_frames_ = 2;
  std::string vision_arm_frame_ = "arm_base_link";
  double trash_tag_to_object_forward_m_ = 0.020;
  double cup_tag_to_object_forward_m_ = 0.020;
  double tag_to_object_left_m_ = 0.0;
  double cup_grasp_left_offset_m_ = 0.0;
  double trash_grasp_left_offset_m_ = 0.0;
  double tag_lateral_tolerance_m_ = 0.004;
  double tag_distance_tolerance_m_ = 0.004;
  double tag_heading_gain_ = 1.8;
  double tag_distance_gain_ = 0.35;
  double min_align_linear_mps_ = 0.06;
  double min_align_angular_rps_ = 0.35;
  double max_align_linear_mps_ = 0.06;
  double max_align_angular_rps_ = 0.60;
  double tag_max_alignment_yaw_rad_ = 0.50;
  double local_costmap_stale_timeout_s_ = 1.0;
  double post_action_sensor_timeout_s_ = 1.2;
  double post_action_retreat_speed_mps_ = 0.12;
  double protected_reverse_completion_tolerance_m_ = 0.005;
  double protected_reverse_timeout_margin_s_ = 1.0;
  bool arm_pose_compensation_enabled_ = true;
  bool trash_bin_drop_region_enabled_ = true;
  restaurant_trash_drop::RegionConfig trash_drop_region_config_{45.0, 5.0, 315.0};
  double trash_bin_base_distance_min_m_ = 0.32;
  double trash_bin_base_distance_max_m_ = 0.37;
  double trash_bin_approach_speed_mps_ = 0.06;
  double trash_bin_yaw_tolerance_deg_ = 8.0;
  double trash_bin_yaw_tolerance_rad_ = 0.13962634015954636;
  double trash_bin_approach_timeout_margin_s_ = 1.5;
  double active_arm_correction_x_mm_ = 0.0;
  double active_arm_correction_y_mm_ = 0.0;
  bool active_arm_correction_valid_ = false;
  bool active_vision_handoff_ = false;
  restaurant_trash_drop::DropPlan active_trash_drop_plan_;
  double last_direct_base_forward_motion_m_ = 0.0;
  double last_action_base_forward_adjustment_m_ = 0.0;
  double last_vision_task_offset_x_mm_ = 0.0;
  double last_vision_task_offset_y_mm_ = 0.0;
  MotionSnapshot action_arm_motion_start_{false, Pose2D{}, Pose2D{}};
  std::uint64_t amcl_update_count_ = 0;
  ros::WallTime last_amcl_pose_received_wall_;
  double amcl_position_std_m_ = std::numeric_limits<double>::infinity();
  double amcl_yaw_std_rad_ = std::numeric_limits<double>::infinity();
  bool teb_defaults_valid_ = false;
  double teb_default_xy_tolerance_m_ = 0.03;
  double teb_default_yaw_tolerance_rad_ = 0.12;
  double teb_default_max_vel_x_ = 0.25;
  double teb_default_max_vel_x_backwards_ = 0.12;
  double teb_default_max_vel_theta_ = 0.60;
  Pose2D field_origin_in_map_{};
  Pose2D start_pose_{};
  Pose2D last_localization_pose_{};
  ros::Time last_localization_stamp_;
  bool localization_reference_valid_ = false;
  MoveFailureKind last_move_failure_ = MoveFailureKind::kNone;
  bool arm_recovery_motion_blocked_ = false;
  std::vector<RoutePoint> route_points_;
  VisionPickTarget trash_vision_target_{};
  VisionPickTarget cup_vision_target_{};
  restaurant_arm_sequence::SequenceMap arm_sequences_;
  restaurant_arm_sequence::BindingMap arm_bindings_;
  std::deque<TagSample> tag_history_;
  ArmPoint current_arm_pose_{};
  bool current_arm_pose_valid_ = false;
  ArmPoint trash_drop_pose_{};
  bool trash_drop_template_valid_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  // 仅导出 C.UTF-8 环境变量不会改变 C++ 进程初始的 "C" locale。
  // 必须在 ros::init/log4cxx 初始化前继承环境 locale，否则中文 rosout
  // 会逐字节退化为问号。
  std::setlocale(LC_ALL, "");
  ros::init(argc, argv, "restaurant_2026");
  Restaurant2026Clean task;
  return task.run();
}
