
#ifndef ZOO_BRINGUP_BASE_DRIVER_CONFIG_H_
#define ZOO_BRINGUP_BASE_DRIVER_CONFIG_H_

#include <ros/ros.h>
#include <cstdint>
#include <string>

class BaseDriverConfig
{
public:
  BaseDriverConfig(ros::NodeHandle &p);
  ~BaseDriverConfig();

  void init();

public:
  std::string port;
  int32_t buadrate;

  int chassis_type;
  std::string base_frame;
  std::string odom_frame;

  bool publish_tf;

  float motor_encoder;
  float motor_ratio;
  float diff_wheel_radius;
  float diff_wheel_track;
  float max_linear_mps;
  float max_angular_rps;
  float cmd_vel_timeout_s;
  float servo_feedback_rate_hz;
  float servo_command_guard_s;
  float servo_feedback_resume_delay_s;

  std::string cmd_vel_topic;
  std::string cmd_single_servo_topic;
  std::string cmd_multiple_servo_topic;
  std::string servo_positions_topic;
  std::string odom_topic;
  ros::NodeHandle &pn;
};

#endif  // ZOO_BRINGUP_BASE_DRIVER_CONFIG_H_
