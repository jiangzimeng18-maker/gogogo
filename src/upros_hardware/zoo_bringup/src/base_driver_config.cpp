#include "base_driver_config.h"

#include "data_holder.h"
BaseDriverConfig::BaseDriverConfig(ros::NodeHandle &p) : pn(p)
{
}

BaseDriverConfig::~BaseDriverConfig()
{
}

void BaseDriverConfig::init()
{
  // comm param
  pn.param<std::string>("port", port, "/dev/ttyACM0");
  pn.param<int>("buadrate", buadrate, 115200);
  pn.param<float>("motor_encoder", motor_encoder, 64.0);
  pn.param<float>("motor_ratio", motor_ratio, 90.0);
  pn.param<float>("diff_wheel_radius", diff_wheel_radius, 0.099);
  pn.param<float>("diff_wheel_track", diff_wheel_track, 0.216);
  pn.param<float>("max_linear_mps", max_linear_mps, 0.5);
  pn.param<float>("max_angular_rps", max_angular_rps, 1.5);
  pn.param<float>("cmd_vel_timeout_s", cmd_vel_timeout_s, 0.5);
  pn.param<float>("servo_feedback_rate_hz", servo_feedback_rate_hz, 20.0);
  pn.param<float>("servo_command_guard_s", servo_command_guard_s, 0.05);
  pn.param<float>("servo_feedback_resume_delay_s", servo_feedback_resume_delay_s, 0.05);

  ROS_INFO("port:%s buadrate:%d", port.c_str(), buadrate);
  ROS_INFO("motor_encoder:%.3f motor_ratio:%.3f", motor_encoder, motor_ratio);
  ROS_INFO("diff_wheel_radius:%.3f diff_wheel_track:%.3f", diff_wheel_radius, diff_wheel_track);
  ROS_INFO("max_linear_mps:%.3f max_angular_rps:%.3f cmd_vel_timeout_s:%.3f",
           max_linear_mps, max_angular_rps, cmd_vel_timeout_s);
  ROS_INFO("servo_feedback_rate_hz:%.3f servo_command_guard_s:%.3f servo_feedback_resume_delay_s:%.3f",
           servo_feedback_rate_hz, servo_command_guard_s,
           servo_feedback_resume_delay_s);

  pn.param<int>("chassis_type", chassis_type, 1);
  pn.param<std::string>("base_frame", base_frame, "base_link");
  pn.param<std::string>("odom_frame", odom_frame, "odom");
  pn.param<bool>("publish_tf", publish_tf, true);

  // topic name param
  pn.param<std::string>("cmd_vel_topic", cmd_vel_topic, "cmd_vel");
  pn.param<std::string>("odom_topic", odom_topic, "odom");
  pn.param<std::string>("cmd_single_servo_topic", cmd_single_servo_topic, "single_servo_topic");
  pn.param<std::string>("cmd_multiple_servo_topic", cmd_multiple_servo_topic, "multiple_servo_topic");
  pn.param<std::string>("servo_positions_topic", servo_positions_topic, "/servo_positions");

}
