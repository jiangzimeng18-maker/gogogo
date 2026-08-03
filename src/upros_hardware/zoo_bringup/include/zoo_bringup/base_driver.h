#ifndef ZOO_BRINGUP_BASE_DRIVER_H_
#define ZOO_BRINGUP_BASE_DRIVER_H_

#include <ros/ros.h>
#include <math.h>
#include <cstddef>
#include <cstdint>
#include <boost/shared_ptr.hpp>
#include "base_driver_config.h"
#include <geometry_msgs/Twist.h>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>
#include "zoo_bringup/transport.h"
#include "zoo_bringup/dataframe.h"
#include <upros_message/SingleServo.h>
#include <upros_message/MultipleServo.h>
#include <sensor_msgs/Range.h>
#include "std_msgs/Int16MultiArray.h"
#include "std_msgs/Int32MultiArray.h"
typedef int int32;
class BaseDriver
{
private:
  BaseDriver();

public:
  static BaseDriver *Instance()
  {
    if (instance == NULL)
      instance = new BaseDriver();

    return instance;
  }
  ~BaseDriver();
  void work_loop();
  bool ready() const
  {
    return driver_ready;
  }

private:
  void cmd_vel_callback(const geometry_msgs::Twist &vel_cmd);
  void cmd_single_servo_callback(const upros_message::SingleServo &servoData);
  void cmd_multiple_servo_callback(const upros_message::MultipleServo &servoData);
  void init_chassis();
  void init_cmd_odom();
  void init_sensor();
  void update_speed();
  void update_sensor();
  void update_sensor_status();
  void update_motor_encoder();
  void request_servo_positions();
  void publish_servo_positions_if_updated();
  void wait_for_servo_command_quiet_window();
  void pause_servo_feedback_after_command();
  void update_diff_odom(int32 motor1_encoder, int32 motor2_encoder);

public:
  BaseDriverConfig &getBaseDriverConfig()
  {
    return bdg;
  }

  ros::NodeHandle *getNodeHandle()
  {
    return &nh;
  }

  ros::NodeHandle *getPrivateNodeHandle()
  {
    return &pn;
  }

private:
  static BaseDriver *instance;
  // 里程计累加
  float pos_x;
  float pos_y;
  // 差速底盘仅由编码器积分得到的航向角；IMU 由 EKF 独立融合
  float wheel_yaw;
  ros::Time last_time;
  bool diff_encoder_ready;

  // 记录上一帧编码器数值，防跳变
  int last_motor_1;
  int last_motor_2;

  // NodeHandle 必须先于依赖私有句柄的配置对象构造。
  ros::NodeHandle nh;
  ros::NodeHandle pn;
  // 配置文件读取
  BaseDriverConfig bdg;
  // 串口通信
  boost::shared_ptr<Transport> trans;
  boost::shared_ptr<Dataframe> frame;

  // 底盘控制topic接收
  ros::Subscriber cmd_vel_sub;
  // 里程计发布
  ros::Publisher odom_pub;
  // 超声发布
  ros::Publisher ul_sensor_pub1, ul_sensor_pub2, ul_sensor_pub3, ul_sensor_pub4;
  // tof发布
  ros::Publisher tof_pub1, tof_pub2, tof_pub3, tof_pub4;
  // 碰撞传感器发布
  ros::Publisher bump_sensor_pub;
  // 数组下标 0..5 分别对应舵机 ID 1..6，数值单位沿用控制协议的 0.1 度。
  ros::Publisher servo_positions_pub;
  // 舵机相关
  ros::Subscriber cmd_single_servo_sub;
  ros::Subscriber cmd_multiple_servo_sub;

  // 里程计msg
  nav_msgs::Odometry odom;
  geometry_msgs::TransformStamped odom_trans;
  tf::TransformBroadcaster odom_broadcaster;
  // 超声传感器消息
  sensor_msgs::Range ul_sensor1, ul_sensor2, ul_sensor3, ul_sensor4;
  // tof传感器消息
  sensor_msgs::Range tof1, tof2, tof3, tof4;
  // 碰撞传感器消息
  std_msgs::Int16MultiArray bump_sensor_array;
  std_msgs::Int32MultiArray servo_positions_array;

  int devide_clock_senser = 200;
  int devide_clock_senser_status = 200;
  int devide_clock_odom = 50;
  int devide_clock_speed = 100;
  int devide_clock_servo_feedback = 100;

  int motor_jump_threshold = 1024;

  int clock = 0;

  bool need_update_speed;
  bool cmd_vel_active;
  ros::Time last_cmd_vel_time;
  std::uint64_t published_servo_pos_update_count = 0;
  ros::WallTime last_servo_feedback_request_wall;
  ros::WallTime servo_feedback_resume_wall;
  bool driver_ready;
};

#endif  // ZOO_BRINGUP_BASE_DRIVER_H_
