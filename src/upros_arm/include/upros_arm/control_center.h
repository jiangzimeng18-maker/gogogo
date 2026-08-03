#ifndef CONTROL_CENTER_H
#define CONTROL_CENTER_H

#include "upros_arm_driver.h"

#include <math.h>

#include "upros_message/ArmPosition.h"
#include "upros_message/ClawPosition.h"
#include "upros_message/ServoPosition.h"
#include "std_msgs/Int32MultiArray.h"
#include "std_srvs/Empty.h"
#include <ros/callback_queue.h>
#include <ros/spinner.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>

using namespace std;

class ControlCenter
{

public:
    ControlCenter(ros::NodeHandle &nh) : nn(nh) {}
    ~ControlCenter();
    void initROSModule();

private:
    ros::NodeHandle nn;
    ros::NodeHandle feedback_nh;
    ros::CallbackQueue feedback_queue;
    ros::Subscriber servo_feedback_sub;
    std::unique_ptr<ros::AsyncSpinner> feedback_spinner;
    ros::ServiceServer arm_pos_open_claw_service;
    ros::ServiceServer arm_pos_close_claw_service;
    ros::ServiceServer arm_pos_horizental_open_claw_service;
    ros::ServiceServer arm_pos_horizental_close_claw_service;
    ros::ServiceServer arm_position_service;
    ros::ServiceServer arm_position_stream_service;
    ros::ServiceServer grab_service;
    ros::ServiceServer claw_position_service;
    ros::ServiceServer servo_position_service;
    ros::ServiceServer release_service;
    ros::ServiceServer zero_service;

    UPROS_ARM upros_arm;

    std::mutex servo_feedback_mutex;
    std::array<int, 6> servo_feedback_angles{{0, 0, 0, 0, 0, 0}};
    std::uint64_t servo_feedback_sequence = 0;
    ros::WallTime last_servo_feedback_wall;
    bool command_feedback_configuration_valid = false;
    std::array<int, 6> command_feedback_tolerance{{30, 70, 60, 50, 30, 50}};
    int command_feedback_stable_samples = 1;
    double command_feedback_timeout_s = 20.0;
    double command_feedback_max_age_s = 0.5;
    int command_feedback_retry_count = 2;
    double command_feedback_retry_interval_s = 1.5;
    int command_feedback_retry_min_progress = 5;
    int release_open_feedback_threshold = 550;
    int release_feedback_stable_samples = 3;
    double release_feedback_timeout_s = 3.0;
    double release_feedback_max_age_s = 0.5;
    std::string servo_feedback_topic = "/servo_positions";

    bool arm_position_open_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp);
    bool arm_position_close_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp);
    bool arm_position_horizental_open_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp);
    bool arm_position_horizental_close_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp);
    bool arm_position_stream_callback(upros_message::ArmPosition::Request &req,
                                      upros_message::ArmPosition::Response &resp);
    bool grab_callback(std_srvs::Empty::Request &req, std_srvs::Empty::Response &resp);
    bool claw_position_callback(upros_message::ClawPosition::Request &req,
                                upros_message::ClawPosition::Response &resp);
    bool servo_position_callback(upros_message::ServoPosition::Request &req,
                                 upros_message::ServoPosition::Response &resp);
    bool loose_callback(std_srvs::Empty::Request &req, std_srvs::Empty::Response &resp);
    bool zero_callback(std_srvs::Empty::Request &req, std_srvs::Empty::Response &resp);
    void servo_feedback_callback(const std_msgs::Int32MultiArray::ConstPtr &msg);
    bool wait_for_claw_open_feedback(std::uint64_t sequence_before_command);
    bool wait_for_last_command_feedback(std::uint64_t sequence_before_command,
                                        const std::string &label);
    std::uint64_t current_feedback_sequence();
    int current_servo_feedback_angle(std::size_t index);
};

#endif
