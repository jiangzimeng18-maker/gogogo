#include "upros_arm/control_center.h"

#include <cmath>
#include <sstream>

// 初始化
void ControlCenter::initROSModule()
{

    nn.param("command_feedback_stable_samples", command_feedback_stable_samples, 1);
    nn.param("command_feedback_timeout_s", command_feedback_timeout_s, 20.0);
    nn.param("command_feedback_max_age_s", command_feedback_max_age_s, 0.5);
    nn.param("command_feedback_retry_count", command_feedback_retry_count, 2);
    nn.param("command_feedback_retry_interval_s", command_feedback_retry_interval_s, 1.5);
    nn.param("command_feedback_retry_min_progress", command_feedback_retry_min_progress, 5);
    for (std::size_t index = 0; index < command_feedback_tolerance.size(); ++index)
    {
        nn.param("command_feedback_tolerance_servo_" + std::to_string(index + 1),
                 command_feedback_tolerance[index], command_feedback_tolerance[index]);
    }
    nn.param("release_open_feedback_threshold", release_open_feedback_threshold, 550);
    nn.param("release_feedback_stable_samples", release_feedback_stable_samples, 3);
    nn.param("release_feedback_timeout_s", release_feedback_timeout_s, 3.0);
    nn.param("release_feedback_max_age_s", release_feedback_max_age_s, 0.5);
    nn.param<std::string>("servo_feedback_topic", servo_feedback_topic, "/servo_positions");
    command_feedback_configuration_valid =
        command_feedback_stable_samples >= 1 && command_feedback_stable_samples <= 10 &&
        std::isfinite(command_feedback_timeout_s) && command_feedback_timeout_s >= 0.2 &&
        command_feedback_timeout_s <= 30.0 &&
        std::isfinite(command_feedback_max_age_s) && command_feedback_max_age_s >= 0.05 &&
        command_feedback_max_age_s <= 2.0 &&
        command_feedback_retry_count >= 0 && command_feedback_retry_count <= 5 &&
        std::isfinite(command_feedback_retry_interval_s) &&
        command_feedback_retry_interval_s >= 0.2 &&
        command_feedback_retry_interval_s <= 5.0 &&
        command_feedback_retry_min_progress >= 1 &&
        command_feedback_retry_min_progress <= 100 &&
        release_open_feedback_threshold >= -600 && release_open_feedback_threshold <= 600 &&
        release_feedback_stable_samples >= 1 && release_feedback_stable_samples <= 20 &&
        std::isfinite(release_feedback_timeout_s) && release_feedback_timeout_s >= 0.2 &&
        release_feedback_timeout_s <= 10.0 &&
        std::isfinite(release_feedback_max_age_s) && release_feedback_max_age_s >= 0.05 &&
        release_feedback_max_age_s <= 2.0 && !servo_feedback_topic.empty();
    for (std::size_t index = 0; index < command_feedback_tolerance.size(); ++index)
    {
        if (command_feedback_tolerance[index] < 1 ||
            command_feedback_tolerance[index] > 200)
            command_feedback_configuration_valid = false;
    }
    if (!command_feedback_configuration_valid)
    {
        ROS_FATAL("Invalid servo command feedback configuration; arm services will stay disabled");
        return;
    }

    // 单独的回调队列允许 release_service 等待反馈时，主服务队列仍保持单线程，
    // 从而不会让两个机械臂动作回调并发修改逆解和舵机命令状态。
    feedback_nh.setCallbackQueue(&feedback_queue);
    servo_feedback_sub = feedback_nh.subscribe(
        servo_feedback_topic, 20, &ControlCenter::servo_feedback_callback, this);
    feedback_spinner.reset(new ros::AsyncSpinner(1, &feedback_queue));
    feedback_spinner->start();

    // 初始化打开夹爪运动service
    arm_pos_open_claw_service = nn.advertiseService("arm_pos_service_open", &ControlCenter::arm_position_open_claw_callback, this);

    // 初始化闭合夹爪运动service
    arm_pos_close_claw_service = nn.advertiseService("arm_pos_service_close", &ControlCenter::arm_position_close_claw_callback, this);

    // 初始化打开夹爪，末端水平运动service
    arm_pos_horizental_open_claw_service = nn.advertiseService("arm_pos_hor_service_open", &ControlCenter::arm_position_horizental_open_claw_callback, this);

    // 初始化闭合夹爪，末端水平运动service
    arm_pos_horizental_close_claw_service = nn.advertiseService("arm_pos_hor_service_close", &ControlCenter::arm_position_horizental_close_claw_callback, this);

    // 通用笛卡尔运动只改变 1~4 号关节，并保持当前腕部与夹爪目标。
    // 旧 open/close 服务继续保留兼容，不再要求动作表维护虚构的夹爪状态。
    arm_position_service = nn.advertiseService(
        "arm_position_service",
        &ControlCenter::arm_position_horizental_close_claw_callback, this);

    // 只供 path 内部插值采样使用：完成逆解、软件限位检查和命令发布后立即返回，
    // 不等待舵机到位。每个操作者在 YAML 中显式写出的途径点/终点仍必须调用上面的
    // arm_position_service，并收到真实位置反馈后才能进入下一段。
    arm_position_stream_service = nn.advertiseService(
        "arm_position_stream_service",
        &ControlCenter::arm_position_stream_callback, this);

    // 初始化抓取service
    grab_service = nn.advertiseService("grab_service", &ControlCenter::grab_callback, this);

    // 初始化可调夹爪目标角度 service；角度单位 0.1 度。
    claw_position_service = nn.advertiseService(
        "claw_position_service", &ControlCenter::claw_position_callback, this);

    // 单舵机通用服务用于腕部倾倒等动作；同样必须等实际位置反馈。
    servo_position_service = nn.advertiseService(
        "servo_position_service", &ControlCenter::servo_position_callback, this);

    // 初始化放松service
    release_service = nn.advertiseService("release_service", &ControlCenter::loose_callback, this);

    // 初始化归零service
    zero_service = nn.advertiseService("zero_service", &ControlCenter::zero_callback, this);

}

ControlCenter::~ControlCenter()
{
    if (feedback_spinner)
        feedback_spinner->stop();
}

//打开夹爪机械臂运动请求：传入位置参数，单位毫米，右x正，前y正，上z正，控制机械臂运动，如果 resp.status 返回0，表示超出机械臂运动范围，返回1表示可以运动
bool ControlCenter::arm_position_open_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp)
{
    float x = req.x;
    float y = req.y;
    float z = req.z;
    ROS_INFO("arm position controller :x = %.2f, y = %.2f,z = %.2f", x, y, z);
    resp.status = upros_arm.inverseFind(x, y, z) ? 1 : 0;
    if (!resp.status)
    {
        ROS_WARN("arm target is unreachable; command rejected");
        return true;
    }
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    if (!upros_arm.inverseMoveToGrab())
    {
        resp.status = 0;
        ROS_ERROR("arm command exceeded configured servo software limits");
    }
    else if (!wait_for_last_command_feedback(sequence_before_command,
                                             "arm_position_open"))
    {
        resp.status = 0;
    }
    return true;
}

//闭合夹爪机械臂运动请求：传入位置参数，单位毫米，右x正，前y正，上z正，控制机械臂运动，如果 resp.status 返回0，表示超出机械臂运动范围，返回1表示可以运动
bool ControlCenter::arm_position_close_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp)
{
    float x = req.x;
    float y = req.y;
    float z = req.z;
    ROS_INFO("arm position controller :x = %.2f, y = %.2f,z = %.2f", x, y, z);
    resp.status = upros_arm.inverseFind(x, y, z) ? 1 : 0;
    if (!resp.status)
    {
        ROS_WARN("arm target is unreachable; command rejected");
        return true;
    }
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    if (!upros_arm.inverseMoveToPut())
    {
        resp.status = 0;
        ROS_ERROR("arm command exceeded configured servo software limits");
    }
    else if (!wait_for_last_command_feedback(sequence_before_command,
                                             "arm_position_close"))
    {
        resp.status = 0;
    }
    return true;
}

//打开夹爪,末端水平,机械臂运动请求：传入位置参数，单位毫米，右x正，前y正，上z正，控制机械臂运动，如果 resp.status 返回0，表示超出机械臂运动范围，返回1表示可以运动
bool ControlCenter::arm_position_horizental_open_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp)
{
    float x = req.x;
    float y = req.y;
    float z = req.z;
    ROS_INFO("arm position controller :x = %.2f, y = %.2f,z = %.2f", x, y, z);
    resp.status = upros_arm.inverseHorizentalFind(x, y, z) ? 1 : 0;
    if (!resp.status)
    {
        ROS_WARN("horizontal arm target is unreachable; command rejected");
        return true;
    }
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    if (!upros_arm.inverseMoveToGrab())
    {
        resp.status = 0;
        ROS_ERROR("horizontal arm command exceeded configured servo software limits");
    }
    else if (!wait_for_last_command_feedback(sequence_before_command,
                                             "arm_position_horizontal_open"))
    {
        resp.status = 0;
    }
    return true;
}

//闭合夹爪,末端水平,机械臂运动请求：传入位置参数，单位毫米，右x正，前y正，上z正，控制机械臂运动，如果 resp.status 返回0，表示超出机械臂运动范围，返回1表示可以运动
bool ControlCenter::arm_position_horizental_close_claw_callback(upros_message::ArmPosition::Request &req, upros_message::ArmPosition::Response &resp)
{
    float x = req.x;
    float y = req.y;
    float z = req.z;
    ROS_INFO("arm position controller :x = %.2f, y = %.2f,z = %.2f", x, y, z);
    resp.status = upros_arm.inverseHorizentalFind(x, y, z) ? 1 : 0;
    if (!resp.status)
    {
        ROS_WARN("horizontal arm target is unreachable; command rejected");
        return true;
    }
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    if (!upros_arm.inverseMoveToPut())
    {
        resp.status = 0;
        ROS_ERROR("horizontal arm command exceeded configured servo software limits");
    }
    else if (!wait_for_last_command_feedback(sequence_before_command,
                                             "arm_position_horizontal_close"))
    {
        resp.status = 0;
    }
    return true;
}

// path 内部插值命令：只确认目标已通过逆解/软件限位并发布到底层命令 topic。
// 这个服务绝不能用于 YAML 显式点、普通 move、夹爪或单舵机动作的完成判定。
bool ControlCenter::arm_position_stream_callback(
    upros_message::ArmPosition::Request &req,
    upros_message::ArmPosition::Response &resp)
{
    const float x = req.x;
    const float y = req.y;
    const float z = req.z;
    ROS_DEBUG("arm path stream command: x=%.2f, y=%.2f, z=%.2f", x, y, z);
    resp.status = upros_arm.inverseHorizentalFind(x, y, z, false) ? 1 : 0;
    if (!resp.status)
    {
        ROS_WARN("horizontal arm stream target is unreachable; command rejected");
        return true;
    }
    if (!upros_arm.inverseMoveToPut())
    {
        resp.status = 0;
        ROS_ERROR("horizontal arm stream command exceeded configured servo software limits");
    }
    return true;
}

bool ControlCenter::grab_callback(std_srvs::Empty::Request &, std_srvs::Empty::Response &)
{
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    return upros_arm.claw_close() &&
           wait_for_last_command_feedback(sequence_before_command, "grab claw");
}

bool ControlCenter::claw_position_callback(upros_message::ClawPosition::Request &req,
                                           upros_message::ClawPosition::Response &resp)
{
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    resp.success = upros_arm.claw_move(req.target_angle, req.speed) &&
                   wait_for_last_command_feedback(sequence_before_command,
                                                  "claw position");
    if (resp.success && req.target_angle >= release_open_feedback_threshold)
    {
        // 通用 claw 动作配置为完全张开时，沿用 release_service 的连续三帧确认。
        // 上层因此可以自由配置角度/速度，同时仍能确认物体确实已经松开。
        resp.success = wait_for_claw_open_feedback(sequence_before_command);
    }
    if (!resp.success)
    {
        ROS_ERROR("Claw target %d at speed %u was rejected", req.target_angle,
                  static_cast<unsigned int>(req.speed));
    }
    return true;
}

bool ControlCenter::servo_position_callback(upros_message::ServoPosition::Request &req,
                                            upros_message::ServoPosition::Response &resp)
{
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    resp.success = upros_arm.servo_move(req.servo_id, req.target_angle, req.speed) &&
                   wait_for_last_command_feedback(sequence_before_command,
                                                  "single servo position");
    resp.actual_angle = current_servo_feedback_angle(
        req.servo_id >= 1 && req.servo_id <= 6
            ? static_cast<std::size_t>(req.servo_id - 1)
            : 0);
    if (!resp.success)
    {
        ROS_ERROR("Servo %u target %d at speed %u was not confirmed; actual=%d",
                  static_cast<unsigned int>(req.servo_id), req.target_angle,
                  static_cast<unsigned int>(req.speed), resp.actual_angle);
    }
    return true;
}

bool ControlCenter::loose_callback(std_srvs::Empty::Request &, std_srvs::Empty::Response &)
{
    if (!command_feedback_configuration_valid)
        return false;

    const std::uint64_t sequence_before_command = current_feedback_sequence();
    if (!upros_arm.claw_open())
        return false;
    if (!wait_for_last_command_feedback(sequence_before_command,
                                        "release claw command"))
        return false;

    // 服务只有在 6 号舵机的实际位置连续达到开爪阈值后才成功返回。
    // 上层因此不会把“消息已发布”误当成“纸杯已经松开”。
    return wait_for_claw_open_feedback(sequence_before_command);
}

void ControlCenter::servo_feedback_callback(const std_msgs::Int32MultiArray::ConstPtr &msg)
{
    if (msg->data.size() != 6)
    {
        ROS_WARN_THROTTLE(2.0, "Ignoring /servo_positions with %zu entries; expected 6",
                          msg->data.size());
        return;
    }
    for (std::size_t index = 0; index < msg->data.size(); ++index)
    {
        if (msg->data[index] < -5000 || msg->data[index] > 5000)
        {
            ROS_WARN_THROTTLE(2.0, "Ignoring implausible servo %zu feedback angle: %d",
                              index + 1, msg->data[index]);
            return;
        }
    }
    std::lock_guard<std::mutex> lock(servo_feedback_mutex);
    for (std::size_t index = 0; index < servo_feedback_angles.size(); ++index)
        servo_feedback_angles[index] = msg->data[index];
    last_servo_feedback_wall = ros::WallTime::now();
    ++servo_feedback_sequence;
}

std::uint64_t ControlCenter::current_feedback_sequence()
{
    std::lock_guard<std::mutex> lock(servo_feedback_mutex);
    return servo_feedback_sequence;
}

int ControlCenter::current_servo_feedback_angle(std::size_t index)
{
    std::lock_guard<std::mutex> lock(servo_feedback_mutex);
    return index < servo_feedback_angles.size() ? servo_feedback_angles[index] : 0;
}

bool ControlCenter::wait_for_last_command_feedback(
    std::uint64_t sequence_before_command, const std::string &label)
{
    const std::array<int, 6> targets = upros_arm.lastCommandedAngles();
    const std::array<bool, 6> mask = upros_arm.lastCommandedMask();
    const ros::WallTime start_time = ros::WallTime::now();
    const ros::WallTime deadline =
        start_time + ros::WallDuration(command_feedback_timeout_s);
    ros::WallTime next_progress_log = start_time + ros::WallDuration(2.0);
    ros::WallTime next_retry_time =
        start_time + ros::WallDuration(command_feedback_retry_interval_s);
    std::uint64_t last_processed_sequence = sequence_before_command;
    int stable_samples = 0;
    int retry_count = 0;
    bool retry_checkpoint_valid = false;
    int retry_checkpoint_error = 0;
    int best_error_since_checkpoint = std::numeric_limits<int>::max();
    std::array<int, 6> actual{{0, 0, 0, 0, 0, 0}};
    ros::WallTime last_feedback_time;
    ros::WallRate rate(100.0);
    while (ros::ok() && ros::WallTime::now() < deadline)
    {
        std::uint64_t sequence = 0;
        {
            std::lock_guard<std::mutex> lock(servo_feedback_mutex);
            sequence = servo_feedback_sequence;
            actual = servo_feedback_angles;
            last_feedback_time = last_servo_feedback_wall;
        }
        if (sequence != last_processed_sequence)
        {
            last_processed_sequence = sequence;
            const ros::WallTime now = ros::WallTime::now();
            const double age_s = last_feedback_time.isZero()
                                     ? std::numeric_limits<double>::infinity()
                                     : (now - last_feedback_time).toSec();
            bool all_reached = age_s <= command_feedback_max_age_s;
            int maximum_error = 0;
            for (std::size_t index = 0; index < mask.size(); ++index)
            {
                if (!mask[index])
                    continue;
                const int error = std::abs(actual[index] - targets[index]);
                maximum_error = std::max(maximum_error, error);
                if (error > command_feedback_tolerance[index])
                {
                    all_reached = false;
                }
            }
            stable_samples = all_reached ? stable_samples + 1 : 0;
            if (stable_samples >= command_feedback_stable_samples)
            {
                ROS_DEBUG_STREAM("Servo feedback confirmed for " << label
                                 << " at sequence " << sequence << ".");
                return true;
            }
            if (!all_reached)
            {
                if (!retry_checkpoint_valid)
                {
                    retry_checkpoint_valid = true;
                    retry_checkpoint_error = maximum_error;
                    best_error_since_checkpoint = maximum_error;
                }
                else
                {
                    best_error_since_checkpoint =
                        std::min(best_error_since_checkpoint, maximum_error);
                }

                if (now >= next_retry_time &&
                    retry_count < command_feedback_retry_count)
                {
                    const int progress =
                        retry_checkpoint_error - best_error_since_checkpoint;
                    if (progress < command_feedback_retry_min_progress)
                    {
                        if (!upros_arm.resendLastCommand())
                        {
                            ROS_ERROR_STREAM("Failed to resend the current arm command during "
                                             << label << ".");
                            return false;
                        }
                        ++retry_count;
                        ROS_WARN_STREAM("SERVO_COMMAND_RETRY during " << label
                                        << "; retry=" << retry_count << "/"
                                        << command_feedback_retry_count
                                        << " no_progress=" << progress
                                        << " required_progress="
                                        << command_feedback_retry_min_progress
                                        << " max_error=" << maximum_error << ".");
                    }
                    retry_checkpoint_error = maximum_error;
                    best_error_since_checkpoint = maximum_error;
                    next_retry_time =
                        now + ros::WallDuration(command_feedback_retry_interval_s);
                }
            }
            if (!all_reached && now >= next_progress_log)
            {
                std::ostringstream pending;
                for (std::size_t index = 0; index < mask.size(); ++index)
                {
                    const int error = std::abs(actual[index] - targets[index]);
                    if (mask[index] && error > command_feedback_tolerance[index])
                    {
                        pending << " id=" << index + 1
                                << " target=" << targets[index]
                                << " actual=" << actual[index]
                                << " error=" << error
                                << " tolerance="
                                << command_feedback_tolerance[index] << ";";
                    }
                }
                ROS_INFO_STREAM("Waiting for servo feedback during " << label
                                << "; elapsed=" << (now - start_time).toSec()
                                << "s age=" << age_s << "s;" << pending.str());
                next_progress_log = now + ros::WallDuration(2.0);
            }
        }
        rate.sleep();
    }

    std::ostringstream details;
    for (std::size_t index = 0; index < mask.size(); ++index)
    {
        if (mask[index])
        {
            details << " id=" << index + 1 << " target=" << targets[index]
                    << " actual=" << actual[index]
                    << " error=" << std::abs(actual[index] - targets[index])
                    << " tolerance=" << command_feedback_tolerance[index] << ";";
        }
    }
    const double final_age_s = last_feedback_time.isZero()
                                   ? std::numeric_limits<double>::infinity()
                                   : (ros::WallTime::now() - last_feedback_time).toSec();
    ROS_ERROR_STREAM("Servo feedback timeout after " << command_feedback_timeout_s
                     << "s during " << label << "; age=" << final_age_s
                     << "s;" << details.str());
    return false;
}

bool ControlCenter::wait_for_claw_open_feedback(std::uint64_t sequence_before_command)
{
    ROS_INFO("Waiting for servo 6 to open: threshold=%d stable_samples=%d timeout=%.2fs",
             release_open_feedback_threshold, release_feedback_stable_samples,
             release_feedback_timeout_s);
    const ros::WallTime deadline =
        ros::WallTime::now() + ros::WallDuration(release_feedback_timeout_s);
    std::uint64_t last_processed_sequence = sequence_before_command;
    int stable_samples = 0;
    int last_angle = 0;
    ros::WallTime last_feedback_time;
    ros::WallRate rate(50.0);
    while (ros::ok() && ros::WallTime::now() < deadline)
    {
        std::uint64_t sequence = 0;
        {
            std::lock_guard<std::mutex> lock(servo_feedback_mutex);
            sequence = servo_feedback_sequence;
            last_angle = servo_feedback_angles[5];
            last_feedback_time = last_servo_feedback_wall;
        }
        if (sequence != last_processed_sequence)
        {
            last_processed_sequence = sequence;
            const double age_s = last_feedback_time.isZero()
                                     ? std::numeric_limits<double>::infinity()
                                     : (ros::WallTime::now() - last_feedback_time).toSec();
            if (age_s <= release_feedback_max_age_s &&
                last_angle >= release_open_feedback_threshold)
                ++stable_samples;
            else
                stable_samples = 0;

            ROS_INFO("Servo 6 feedback: angle=%d stable=%d/%d age=%.3fs",
                     last_angle, stable_samples, release_feedback_stable_samples, age_s);
            if (stable_samples >= release_feedback_stable_samples)
            {
                ROS_INFO("Servo 6 actual-open feedback confirmed at angle=%d", last_angle);
                return true;
            }
        }
        rate.sleep();
    }

    const double final_age_s = last_feedback_time.isZero()
                                   ? std::numeric_limits<double>::infinity()
                                   : (ros::WallTime::now() - last_feedback_time).toSec();
    ROS_ERROR("Servo 6 did not confirm open within %.2fs: last_angle=%d stable=%d/%d age=%.3fs",
              release_feedback_timeout_s, last_angle, stable_samples,
              release_feedback_stable_samples, final_age_s);
    return false;
}

bool ControlCenter::zero_callback(std_srvs::Empty::Request &, std_srvs::Empty::Response &)
{
    const std::uint64_t sequence_before_command = current_feedback_sequence();
    return upros_arm.go_home() &&
           wait_for_last_command_feedback(sequence_before_command, "zero arm");
}



int main(int argc, char **argv)
{
    ros::init(argc, argv, "control_center");
    ros::NodeHandle nh("~");
    ControlCenter control_center(nh);
    control_center.initROSModule();
    ros::spin();
    return 0;
}
