#include "base_driver.h"
#include "data_holder.h"

#include "serial_transport.h"
#include "simple_dataframe_master.h"
#include <boost/assign/list_of.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdint.h>

BaseDriver *BaseDriver::instance = NULL;

namespace
{
// Convert a pair of signed 32-bit encoder counters into a small signed delta.
// The wrap handling is useful for long-running drivers; the jump threshold
// rejects resets or corrupt serial frames instead of turning them into metres
// of false motion.
bool encoder_delta(int32 current, int32 previous, int threshold, int32 &delta)
{
    int64_t raw_delta = static_cast<int64_t>(current) - static_cast<int64_t>(previous);
    const int64_t counter_range = (static_cast<int64_t>(1) << 32);
    const int64_t max_count = (counter_range / 2) - 1;
    const int64_t min_count = -(counter_range / 2);

    if (raw_delta > max_count)
        raw_delta -= counter_range;
    else if (raw_delta < min_count)
        raw_delta += counter_range;

    if (raw_delta > threshold || raw_delta < -threshold)
        return false;

    delta = static_cast<int32>(raw_delta);
    return true;
}

float wrap_angle(float angle)
{
    return atan2(sin(angle), cos(angle));
}
}

BaseDriver::BaseDriver() : nh(), pn("~"), bdg(pn), driver_ready(false)
{
    // 初始化配置
    bdg.init();
    if (bdg.chassis_type != 3)
    {
        ROS_FATAL("This workspace only supports the W2A differential chassis (chassis_type=3)");
        return;
    }
    if (!std::isfinite(bdg.motor_encoder) || !std::isfinite(bdg.motor_ratio) ||
        !std::isfinite(bdg.diff_wheel_radius) || !std::isfinite(bdg.diff_wheel_track) ||
        !(bdg.motor_encoder > 0.0f) || !(bdg.motor_ratio > 0.0f) ||
        !(bdg.diff_wheel_radius > 0.0f) || !(bdg.diff_wheel_track > 0.0f))
    {
        ROS_FATAL("Invalid W2A encoder or wheel odometry parameters");
        return;
    }
    if (!std::isfinite(bdg.max_linear_mps) || !std::isfinite(bdg.max_angular_rps) ||
        !std::isfinite(bdg.cmd_vel_timeout_s) ||
        !(bdg.max_linear_mps > 0.0f) || bdg.max_linear_mps > 2.0f ||
        !(bdg.max_angular_rps > 0.0f) || bdg.max_angular_rps > 5.0f ||
        !(bdg.cmd_vel_timeout_s > 0.0f) || bdg.cmd_vel_timeout_s > 5.0f)
    {
        ROS_FATAL("Invalid W2A velocity limit or command timeout");
        return;
    }
    if (!std::isfinite(bdg.servo_feedback_rate_hz) ||
        bdg.servo_feedback_rate_hz < 1.0f || bdg.servo_feedback_rate_hz > 50.0f)
    {
        ROS_FATAL("Invalid servo_feedback_rate_hz; expected a value in [1, 50]");
        return;
    }
    if (!std::isfinite(bdg.servo_command_guard_s) ||
        !std::isfinite(bdg.servo_feedback_resume_delay_s) ||
        bdg.servo_command_guard_s < 0.005f || bdg.servo_command_guard_s > 0.2f ||
        bdg.servo_feedback_resume_delay_s < 0.005f ||
        bdg.servo_feedback_resume_delay_s > 0.2f)
    {
        ROS_FATAL("Invalid servo serial quiet-window parameters; expected values in [0.005, 0.2] s");
        return;
    }
    devide_clock_servo_feedback = std::max(
        1, static_cast<int>(std::lround(1000.0 / bdg.servo_feedback_rate_hz)));

    trans = boost::make_shared<Serial_transport>(bdg.port, bdg.buadrate);
    frame = boost::make_shared<Simple_dataframe>(trans.get());

    ROS_INFO("BaseDriver startup");
    if (trans->init())
    {
        ROS_INFO("connected to main board");
    }
    else
    {
        ROS_ERROR("oops!!! can't connect to main board");
        return;
    }

    ros::Duration(1).sleep(); // wait for device
    ROS_INFO("end sleep");

    frame->init();
    // 底盘初始化
    init_chassis();
    ros::Duration(0.3).sleep();
    init_chassis();
    // 初始化里程计
    init_cmd_odom();
    init_sensor();
    driver_ready = true;
}

BaseDriver::~BaseDriver()
{
    // Never delete the singleton from its own destructor: that recursively
    // enters this destructor and can double-free the object.
    if (instance == this)
        instance = NULL;
}

// 设置底盘形态
void BaseDriver::init_chassis()
{
    ROS_INFO_STREAM("chassiss_type [" << bdg.chassis_type << "]");
    Data_holder::get()->chassiss_type.type = bdg.chassis_type;
    frame->interact(ID_SET_ROBOT_CHASSIS_TYPE);
}

// 初始化底盘
void BaseDriver::init_cmd_odom()
{
    //先给里程计清零
    Data_holder::get()->clear_odom.clear = 1;
    frame->interact(ID_CLEAR_ODOM);

    ROS_INFO_STREAM("subscribe cmd topic on [" << bdg.cmd_vel_topic << "]");
    cmd_vel_sub = nh.subscribe(bdg.cmd_vel_topic, 1, &BaseDriver::cmd_vel_callback, this);

    ROS_INFO_STREAM("advertise odom topic on [" << bdg.odom_topic << "]");
    odom_pub = nh.advertise<nav_msgs::Odometry>(bdg.odom_topic, 50);

    cmd_single_servo_sub = nh.subscribe(bdg.cmd_single_servo_topic, 10, &BaseDriver::cmd_single_servo_callback, this);
    cmd_multiple_servo_sub = nh.subscribe(bdg.cmd_multiple_servo_topic, 10, &BaseDriver::cmd_multiple_servo_callback, this);
    servo_positions_pub = nh.advertise<std_msgs::Int32MultiArray>(
        bdg.servo_positions_topic, 10);

    // 固件的 ID_GET_SERVO_INFO 请求一次可读取六个指定 ID；数组返回顺序与此处一致。
    Data_holder::get()->servo_ids.joint1 = 1;
    Data_holder::get()->servo_ids.joint2 = 2;
    Data_holder::get()->servo_ids.joint3 = 3;
    Data_holder::get()->servo_ids.joint4 = 4;
    Data_holder::get()->servo_ids.joint5 = 5;
    Data_holder::get()->servo_ids.claw_joint = 6;
    servo_positions_array.data.resize(6);
    published_servo_pos_update_count = Data_holder::get()->servo_pos_update_count;

    pos_x = 0.0f;
    pos_y = 0.0f;
    wheel_yaw = 0.0f;
    last_time = ros::Time::now();
    diff_encoder_ready = false;
    last_motor_1 = 0;
    last_motor_2 = 0;

    // init odom_trans
    odom_trans.header.frame_id = bdg.odom_frame;
    odom_trans.child_frame_id = bdg.base_frame;
    odom_trans.transform.translation.z = 0;

    // init odom
    odom.header.frame_id = bdg.odom_frame;
    odom.child_frame_id = bdg.base_frame;

    if (!bdg.publish_tf)
    {
        ROS_INFO_STREAM("init odom covariance");

        odom.pose.covariance = boost::assign::list_of(1e-3)(0)(0)(0)(0)(0)(0)(1e-3)(0)(0)(0)(0)(0)(0)(1e6)(0)(0)(0)(0)(0)(0)(1e6)(0)(0)(0)(0)(0)(0)(1e6)(0)(0)(0)(0)(0)(0)(1e3);

        odom.twist.covariance = boost::assign::list_of(1e-3)(0)(0)(0)(0)(0)(0)(1e-3)(0)(0)(0)(0)(0)(0)(1e6)(0)(0)(0)(0)(0)(0)(1e6)(0)(0)(0)(0)(0)(0)(1e6)(0)(0)(0)(0)(0)(0)(1e3);
    }

    need_update_speed = false;
    cmd_vel_active = false;
    last_cmd_vel_time = ros::Time::now();
}


// 初始化超声波传感器、TOF传感器信息
void BaseDriver::init_sensor()
{
    ul_sensor_pub1 = nh.advertise<sensor_msgs::Range>("/ul/sensor1", 50);
    ul_sensor_pub2 = nh.advertise<sensor_msgs::Range>("/ul/sensor2", 50);
    ul_sensor_pub3 = nh.advertise<sensor_msgs::Range>("/ul/sensor3", 50);
    ul_sensor_pub4 = nh.advertise<sensor_msgs::Range>("/ul/sensor4", 50);
    tof_pub1 = nh.advertise<sensor_msgs::Range>("/us/tof1", 50);
    tof_pub2 = nh.advertise<sensor_msgs::Range>("/us/tof2", 50);
    tof_pub3 = nh.advertise<sensor_msgs::Range>("/us/tof3", 50);
    tof_pub4 = nh.advertise<sensor_msgs::Range>("/us/tof4", 50);
    bump_sensor_pub = nh.advertise<std_msgs::Int16MultiArray>("/robot/bump_sensor", 50);

    ul_sensor1.radiation_type = 0;
    ul_sensor1.field_of_view = 0.3; // 角度范围
    ul_sensor1.max_range = 1.5;     // 最大范围
    ul_sensor1.min_range = 0.08;    // 最小范围

    ul_sensor2.radiation_type = 0;
    ul_sensor2.field_of_view = 0.3; // 角度范围
    ul_sensor2.max_range = 1.5;     // 最大范围
    ul_sensor2.min_range = 0.08;    // 最小范围

    ul_sensor3.radiation_type = 0;
    ul_sensor3.field_of_view = 0.3; // 角度范围
    ul_sensor3.max_range = 1.5;     // 最大范围
    ul_sensor3.min_range = 0.08;    // 最小范围

    ul_sensor4.radiation_type = 0;
    ul_sensor4.field_of_view = 0.3; // 角度范围
    ul_sensor4.max_range = 1.5;     // 最大范围
    ul_sensor4.min_range = 0.08;    // 最小范围

    tof1.radiation_type = 1;
    tof1.field_of_view = 0.3; // 角度范围
    tof1.max_range = 1.5;     // 最大范围
    tof1.min_range = 0.08;    // 最小范围

    tof2.radiation_type = 1;
    tof2.field_of_view = 0.3; // 角度范围
    tof2.max_range = 1.5;     // 最大范围
    tof2.min_range = 0.08;    // 最小范围

    tof3.radiation_type = 1;
    tof3.field_of_view = 0.3; // 角度范围
    tof3.max_range = 1.5;     // 最大范围
    tof3.min_range = 0.08;    // 最小范围

    tof4.radiation_type = 1;
    tof4.field_of_view = 0.3; // 角度范围
    tof4.max_range = 1.5;     // 最大范围
    tof4.min_range = 0.08;    // 最小范围
}

// 控制小车移动
void BaseDriver::cmd_vel_callback(const geometry_msgs::Twist &vel_cmd)
{
    if (!std::isfinite(vel_cmd.linear.x) || !std::isfinite(vel_cmd.angular.z))
    {
        Data_holder::get()->velocity.v_liner_x = 0;
        Data_holder::get()->velocity.v_liner_y = 0;
        Data_holder::get()->velocity.v_angular_z = 0;
        need_update_speed = true;
        cmd_vel_active = false;
        last_cmd_vel_time = ros::Time::now();
        ROS_WARN_THROTTLE(2.0, "Non-finite cmd_vel rejected; W2A stopped");
        return;
    }

    const double linear = std::max(-static_cast<double>(bdg.max_linear_mps),
                                   std::min(static_cast<double>(bdg.max_linear_mps),
                                            vel_cmd.linear.x));
    const double angular = std::max(-static_cast<double>(bdg.max_angular_rps),
                                    std::min(static_cast<double>(bdg.max_angular_rps),
                                             vel_cmd.angular.z));
    Data_holder::get()->velocity.v_liner_x = static_cast<int16_t>(std::lround(linear * 1000.0));
    Data_holder::get()->velocity.v_liner_y = 0;
    Data_holder::get()->velocity.v_angular_z = static_cast<int16_t>(std::lround(angular * 100.0));
    need_update_speed = true;
    cmd_vel_active = std::fabs(linear) > 1e-6 || std::fabs(angular) > 1e-6;
    last_cmd_vel_time = ros::Time::now();
}

// 单个舵机控制信息回调
void BaseDriver::cmd_single_servo_callback(const upros_message::SingleServo &servoData)
{
    uint8_t id = servoData.ID;
    if (id < 1 || id > 20)
    {
        ROS_WARN("Ignoring invalid servo ID: %u", static_cast<unsigned int>(id));
        return;
    }
    int16_t angle = servoData.Target_position_Angle;
    uint16_t speed = servoData.Rotation_Speed;
    Data_holder::get()->single_servo.ID = id;
    Data_holder::get()->single_servo.Target_position_Angle = angle;
    Data_holder::get()->single_servo.Rotation_Speed = speed;
    ROS_INFO("single servo id=%u,angle=%d,speed=%u",
             static_cast<unsigned int>(id), static_cast<int>(angle),
             static_cast<unsigned int>(speed));
    wait_for_servo_command_quiet_window();
    frame->interact(ID_SINGLE_SERVO);
    pause_servo_feedback_after_command();
}

// 多个舵机控制信息回调
void BaseDriver::cmd_multiple_servo_callback(const upros_message::MultipleServo &servoData)
{
    const std::size_t max_servo_count = 20;
    const std::size_t servo_count = std::min(servoData.servo_gather.size(), max_servo_count);
    if (servoData.servo_gather.size() > max_servo_count)
    {
        ROS_WARN("Received %zu servo commands; only the first %zu are supported",
                 servoData.servo_gather.size(), max_servo_count);
    }

    // The wire structure has no explicit count. Clear unused entries so a
    // shorter new command cannot resend stale servo IDs from an earlier call.
    std::memset(&Data_holder::get()->multiple_servo, 0,
                sizeof(Data_holder::get()->multiple_servo));
    for (std::size_t i = 0; i < servo_count; ++i)
    {
        const upros_message::SingleServo &servo = servoData.servo_gather[i];
        if (servo.ID < 1 || servo.ID > 20)
        {
            ROS_WARN("Ignoring invalid servo ID: %u", static_cast<unsigned int>(servo.ID));
            continue;
        }
        ROS_INFO("id=%u,angle=%d,speed=%u", static_cast<unsigned int>(servo.ID),
                 static_cast<int>(servo.Target_position_Angle),
                 static_cast<unsigned int>(servo.Rotation_Speed));
        Data_holder::get()->multiple_servo.servo_gather[i].ID = servo.ID;
        Data_holder::get()->multiple_servo.servo_gather[i].Target_position_Angle =
            servo.Target_position_Angle;
        Data_holder::get()->multiple_servo.servo_gather[i].Rotation_Speed =
            servo.Rotation_Speed;
    }
    wait_for_servo_command_quiet_window();
    frame->interact(ID_MULTPLE_SERVO);
    pause_servo_feedback_after_command();
}

void BaseDriver::work_loop()
{
    if (!driver_ready)
    {
        ROS_FATAL("Base driver is not ready; refusing to enter the work loop");
        return;
    }

    ros::Rate loop(1000);
    while (ros::ok())
    {
        //异步更新传感器
        if (!(clock % devide_clock_senser))
        {
            update_sensor();
        }
        
        //异步更新碰撞
        if (!(clock % devide_clock_senser_status))
        {
            update_sensor_status();
        }

        //异步更新里程计
        if (!(clock % devide_clock_odom))
        {
            update_motor_encoder();
        }
        
        if (!(clock % devide_clock_speed))
        {
            update_speed();
        }

        // 与其他串口查询错开半个周期，避免所有请求集中在 clock=0。
        if ((clock % devide_clock_servo_feedback) ==
            (devide_clock_servo_feedback / 2))
        {
            request_servo_positions();
        }

        clock++;
        if (clock >= 30000)
        {
            clock = 0;
        }

        frame->recv_proc();
        publish_servo_positions_if_updated();
        loop.sleep();
        ros::spinOnce();
    }
}

void BaseDriver::request_servo_positions()
{
    const ros::WallTime now = ros::WallTime::now();
    if (!servo_feedback_resume_wall.isZero() && now < servo_feedback_resume_wall)
        return;

    // 串口传输是异步的；响应会由 work_loop 后续的 recv_proc() 解析。
    last_servo_feedback_request_wall = now;
    frame->interact(ID_GET_SERVO_INFO);
}

void BaseDriver::wait_for_servo_command_quiet_window()
{
    const ros::WallTime now = ros::WallTime::now();
    if (!last_servo_feedback_request_wall.isZero())
    {
        const double elapsed_s = (now - last_servo_feedback_request_wall).toSec();
        const double wait_s = static_cast<double>(bdg.servo_command_guard_s) - elapsed_s;
        if (wait_s > 0.0)
        {
            ROS_DEBUG("Waiting %.4fs for the servo feedback transaction to clear", wait_s);
            ros::WallDuration(wait_s).sleep();
        }
    }

    // 静默窗结束后先解析已经到达的位置响应，再发送控制包。
    frame->recv_proc();
    publish_servo_positions_if_updated();
}

void BaseDriver::pause_servo_feedback_after_command()
{
    // 控制包发出后暂停一次位置查询，避免主控板仍在向舵机总线下发动作时
    // 又收到六舵机读取请求。后续新鲜反馈仍会自动恢复。
    servo_feedback_resume_wall =
        ros::WallTime::now() +
        ros::WallDuration(static_cast<double>(bdg.servo_feedback_resume_delay_s));
}

void BaseDriver::publish_servo_positions_if_updated()
{
    Data_holder *holder = Data_holder::get();
    if (holder->servo_pos_update_count == published_servo_pos_update_count)
        return;

    published_servo_pos_update_count = holder->servo_pos_update_count;
    for (std::size_t index = 0; index < servo_positions_array.data.size(); ++index)
    {
        servo_positions_array.data[index] = holder->servo_pos.servo_pos[index];
    }
    servo_positions_pub.publish(servo_positions_array);
}

// 下发速度控制指令
void BaseDriver::update_speed()
{
    const ros::Time now = ros::Time::now();
    if (cmd_vel_active &&
        (now < last_cmd_vel_time ||
         (now - last_cmd_vel_time).toSec() > bdg.cmd_vel_timeout_s))
    {
        Data_holder::get()->velocity.v_liner_x = 0;
        Data_holder::get()->velocity.v_liner_y = 0;
        Data_holder::get()->velocity.v_angular_z = 0;
        need_update_speed = true;
        cmd_vel_active = false;
        ROS_WARN_THROTTLE(2.0, "cmd_vel timed out; W2A stopped by driver watchdog");
    }

    if (need_update_speed)
    {
        frame->interact(ID_SET_VELOCITY);
        need_update_speed = false;
    }
}

// 发布超声波传感器、tof传感器信息
void BaseDriver::update_sensor()
{
    frame->interact(ID_UL_SENSOR);
    ul_sensor1.header.stamp = ros::Time::now();
    ul_sensor2.header.stamp = ros::Time::now();
    ul_sensor3.header.stamp = ros::Time::now();
    ul_sensor4.header.stamp = ros::Time::now();

    tof1.header.stamp = ros::Time::now();
    tof2.header.stamp = ros::Time::now();
    tof3.header.stamp = ros::Time::now();
    tof4.header.stamp = ros::Time::now();

    ul_sensor1.header.frame_id = "ul_sensor1";
    ul_sensor2.header.frame_id = "ul_sensor2";
    ul_sensor3.header.frame_id = "ul_sensor3";
    ul_sensor4.header.frame_id = "ul_sensor4";

    tof1.header.frame_id = "tof1";
    tof2.header.frame_id = "tof2";
    tof3.header.frame_id = "tof3";
    tof4.header.frame_id = "tof4";

    ul_sensor1.range = Data_holder::get()->ul_sensor.ul1 / 1000.0;
    ul_sensor2.range = Data_holder::get()->ul_sensor.ul2 / 1000.0;
    ul_sensor3.range = Data_holder::get()->ul_sensor.ul3 / 1000.0;
    ul_sensor4.range = Data_holder::get()->ul_sensor.ul4 / 1000.0;

    tof1.range = Data_holder::get()->ul_sensor.tof1 / 1000.0;
    tof2.range = Data_holder::get()->ul_sensor.tof2 / 1000.0;
    tof3.range = Data_holder::get()->ul_sensor.tof3 / 1000.0;
    tof4.range = Data_holder::get()->ul_sensor.tof4 / 1000.0;

    ul_sensor_pub1.publish(ul_sensor1);
    ul_sensor_pub2.publish(ul_sensor2);
    ul_sensor_pub3.publish(ul_sensor3);
    ul_sensor_pub4.publish(ul_sensor4);

    tof_pub1.publish(tof1);
    tof_pub2.publish(tof2);
    tof_pub3.publish(tof3);
    tof_pub4.publish(tof4);
}

// 获取碰撞传感器状态
void BaseDriver::update_sensor_status()
{
    frame->interact(ID_SENSRO_STATUS);
    uint8_t collision = Data_holder::get()->sensor_status.collision;
    uint8_t c1 = (collision >> 0) & 1;
    uint8_t c2 = (collision >> 1) & 1;
    uint8_t c3 = (collision >> 2) & 1;
    uint8_t c4 = (collision >> 3) & 1;
    std::vector<int16_t> array({c1, c2, c3, c4});
    bump_sensor_array.data = array;
    bump_sensor_pub.publish(bump_sensor_array);
}

// 获取底盘电机编码器的值
void BaseDriver::update_motor_encoder()
{
    frame->interact(ID_GET_MOTOR_ENCODER);
    int32 motor1 = Data_holder::get()->encoder.motor1;
    int32 motor2 = Data_holder::get()->encoder.motor2;

    // The first counter sample is a baseline, not movement from zero.  W2A is
    // a differential chassis, so this also makes its wheel-only odometry safe
    // when the firmware reports an absolute counter after startup.
    if (!diff_encoder_ready)
    {
        last_motor_1 = motor1;
        last_motor_2 = motor2;
        diff_encoder_ready = true;
        last_time = ros::Time::now();
        return;
    }

    update_diff_odom(motor1, motor2);

    last_motor_1 = motor1;
    last_motor_2 = motor2;
}

// 计算两轮差速底盘里程计
void BaseDriver::update_diff_odom(int32 motor1_encoder, int32 motor2_encoder)
{
    int32 delta_left_counts = 0;
    int32 delta_right_counts = 0;
    ros::Time current_time = ros::Time::now();

    if (!encoder_delta(motor1_encoder, last_motor_1, motor_jump_threshold, delta_left_counts) ||
        !encoder_delta(motor2_encoder, last_motor_2, motor_jump_threshold, delta_right_counts))
    {
        last_time = current_time;
        ROS_WARN_THROTTLE(2.0, "Encoder jump detected; differential odometry update skipped");
        return;
    }

    if (!(bdg.motor_encoder > 0.0f) || !(bdg.motor_ratio > 0.0f) ||
        !(bdg.diff_wheel_radius > 0.0f) || !(bdg.diff_wheel_track > 0.0f))
    {
        ROS_ERROR_THROTTLE(5.0, "Invalid differential odometry parameters");
        return;
    }

    const float distance_per_count = static_cast<float>(M_PI) * bdg.diff_wheel_radius /
                                     (bdg.motor_encoder * bdg.motor_ratio);
    const float delta_left_encoder = delta_left_counts * distance_per_count;
    const float delta_right_encoder = delta_right_counts * distance_per_count;
    const float delta_distance = (delta_left_encoder + delta_right_encoder) / 2.0f;
    const float delta_yaw = (delta_right_encoder - delta_left_encoder) / bdg.diff_wheel_track;
    const float next_wheel_yaw = wrap_angle(wheel_yaw + delta_yaw);
    const float midpoint_yaw = wrap_angle(wheel_yaw + delta_yaw / 2.0f);
    float delta_time = (current_time - last_time).toSec();
    if (!(delta_time > 0.0f) || !std::isfinite(delta_time))
    {
        wheel_yaw = next_wheel_yaw;
        last_time = current_time;
        ROS_WARN_THROTTLE(2.0, "Invalid odometry time interval; odometry update skipped");
        return;
    }

    // Integrate in the midpoint heading to reduce turning bias.  The EKF will
    // fuse this encoder yaw with /imu/data independently; the same IMU sample
    // is no longer copied into wheel_odom.
    const float delta_x = delta_distance * cos(midpoint_yaw);
    const float delta_y = delta_distance * sin(midpoint_yaw);
    const float vx = delta_distance / delta_time;
    float vth = delta_yaw / delta_time;

    wheel_yaw = next_wheel_yaw;
    last_time = current_time;

    // 里程计xy
    pos_x += delta_x;
    pos_y += delta_y;

    // 里程计消息
    geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(wheel_yaw);

    if (bdg.publish_tf)
    {
        odom_trans.header.stamp = current_time;
        odom_trans.transform.translation.x = pos_x;
        odom_trans.transform.translation.y = pos_y;
        odom_trans.transform.rotation = odom_quat;
        odom_broadcaster.sendTransform(odom_trans);
    }
    odom.header.stamp = current_time;
    odom.pose.pose.position.x = pos_x;
    odom.pose.pose.position.y = pos_y;
    odom.pose.pose.orientation = odom_quat;
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.angular.z = vth;
    odom_pub.publish(odom);
}
