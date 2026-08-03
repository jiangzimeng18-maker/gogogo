#ifndef UPROS_ARM_H
#define UPROS_ARM_H

#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <iostream>
#include <cmath>
#include <string>
#include <vector>
#include <upros_message/SingleServo.h>
#include <upros_message/MultipleServo.h>

class UPROS_ARM
{

private:
    ros::Publisher single_joint_pub_;
    ros::Publisher multiple_joint_pub_;

    // 舵盘的偏移量
    std::vector<int> servo_bias_ = {0, 0, 0, 0, 0, 0};

    // 软件命令边界，单位为 0.1 度。当前值只用于阻止明显越界命令，
    // 正式比赛前仍需按每个实物关节的机械限位重新标定。
    std::vector<int> servo_min_angle_ = {-1350, -1350, -1350, -1350, -1500, -600};
    std::vector<int> servo_max_angle_ = {1350, 1350, 1350, 1350, 1500, 600};
    bool limits_valid_ = true;

    // 1,2,3,4四个逆运算末端关节的舵机位置
    std::vector<int> servo_angle = {0, 0, 0, 0};

    // 各个关节长度，单位毫米
    int l0 = 110;
    int l1 = 61;
    int l2 = 81;
    int l3 = 200;

    // 保存最近一次已成功下发的夹爪目标。搬运时只改变机械臂关节，
    // 不再把杯子/垃圾各自的夹持程度覆盖成固定 -600。
    int current_claw_angle = -600;
    int current_wrist_angle = 0;
    std::array<int, 6> last_commanded_angles_{{0, 0, 0, 0, 0, 0}};
    std::array<bool, 6> last_commanded_mask_{{false, false, false, false, false, false}};
    enum class LastCommandType { kNone, kSingle, kMultiple };
    LastCommandType last_command_type_ = LastCommandType::kNone;
    upros_message::SingleServo last_single_command_;
    upros_message::MultipleServo last_multiple_command_;

public:
    UPROS_ARM()
    {
        ros::NodeHandle n("~");
        n.getParam("servo_bias_1", servo_bias_[0]);
        n.getParam("servo_bias_2", servo_bias_[1]);
        n.getParam("servo_bias_3", servo_bias_[2]);
        n.getParam("servo_bias_4", servo_bias_[3]);
        n.getParam("servo_bias_5", servo_bias_[4]);
        n.getParam("servo_bias_6", servo_bias_[5]);
        for (std::size_t i = 0; i < servo_bias_.size(); ++i)
        {
            const std::string suffix = std::to_string(i + 1);
            n.param("servo_min_angle_" + suffix, servo_min_angle_[i], servo_min_angle_[i]);
            n.param("servo_max_angle_" + suffix, servo_max_angle_[i], servo_max_angle_[i]);
            if (servo_min_angle_[i] >= servo_max_angle_[i])
            {
                ROS_FATAL("Invalid software limit for servo %zu: [%d, %d]", i + 1,
                          servo_min_angle_[i], servo_max_angle_[i]);
                limits_valid_ = false;
            }
        }

        single_joint_pub_ = n.advertise<upros_message::SingleServo>("/single_servo_topic", 10);
        multiple_joint_pub_ = n.advertise<upros_message::MultipleServo>("/multiple_servo_topic", 10);

        ROS_INFO("The value of all bias is %d, %d, %d, %d, %d, %d", servo_bias_[0], servo_bias_[1], servo_bias_[2], servo_bias_[3], servo_bias_[4], servo_bias_[5]);
    }

    ~UPROS_ARM() {}

    // 打开夹爪函数
    bool commandWithinLimits(const upros_message::SingleServo &command) const
    {
        if (!limits_valid_)
        {
            ROS_ERROR("Arm commands are disabled because one or more software limits are invalid");
            return false;
        }
        if (command.ID < 1 || command.ID > servo_min_angle_.size())
        {
            ROS_ERROR("Servo ID %u is outside the configured arm range",
                      static_cast<unsigned int>(command.ID));
            return false;
        }
        const std::size_t index = static_cast<std::size_t>(command.ID - 1);
        if (command.Target_position_Angle < servo_min_angle_[index] ||
            command.Target_position_Angle > servo_max_angle_[index])
        {
            ROS_ERROR("Servo %u target %d is outside software limits [%d, %d]",
                      static_cast<unsigned int>(command.ID), command.Target_position_Angle,
                      servo_min_angle_[index], servo_max_angle_[index]);
            return false;
        }
        return true;
    }

    bool publishSingleCommand(const upros_message::SingleServo &command)
    {
        if (!commandWithinLimits(command))
            return false;
        const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(1.0);
        while (ros::ok() && single_joint_pub_.getNumSubscribers() == 0 &&
               ros::WallTime::now() < deadline)
            ros::WallDuration(0.05).sleep();
        if (single_joint_pub_.getNumSubscribers() == 0)
        {
            ROS_ERROR("No base driver subscribes to /single_servo_topic; command rejected");
            return false;
        }
        single_joint_pub_.publish(command);
        last_commanded_mask_.fill(false);
        const std::size_t index = static_cast<std::size_t>(command.ID - 1);
        last_commanded_angles_[index] = command.Target_position_Angle;
        last_commanded_mask_[index] = true;
        last_single_command_ = command;
        last_command_type_ = LastCommandType::kSingle;
        return true;
    }

    bool publishMultipleCommand(const upros_message::MultipleServo &command)
    {
        for (const auto &servo : command.servo_gather)
        {
            if (!commandWithinLimits(servo))
                return false;
        }
        const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(1.0);
        while (ros::ok() && multiple_joint_pub_.getNumSubscribers() == 0 &&
               ros::WallTime::now() < deadline)
            ros::WallDuration(0.05).sleep();
        if (multiple_joint_pub_.getNumSubscribers() == 0)
        {
            ROS_ERROR("No base driver subscribes to /multiple_servo_topic; command rejected");
            return false;
        }
        multiple_joint_pub_.publish(command);
        last_commanded_mask_.fill(false);
        for (const auto &servo : command.servo_gather)
        {
            const std::size_t index = static_cast<std::size_t>(servo.ID - 1);
            last_commanded_angles_[index] = servo.Target_position_Angle;
            last_commanded_mask_[index] = true;
        }
        last_multiple_command_ = command;
        last_command_type_ = LastCommandType::kMultiple;
        return true;
    }

    bool resendLastCommand()
    {
        if (last_command_type_ == LastCommandType::kSingle)
        {
            const upros_message::SingleServo command = last_single_command_;
            return publishSingleCommand(command);
        }
        if (last_command_type_ == LastCommandType::kMultiple)
        {
            const upros_message::MultipleServo command = last_multiple_command_;
            return publishMultipleCommand(command);
        }
        ROS_ERROR("No previous arm command is available for retry");
        return false;
    }

    std::array<int, 6> lastCommandedAngles() const
    {
        return last_commanded_angles_;
    }

    std::array<bool, 6> lastCommandedMask() const
    {
        return last_commanded_mask_;
    }

    bool servo_move(int servo_id, int target_angle, int speed)
    {
        if (servo_id < 1 || servo_id > 6)
        {
            ROS_ERROR("Servo ID %d is outside [1, 6]", servo_id);
            return false;
        }
        if (speed < 1 || speed > 1000)
        {
            ROS_ERROR("Servo speed %d is outside [1, 1000]", speed);
            return false;
        }
        upros_message::SingleServo command;
        command.ID = static_cast<uint8_t>(servo_id);
        command.Rotation_Speed = static_cast<uint16_t>(speed);
        command.Target_position_Angle = static_cast<int16_t>(target_angle);
        if (!publishSingleCommand(command))
            return false;
        if (servo_id == 5)
            current_wrist_angle = target_angle;
        else if (servo_id == 6)
            current_claw_angle = target_angle;
        return true;
    }

    bool claw_move(int target_angle, int speed)
    {
        return servo_move(6, target_angle, speed);
    }

    bool claw_open()
    {
        return claw_move(600, 300);
    }

    // 闭合夹爪函数
    bool claw_close()
    {
        return claw_move(-600, 300);
    }

    // 回到零位，并保持最近一次成功下发的夹爪目标。
    bool go_home()
    {
        upros_message::MultipleServo multiple_servo;
        for (int i = 0; i < 6; i++)
        {
            upros_message::SingleServo single_servo;
            single_servo.ID = i + 1;
            single_servo.Rotation_Speed = 80;
            single_servo.Target_position_Angle = 0 + servo_bias_[i];
            if(i == 4){
                single_servo.Target_position_Angle = 0;
            }
            if(i == 5){
                single_servo.Target_position_Angle = current_claw_angle;
            }
            multiple_servo.servo_gather.push_back(single_servo);
        }
        if (!publishMultipleCommand(multiple_servo))
            return false;
        current_wrist_angle = 0;
        return true;
    }

    // 逆运动学分析：实机服务坐标为右 x 正、前 y 正、上 z 正，单位毫米。
    int inverseAnalysis(double dis_x, double dis_y, double dis_z, int alpha)
    {
        if (!std::isfinite(dis_x) || !std::isfinite(dis_y) || !std::isfinite(dis_z))
            return 8;

        // atan2 在 y=0 和象限切换时仍能给出连续、正确的云台角。
        const double theta1 = std::atan2(dis_x, dis_y) * 180.0 / M_PI;
        if (theta1 > 135.0 || theta1 < -135.0)
            return 9;

        // 计算在y_z平面上，整体的距离
        const double y123 = std::hypot(dis_y, dis_x);

        // 假设舵机3关节不变，计算y12和z12
        double y12 = y123 - l3 * std::cos(alpha * M_PI / 180.0);
        double z12 = dis_z - l0 - l3 * std::sin(alpha * M_PI / 180);

        if (z12 < -l0)
        {
            return 1; // 低于桌面了，肯定错误
        }
        const double arm_distance = std::hypot(y12, z12);
        if (!std::isfinite(arm_distance) || arm_distance < 1e-6)
        {
            return 8; // 避免后续除零和 NaN
        }
        if (arm_distance > (l1 + l2) || arm_distance < std::abs(l1 - l2))
        {
            return 2; // 目标不在两个连杆可达的圆环内
        }

        const double ccc_ratio = std::max(-1.0, std::min(1.0, y12 / arm_distance));
        double ccc = std::acos(ccc_ratio);

        // 余弦定理
        double bb = (arm_distance * arm_distance + l1 * l1 - l2 * l2) / (2 * l1 * arm_distance);
        if (bb > 1.0 + 1e-9 || bb < -1.0 - 1e-9)
        {
            return 3; // 超过cos值，肯定错误
        }
        bb = std::max(-1.0, std::min(1.0, bb));
        double bbb = std::acos(bb);

        double aa = (arm_distance * arm_distance + l2 * l2 - l1 * l1) / (2 * l2 * arm_distance);
        if (aa > 1.0 + 1e-9 || aa < -1.0 - 1e-9)
        {
            return 4; // 超过cos值，肯定错误
        }
        aa = std::max(-1.0, std::min(1.0, aa));
        double aaa = std::acos(aa);

        int zf_flag;
        if (z12 < 0)
        {
            zf_flag = -1;
        }
        else
        {
            zf_flag = 1;
        }

        // 计算第二个关节
        double theta2 = M_PI / 2 - (ccc * zf_flag + bbb);
        theta2 = theta2 * 180.0 / M_PI;
        if (theta2 > 135.0 || theta2 < -135.0)
        {
            return 5;
        }

        // 计算第三个关节
        double theta3 = aaa + bbb;
        theta3 = theta3 * 180.0 / M_PI;
        if (theta3 > 135.0 || theta3 < -135.0)
        {
            return 6;
        }

        // 计算第四个关节
        double theta4 = M_PI / 2 - alpha * M_PI / 180.0 - theta2 * M_PI / 180.0 - theta3 * M_PI / 180.0;
        theta4 = theta4 * 180.0 / M_PI;
        if (theta4 > 135.0 || theta4 < -135.0)
        {
            return 7;
        }

        servo_angle[0] = -theta1 * 10;
        servo_angle[1] = -theta2 * 10;
        servo_angle[2] = -theta3 * 10;
        servo_angle[3] = -theta4 * 10;

        return 0;
    }

    // 找到与水平面最大的夹角抓取
    int inverseFind(double x, double y, double z)
    {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            return 0;

        int best_alpha = 0;
        std::vector<int> alpha_list;
        int flag = 0;

        // 遍历-45度到0度角，解算出可行的逆运算都记录下来
        for (int i = -45; i <= 0; ++i)
        {
            if (inverseAnalysis(x, y, z, i) == 0)
            {
                alpha_list.push_back(i);
            }
        }

        // 使用与水平面夹角最大的角度进行抓取，更加方便
        if (alpha_list.size() > 0)
        {
            best_alpha = *std::min_element(alpha_list.begin(), alpha_list.end());
            flag = 1;
        }

        // 根据夹角与xyz坐标值，求解出四个关节舵机的角度
        if (flag)
        {
            inverseAnalysis(x, y, z, best_alpha);
            std::cout << "Alpha: " << best_alpha << std::endl;
            std::cout << "angle 0: " << servo_angle[0]
                      << " angle 1: " << servo_angle[1]
                      << " angle 2: " << servo_angle[2]
                      << " angle 3: " << servo_angle[3]
                      << std::endl;
        }

        return flag;
    }

    // 找到夹爪与水平面平行的抓取
    int inverseHorizentalFind(double x, double y, double z,
                              bool log_solution = true)
    {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            return 0;

        int flag = 0;

        if(inverseAnalysis(x,y,z,0) == 0)
        {
            if (log_solution)
            {
                std::cout << "angle 0: " << servo_angle[0]
                          << " angle 1: " << servo_angle[1]
                          << " angle 2: " << servo_angle[2]
                          << " angle 3: " << servo_angle[3]
                          << std::endl;
            }
            flag = 1;
        }
        
        return flag;
    }

    //基于逆运算运动去抓取，需要夹爪保持张开
    bool inverseMoveToGrab()
    {
        upros_message::MultipleServo multiple_servo;
        for (int i = 0; i < 6; i++)
        {
            upros_message::SingleServo single_servo;
            single_servo.ID = i + 1;
            single_servo.Rotation_Speed = 80;
            if(i < 4){
                single_servo.Target_position_Angle = servo_angle[i] + servo_bias_[i];
            }
            else if(i == 4){
                single_servo.Target_position_Angle = 0;
            }
            else{
                single_servo.Target_position_Angle = 580;
            }
            multiple_servo.servo_gather.push_back(single_servo);
        }
        if (!publishMultipleCommand(multiple_servo))
            return false;
        current_wrist_angle = 0;
        current_claw_angle = 580;
        return true;
    }
    // move_srv.request.y = 200.0;

    //基于逆运算运动去放置，需要夹爪保持闭合
    bool inverseMoveToPut()
    {
        upros_message::MultipleServo multiple_servo;
        for (int i = 0; i < 6; i++)
        {
            upros_message::SingleServo single_servo;
            single_servo.ID = i + 1;
            single_servo.Rotation_Speed = 80;
            if(i < 4){
                single_servo.Target_position_Angle = servo_angle[i] + servo_bias_[i];
            }
            else if(i == 4){
                single_servo.Target_position_Angle = current_wrist_angle;
            }
            else{
                single_servo.Target_position_Angle = current_claw_angle;
            }
            multiple_servo.servo_gather.push_back(single_servo);
        }
        return publishMultipleCommand(multiple_servo);
    }   
};

#endif
