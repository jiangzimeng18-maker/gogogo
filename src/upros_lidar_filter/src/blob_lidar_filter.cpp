#include "ros/ros.h"
#include "sensor_msgs/Imu.h"
#include "sensor_msgs/LaserScan.h"

#include <algorithm>
#include <clocale>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <string>
#include <vector>

class LaserFilterNode
{
public:
    LaserFilterNode() : nh_("~")
    {
        nh_.param<std::string>("input_topic", input_topic_, "/scan");
        nh_.param<std::string>("output_topic", output_topic_, "/scan_filtered");
        nh_.param("min_range_m", min_range_m_, 0.25);
        nh_.param("max_range_m", max_range_m_, 12.0);
        nh_.param("isolation_threshold_m", isolation_threshold_m_, 0.05);
        nh_.param("use_scan_midpoint_stamp", use_scan_midpoint_stamp_, false);

        nh_.param("use_imu_rotation_compensation",
                  use_imu_rotation_compensation_, false);
        nh_.param<std::string>("imu_topic", imu_topic_, "/imu/data");
        nh_.param<std::string>("expected_imu_frame", expected_imu_frame_, "imu_link");
        nh_.param("imu_yaw_sign", imu_yaw_sign_, 1.0);
        nh_.param("imu_buffer_duration_s", imu_buffer_duration_s_, 1.0);
        nh_.param("imu_max_gap_s", imu_max_gap_s_, 0.08);
        nh_.param("imu_max_extrapolation_s", imu_max_extrapolation_s_, 0.02);
        nh_.param("imu_scan_wait_timeout_s", imu_scan_wait_timeout_s_, 0.12);
        nh_.param("imu_max_angular_velocity_radps",
                  imu_max_angular_velocity_radps_, 3.0);
        nh_.param("imu_max_scan_rotation_rad", imu_max_scan_rotation_rad_, 0.25);

        const bool basic_parameters_valid =
            std::isfinite(min_range_m_) && std::isfinite(max_range_m_) &&
            std::isfinite(isolation_threshold_m_) && min_range_m_ >= 0.0 &&
            max_range_m_ > min_range_m_ && isolation_threshold_m_ >= 0.0;
        const bool imu_parameters_valid =
            std::isfinite(imu_yaw_sign_) &&
            std::fabs(std::fabs(imu_yaw_sign_) - 1.0) <= 1e-9 &&
            std::isfinite(imu_buffer_duration_s_) &&
            imu_buffer_duration_s_ >= 0.5 && imu_buffer_duration_s_ <= 10.0 &&
            std::isfinite(imu_max_gap_s_) && imu_max_gap_s_ > 0.0 &&
            imu_max_gap_s_ <= 0.2 &&
            std::isfinite(imu_max_extrapolation_s_) &&
            imu_max_extrapolation_s_ >= 0.0 &&
            imu_max_extrapolation_s_ <= 0.1 &&
            std::isfinite(imu_scan_wait_timeout_s_) &&
            imu_scan_wait_timeout_s_ >= 0.02 &&
            imu_scan_wait_timeout_s_ <= 0.5 &&
            std::isfinite(imu_max_angular_velocity_radps_) &&
            imu_max_angular_velocity_radps_ > 0.0 &&
            imu_max_angular_velocity_radps_ <= 20.0 &&
            std::isfinite(imu_max_scan_rotation_rad_) &&
            imu_max_scan_rotation_rad_ > 0.0 &&
            imu_max_scan_rotation_rad_ <= 1.0;
        if (!basic_parameters_valid ||
            (use_imu_rotation_compensation_ && !imu_parameters_valid))
        {
            ROS_FATAL("LIDAR_FILTER_CONFIG_INVALID");
            ros::shutdown();
            return;
        }
        if (use_imu_rotation_compensation_ && !use_scan_midpoint_stamp_)
        {
            ROS_FATAL("IMU_DESKEW_CONFIG_INVALID midpoint_stamp_required=true");
            ros::shutdown();
            return;
        }

        if (use_imu_rotation_compensation_)
        {
            // 历史实测 /imu/data 约 200Hz，一秒缓冲约 200 条；400 的订阅队列
            // 可以吸收弱电脑短时调度抖动，不改变 ROS 单回调线程的确定性。
            imu_sub_ = nh_.subscribe(imu_topic_, 400,
                                     &LaserFilterNode::imuCallback, this);
            pending_scan_timer_ = nh_.createWallTimer(
                ros::WallDuration(0.01),
                &LaserFilterNode::pendingScanTimerCallback, this);
        }
        sub_ = nh_.subscribe(input_topic_, 1,
                             &LaserFilterNode::laserScanCallback, this);
        pub_ = nh_.advertise<sensor_msgs::LaserScan>(output_topic_, 1);

        ROS_INFO_STREAM(
            "LIDAR_FILTER_START input=" << input_topic_
            << " output=" << output_topic_
            << " midpoint_stamp=" << (use_scan_midpoint_stamp_ ? "true" : "false")
            << " imu_deskew="
            << (use_imu_rotation_compensation_ ? "true" : "false")
            << (use_imu_rotation_compensation_
                    ? " imu_topic=" + imu_topic_ + " imu_frame=" + expected_imu_frame_
                    : ""));
    }

private:
    struct ImuSample
    {
        ros::Time stamp;
        double yaw_rate_radps;
    };

    struct YawNode
    {
        double time_s;
        double yaw_rate_radps;
        double integrated_yaw_rad;
    };

    struct PendingScan
    {
        sensor_msgs::LaserScan::ConstPtr message;
        ros::WallTime received_wall_time;
        bool waited_for_imu;
    };

    void imuCallback(const sensor_msgs::Imu::ConstPtr &message)
    {
        if (message->header.stamp.isZero() ||
            !std::isfinite(message->angular_velocity.z))
        {
            ROS_WARN_THROTTLE(2.0, "IMU_DESKEW_IMU_REJECT reason=invalid_stamp_or_rate");
            return;
        }
        if (!expected_imu_frame_.empty() &&
            message->header.frame_id != expected_imu_frame_)
        {
            ROS_WARN_STREAM_THROTTLE(
                2.0, "IMU_DESKEW_IMU_REJECT reason=frame_mismatch actual="
                         << message->header.frame_id
                         << " expected=" << expected_imu_frame_);
            return;
        }

        const double yaw_rate_radps =
            imu_yaw_sign_ * static_cast<double>(message->angular_velocity.z);
        if (!std::isfinite(yaw_rate_radps) ||
            std::fabs(yaw_rate_radps) > imu_max_angular_velocity_radps_)
        {
            ROS_WARN_STREAM_THROTTLE(
                2.0, "IMU_DESKEW_IMU_REJECT reason=angular_rate_limit rate_radps="
                         << yaw_rate_radps);
            return;
        }

        if (!imu_buffer_.empty())
        {
            if (message->header.stamp == imu_buffer_.back().stamp)
            {
                imu_buffer_.back().yaw_rate_radps = yaw_rate_radps;
                return;
            }
            if (message->header.stamp < imu_buffer_.back().stamp)
            {
                const double backwards_s =
                    (imu_buffer_.back().stamp - message->header.stamp).toSec();
                if (std::isfinite(backwards_s) && backwards_s > 0.5)
                {
                    ROS_WARN("IMU_DESKEW_BUFFER_RESET reason=timestamp_rollback");
                    imu_buffer_.clear();
                }
                else
                {
                    ROS_WARN_THROTTLE(2.0, "IMU_DESKEW_IMU_REJECT reason=out_of_order");
                    return;
                }
            }
        }

        imu_buffer_.push_back(ImuSample{message->header.stamp, yaw_rate_radps});
        const ros::Time cutoff =
            message->header.stamp - ros::Duration(imu_buffer_duration_s_);
        // 始终保留 cutoff 前最后一条，便于插值扫描起点。
        while (imu_buffer_.size() > 2 && imu_buffer_[1].stamp < cutoff)
        {
            imu_buffer_.pop_front();
        }
        // scan 和 IMU 来自两个 TCPROS 队列。弱电脑忙时 scan 回调可能先于
        // 已经采到的末端 IMU 回调执行；在这里再次尝试，避免把调度顺序误判成断流。
        processPendingScans();
    }

    bool scanTiming(const sensor_msgs::LaserScan &scan,
                    double &beam_time_increment_s,
                    double &measurement_duration_s,
                    std::string &error) const
    {
        if (scan.ranges.size() < 2 || !std::isfinite(scan.angle_min) ||
            !std::isfinite(scan.angle_max) ||
            !std::isfinite(scan.angle_increment) ||
            !(scan.angle_increment > 0.0f))
        {
            error = "scan_metadata_invalid";
            return false;
        }

        const double configured_increment =
            static_cast<double>(scan.time_increment);
        if (std::isfinite(configured_increment) && configured_increment > 0.0)
        {
            beam_time_increment_s = configured_increment;
            measurement_duration_s =
                beam_time_increment_s * static_cast<double>(scan.ranges.size() - 1);
        }
        else if (std::isfinite(scan.scan_time) && scan.scan_time > 0.0f)
        {
            measurement_duration_s = static_cast<double>(scan.scan_time);
            beam_time_increment_s =
                measurement_duration_s /
                static_cast<double>(scan.ranges.size() - 1);
        }
        else
        {
            error = "scan_timing_missing";
            return false;
        }

        if (!std::isfinite(beam_time_increment_s) ||
            !std::isfinite(measurement_duration_s) ||
            beam_time_increment_s <= 0.0 || measurement_duration_s <= 0.0 ||
            measurement_duration_s > 0.5)
        {
            error = "scan_duration_out_of_range duration_s=" +
                    std::to_string(measurement_duration_s);
            return false;
        }
        error.clear();
        return true;
    }

    bool angularVelocityAt(const std::vector<ImuSample> &samples,
                           const ros::Time &stamp,
                           double &yaw_rate_radps,
                           std::string &error) const
    {
        if (samples.size() < 2)
        {
            error = "imu_buffer_too_short";
            return false;
        }
        if (stamp <= samples.front().stamp)
        {
            const double extrapolation_s =
                (samples.front().stamp - stamp).toSec();
            if (!std::isfinite(extrapolation_s) ||
                extrapolation_s > imu_max_extrapolation_s_)
            {
                error = "scan_before_imu_buffer extrapolation_s=" +
                        std::to_string(extrapolation_s);
                return false;
            }
            yaw_rate_radps = samples.front().yaw_rate_radps;
            return true;
        }
        if (stamp >= samples.back().stamp)
        {
            const double extrapolation_s =
                (stamp - samples.back().stamp).toSec();
            if (!std::isfinite(extrapolation_s) ||
                extrapolation_s > imu_max_extrapolation_s_)
            {
                error = "scan_after_imu_buffer extrapolation_s=" +
                        std::to_string(extrapolation_s);
                return false;
            }
            yaw_rate_radps = samples.back().yaw_rate_radps;
            return true;
        }

        const std::vector<ImuSample>::const_iterator upper =
            std::upper_bound(
                samples.begin(), samples.end(), stamp,
                [](const ros::Time &value, const ImuSample &sample)
                {
                    return value < sample.stamp;
                });
        if (upper == samples.begin() || upper == samples.end())
        {
            error = "imu_interpolation_interval_missing";
            return false;
        }
        const ImuSample &right = *upper;
        const ImuSample &left = *(upper - 1);
        const double interval_s = (right.stamp - left.stamp).toSec();
        if (!std::isfinite(interval_s) || interval_s <= 0.0 ||
            interval_s > imu_max_gap_s_)
        {
            error = "imu_interpolation_gap gap_s=" +
                    std::to_string(interval_s);
            return false;
        }
        const double ratio = (stamp - left.stamp).toSec() / interval_s;
        yaw_rate_radps = left.yaw_rate_radps +
                         ratio * (right.yaw_rate_radps - left.yaw_rate_radps);
        if (!std::isfinite(yaw_rate_radps))
        {
            error = "imu_interpolation_non_finite";
            return false;
        }
        return true;
    }

    bool buildYawTrajectory(const ros::Time &scan_start,
                            double measurement_duration_s,
                            std::vector<YawNode> &trajectory,
                            double &maximum_imu_gap_s,
                            std::string &error) const
    {
        if (scan_start.isZero() || imu_buffer_.size() < 2)
        {
            error = "scan_stamp_zero_or_imu_buffer_not_ready";
            return false;
        }

        const ros::Time scan_end =
            scan_start + ros::Duration(measurement_duration_s);
        const std::vector<ImuSample> samples(imu_buffer_.begin(),
                                             imu_buffer_.end());
        double start_rate = 0.0;
        double end_rate = 0.0;
        if (!angularVelocityAt(samples, scan_start, start_rate, error) ||
            !angularVelocityAt(samples, scan_end, end_rate, error))
        {
            return false;
        }

        maximum_imu_gap_s = 0.0;
        for (std::size_t index = 1; index < samples.size(); ++index)
        {
            if (samples[index].stamp <= scan_start ||
                samples[index - 1].stamp >= scan_end)
            {
                continue;
            }
            const double gap_s =
                (samples[index].stamp - samples[index - 1].stamp).toSec();
            if (!std::isfinite(gap_s) || gap_s <= 0.0 ||
                gap_s > imu_max_gap_s_)
            {
                error = "imu_gap_during_scan gap_s=" +
                        std::to_string(gap_s);
                return false;
            }
            maximum_imu_gap_s = std::max(maximum_imu_gap_s, gap_s);
        }

        trajectory.clear();
        trajectory.reserve(samples.size() + 2);
        trajectory.push_back(YawNode{0.0, start_rate, 0.0});
        for (std::size_t index = 0; index < samples.size(); ++index)
        {
            if (samples[index].stamp <= scan_start ||
                samples[index].stamp >= scan_end)
            {
                continue;
            }
            trajectory.push_back(YawNode{
                (samples[index].stamp - scan_start).toSec(),
                samples[index].yaw_rate_radps,
                0.0});
        }
        trajectory.push_back(
            YawNode{measurement_duration_s, end_rate, 0.0});

        double minimum_yaw = 0.0;
        double maximum_yaw = 0.0;
        for (std::size_t index = 1; index < trajectory.size(); ++index)
        {
            const double interval_s =
                trajectory[index].time_s - trajectory[index - 1].time_s;
            if (!std::isfinite(interval_s) || interval_s <= 0.0)
            {
                error = "imu_trajectory_time_not_increasing";
                return false;
            }
            trajectory[index].integrated_yaw_rad =
                trajectory[index - 1].integrated_yaw_rad +
                0.5 * (trajectory[index - 1].yaw_rate_radps +
                       trajectory[index].yaw_rate_radps) *
                    interval_s;
            minimum_yaw = std::min(
                minimum_yaw, trajectory[index].integrated_yaw_rad);
            maximum_yaw = std::max(
                maximum_yaw, trajectory[index].integrated_yaw_rad);
        }
        const double scan_rotation_span = maximum_yaw - minimum_yaw;
        if (!std::isfinite(scan_rotation_span) ||
            scan_rotation_span > imu_max_scan_rotation_rad_)
        {
            error = "scan_rotation_limit span_rad=" +
                    std::to_string(scan_rotation_span);
            return false;
        }
        error.clear();
        return true;
    }

    double integratedYawAt(const std::vector<YawNode> &trajectory,
                           double query_time_s) const
    {
        if (query_time_s <= trajectory.front().time_s)
        {
            return trajectory.front().integrated_yaw_rad;
        }
        if (query_time_s >= trajectory.back().time_s)
        {
            return trajectory.back().integrated_yaw_rad;
        }
        const std::vector<YawNode>::const_iterator upper =
            std::upper_bound(
                trajectory.begin(), trajectory.end(), query_time_s,
                [](double value, const YawNode &node)
                {
                    return value < node.time_s;
                });
        const YawNode &right = *upper;
        const YawNode &left = *(upper - 1);
        const double interval_s = right.time_s - left.time_s;
        const double local_time_s = query_time_s - left.time_s;
        const double angular_acceleration =
            (right.yaw_rate_radps - left.yaw_rate_radps) / interval_s;
        return left.integrated_yaw_rad +
               left.yaw_rate_radps * local_time_s +
               0.5 * angular_acceleration * local_time_s * local_time_s;
    }

    bool correctedOutputIndex(double corrected_angle_rad,
                              const sensor_msgs::LaserScan &scan,
                              std::size_t &output_index) const
    {
        const std::size_t beam_count = scan.ranges.size();
        const double angle_increment =
            static_cast<double>(scan.angle_increment);
        double floating_index =
            (corrected_angle_rad - static_cast<double>(scan.angle_min)) /
            angle_increment;
        const double two_pi = 2.0 * std::acos(-1.0);
        const double covered_span =
            angle_increment * static_cast<double>(beam_count - 1);
        const bool circular_scan =
            covered_span >= two_pi - std::max(0.05, 2.0 * angle_increment);
        if (circular_scan)
        {
            const double period_bins = static_cast<double>(beam_count);
            floating_index = std::fmod(floating_index, period_bins);
            if (floating_index < 0.0)
            {
                floating_index += period_bins;
            }
            long long rounded_index = std::llround(floating_index);
            rounded_index %= static_cast<long long>(beam_count);
            if (rounded_index < 0)
            {
                rounded_index += static_cast<long long>(beam_count);
            }
            output_index = static_cast<std::size_t>(rounded_index);
            return true;
        }

        if (floating_index < -0.5 ||
            floating_index > static_cast<double>(beam_count) - 0.5)
        {
            return false;
        }
        const long long rounded_index = std::llround(floating_index);
        if (rounded_index < 0 ||
            rounded_index >= static_cast<long long>(beam_count))
        {
            return false;
        }
        output_index = static_cast<std::size_t>(rounded_index);
        return true;
    }

    bool applyImuRotationCompensation(
        const sensor_msgs::LaserScan &raw_scan,
        double beam_time_increment_s,
        double measurement_duration_s,
        sensor_msgs::LaserScan &filtered_scan,
        std::string &error)
    {
        std::vector<YawNode> trajectory;
        double maximum_imu_gap_s = 0.0;
        if (!buildYawTrajectory(raw_scan.header.stamp,
                                measurement_duration_s,
                                trajectory, maximum_imu_gap_s, error))
        {
            return false;
        }

        const double reference_time_s = 0.5 * measurement_duration_s;
        const double reference_yaw_rad =
            integratedYawAt(trajectory, reference_time_s);
        const bool has_intensities =
            filtered_scan.intensities.size() == filtered_scan.ranges.size();
        const float invalid_range = std::numeric_limits<float>::quiet_NaN();
        std::vector<float> corrected_ranges(filtered_scan.ranges.size(),
                                            invalid_range);
        std::vector<float> corrected_intensities;
        if (has_intensities)
        {
            corrected_intensities.assign(filtered_scan.ranges.size(), 0.0f);
        }

        std::size_t input_points = 0;
        std::size_t output_points = 0;
        std::size_t rebinned_collisions = 0;
        double maximum_beam_correction_rad = 0.0;
        for (std::size_t index = 0; index < filtered_scan.ranges.size(); ++index)
        {
            const float range = filtered_scan.ranges[index];
            if (!std::isfinite(range))
            {
                continue;
            }
            ++input_points;
            const double beam_time_s =
                beam_time_increment_s * static_cast<double>(index);
            const double beam_yaw_rad =
                integratedYawAt(trajectory, beam_time_s);
            const double correction_rad =
                beam_yaw_rad - reference_yaw_rad;
            maximum_beam_correction_rad = std::max(
                maximum_beam_correction_rad, std::fabs(correction_rad));
            const double original_angle_rad =
                static_cast<double>(raw_scan.angle_min) +
                static_cast<double>(index) *
                    static_cast<double>(raw_scan.angle_increment);
            const double corrected_angle_rad =
                original_angle_rad + correction_rad;
            std::size_t target_index = 0;
            if (!correctedOutputIndex(corrected_angle_rad,
                                      raw_scan, target_index))
            {
                continue;
            }
            if (std::isfinite(corrected_ranges[target_index]))
            {
                ++rebinned_collisions;
            }
            if (!std::isfinite(corrected_ranges[target_index]) ||
                range < corrected_ranges[target_index])
            {
                if (!std::isfinite(corrected_ranges[target_index]))
                {
                    ++output_points;
                }
                corrected_ranges[target_index] = range;
                if (has_intensities)
                {
                    corrected_intensities[target_index] =
                        filtered_scan.intensities[index];
                }
            }
        }

        if (input_points == 0 || output_points == 0 ||
            !std::isfinite(maximum_beam_correction_rad) ||
            maximum_beam_correction_rad > imu_max_scan_rotation_rad_)
        {
            error = "imu_rebin_invalid_points_or_correction";
            return false;
        }

        filtered_scan.ranges.swap(corrected_ranges);
        if (has_intensities)
        {
            filtered_scan.intensities.swap(corrected_intensities);
        }
        else
        {
            filtered_scan.intensities.clear();
        }
        filtered_scan.header.stamp =
            raw_scan.header.stamp + ros::Duration(reference_time_s);
        // 输出已经是同一中点时刻下的快照；原始逐束时间仍完整保留在 /scan。
        filtered_scan.time_increment = 0.0f;

        ++published_compensated_scans_;
        // 50～80ms 是本车弱 CPU 已实测的偶发调度空洞：允许线性插值，
        // 但用结构化告警保留证据；超过 80ms 仍在前面直接丢帧。
        if (maximum_imu_gap_s > 0.05)
        {
            ROS_WARN_STREAM_THROTTLE(
                5.0, "IMU_DESKEW_DEGRADED max_gap_s=" << maximum_imu_gap_s
                         << " accepted_limit_s=" << imu_max_gap_s_);
        }
        ROS_INFO_STREAM_THROTTLE(
            5.0, "IMU_DESKEW_OK scan_rotation_deg="
                     << trajectory.back().integrated_yaw_rad * 57.29577951308232
                     << " max_beam_correction_deg="
                     << maximum_beam_correction_rad * 57.29577951308232
                     << " max_imu_gap_s=" << maximum_imu_gap_s
                     << " points=" << input_points << "->" << output_points
                     << " rebin_collisions=" << rebinned_collisions
                     << " published=" << published_compensated_scans_
                     << " delayed=" << delayed_scans_for_imu_
                     << " dropped=" << dropped_scans_for_imu_);
        error.clear();
        return true;
    }

    void laserScanCallback(const sensor_msgs::LaserScan::ConstPtr &message)
    {
        if (!use_imu_rotation_compensation_)
        {
            processLaserScan(message);
            return;
        }

        // 最多保留约 0.8 秒扫描。正常情况下只会排队 0～2 帧；达到上限说明
        // IMU 已经实质断流，必须丢最旧帧而不是让导航消费越来越陈旧的数据。
        const std::size_t maximum_pending_scans = 8;
        if (pending_scans_.size() >= maximum_pending_scans)
        {
            pending_scans_.pop_front();
            ++dropped_scans_for_imu_;
            ROS_WARN_STREAM_THROTTLE(
                2.0, "IMU_DESKEW_DROP reason=pending_queue_overflow dropped="
                         << dropped_scans_for_imu_);
        }
        pending_scans_.push_back(
            PendingScan{message, ros::WallTime::now(), false});
        processPendingScans();
    }

    void pendingScanTimerCallback(const ros::WallTimerEvent &)
    {
        processPendingScans();
    }

    void processPendingScans()
    {
        while (!pending_scans_.empty())
        {
            PendingScan &pending = pending_scans_.front();
            double beam_time_increment_s = 0.0;
            double measurement_duration_s = 0.0;
            std::string timing_error;
            if (!scanTiming(*pending.message, beam_time_increment_s,
                            measurement_duration_s, timing_error))
            {
                ++dropped_scans_for_imu_;
                ROS_WARN_STREAM_THROTTLE(
                    2.0, "IMU_DESKEW_DROP reason=" << timing_error
                                                     << " dropped="
                                                     << dropped_scans_for_imu_);
                pending_scans_.pop_front();
                continue;
            }

            const ros::Time scan_end =
                pending.message->header.stamp +
                ros::Duration(measurement_duration_s);
            const bool imu_covers_scan_end =
                !imu_buffer_.empty() && imu_buffer_.back().stamp >= scan_end;
            const double waited_s =
                (ros::WallTime::now() - pending.received_wall_time).toSec();
            if (!imu_covers_scan_end &&
                std::isfinite(waited_s) &&
                waited_s < imu_scan_wait_timeout_s_)
            {
                if (!pending.waited_for_imu)
                {
                    pending.waited_for_imu = true;
                    ++delayed_scans_for_imu_;
                }
                return;
            }

            // 先移出队列再处理，避免任何错误分支把同一帧重复发布或重复计数。
            const sensor_msgs::LaserScan::ConstPtr ready_message = pending.message;
            pending_scans_.pop_front();
            processLaserScan(ready_message);
        }
    }

    void processLaserScan(const sensor_msgs::LaserScan::ConstPtr &message)
    {
        sensor_msgs::LaserScan filtered_scan = *message;
        const double scan_min =
            std::isfinite(message->range_min) && message->range_min >= 0.0f
                ? static_cast<double>(message->range_min)
                : min_range_m_;
        const double scan_max =
            std::isfinite(message->range_max) && message->range_max > scan_min
                ? static_cast<double>(message->range_max)
                : max_range_m_;
        const double effective_min = std::max(min_range_m_, scan_min);
        const double effective_max = std::min(max_range_m_, scan_max);
        if (effective_max <= effective_min)
        {
            ROS_WARN_THROTTLE(2.0, "LIDAR_FILTER_DROP reason=range_metadata_invalid");
            return;
        }

        // 第一步：过滤范围外的点。
        for (std::size_t index = 0; index < filtered_scan.ranges.size(); ++index)
        {
            const float range = filtered_scan.ranges[index];
            if (!std::isfinite(range) || range < effective_min ||
                range > effective_max)
            {
                filtered_scan.ranges[index] =
                    std::numeric_limits<float>::quiet_NaN();
            }
        }

        // 第二步必须从只读副本判断。若一边判断一边改原数组，前面被删除的
        // 点会改变后续点的邻域，导致同一片连续回波被顺序依赖地连锁删除。
        const std::vector<float> range_checked = filtered_scan.ranges;
        for (std::size_t index = 0; index < filtered_scan.ranges.size(); ++index)
        {
            if (!std::isfinite(range_checked[index]))
            {
                continue;
            }
            bool has_neighbor = false;
            if (index > 0 && std::isfinite(range_checked[index - 1]) &&
                std::fabs(range_checked[index] - range_checked[index - 1]) <=
                    isolation_threshold_m_)
            {
                has_neighbor = true;
            }
            if (index + 1 < range_checked.size() &&
                std::isfinite(range_checked[index + 1]) &&
                std::fabs(range_checked[index] - range_checked[index + 1]) <=
                    isolation_threshold_m_)
            {
                has_neighbor = true;
            }
            if (!has_neighbor)
            {
                filtered_scan.ranges[index] =
                    std::numeric_limits<float>::quiet_NaN();
            }
        }

        double beam_time_increment_s = 0.0;
        double measurement_duration_s = 0.0;
        std::string timing_error;
        const bool timing_valid =
            scanTiming(*message, beam_time_increment_s,
                       measurement_duration_s, timing_error);

        // 第三步：只补偿绕 z 轴的旋转，不假装已经补偿底盘平移。每束点先用
        // IMU 角速度积分到自己的采样时刻，再转回扫描中点坐标并重采样到
        // LaserScan 固定角度栅格。IMU 覆盖不足时拒绝发布本帧，避免静默回退
        // 到已知会在快速转弯中拉偏 AMCL 的未补偿点云。
        if (use_imu_rotation_compensation_)
        {
            std::string compensation_error;
            if (!timing_valid ||
                !applyImuRotationCompensation(
                    *message, beam_time_increment_s,
                    measurement_duration_s, filtered_scan,
                    compensation_error))
            {
                ++dropped_scans_for_imu_;
                ROS_WARN_STREAM_THROTTLE(
                    2.0, "IMU_DESKEW_DROP reason="
                             << (timing_valid ? compensation_error : timing_error)
                             << " dropped=" << dropped_scans_for_imu_);
                return;
            }
        }
        else if (use_scan_midpoint_stamp_)
        {
            if (timing_valid && !filtered_scan.header.stamp.isZero())
            {
                filtered_scan.header.stamp +=
                    ros::Duration(0.5 * measurement_duration_s);
            }
            else
            {
                ROS_WARN_STREAM_THROTTLE(
                    2.0, "LIDAR_MIDPOINT_STAMP_SKIP reason=" << timing_error);
            }
        }

        pub_.publish(filtered_scan);
    }

    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Subscriber imu_sub_;
    ros::Publisher pub_;
    ros::WallTimer pending_scan_timer_;
    std::deque<ImuSample> imu_buffer_;
    std::deque<PendingScan> pending_scans_;

    std::string input_topic_;
    std::string output_topic_;
    std::string imu_topic_;
    std::string expected_imu_frame_;
    double min_range_m_;
    double max_range_m_;
    double isolation_threshold_m_;
    bool use_scan_midpoint_stamp_;
    bool use_imu_rotation_compensation_;
    double imu_yaw_sign_;
    double imu_buffer_duration_s_;
    double imu_max_gap_s_;
    double imu_max_extrapolation_s_;
    double imu_scan_wait_timeout_s_;
    double imu_max_angular_velocity_radps_;
    double imu_max_scan_rotation_rad_;
    std::size_t dropped_scans_for_imu_ = 0;
    std::size_t published_compensated_scans_ = 0;
    std::size_t delayed_scans_for_imu_ = 0;
};

int main(int argc, char **argv)
{
    // C/C++ 进程默认仍是 "C" locale；仅设置环境变量并不会自动调用
    // setlocale。必须在 ros::init/log4cxx 初始化前继承 C.UTF-8，中文源码日志
    // 才不会在 rosout 中按 ASCII 转码成问号。
    std::setlocale(LC_ALL, "");
    ros::init(argc, argv, "laser_filter");
    LaserFilterNode node;
    ros::spin();
    return 0;
}
