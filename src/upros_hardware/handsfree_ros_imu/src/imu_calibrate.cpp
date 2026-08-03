#include "handsfree_ros_imu/imu_calibrate.h"
#include "tf/tf.h"
#include <algorithm>
#include <cmath>

ROSIMU::ROSIMU(ros::NodeHandle nh, ros::NodeHandle pnh):
  //  Members default values
  nh_(nh),
  pnh_(pnh),
  perform_calibration_(false),
  is_calibrated_(false),
  taken_samples_(0),
  yaw_sin_sum_(0.0),
  yaw_cos_sum_(0.0)
{
  raw_sub_ = nh_.subscribe("/ros/imu", 5, &ROSIMU::rawCallback, this);
  imu_cal_srv_ = nh_.advertiseService("imu/calibrate_imu", &ROSIMU::calibrateCallback, this);

  //if not calibrate , calibrate it
  const bool calibration_loaded =
      pnh_.getParam("imu/accelerometer_bias", acceleration_bias_) &&
      pnh_.getParam("imu/gyroscope_bias", gyroscope_bias_) &&
      pnh_.getParam("imu/yaw_bias", yaw_bias_);
  const bool calibration_valid = calibration_loaded &&
      acceleration_bias_.count("x") && acceleration_bias_.count("y") &&
      gyroscope_bias_.count("x") && gyroscope_bias_.count("y") &&
      gyroscope_bias_.count("z") && yaw_bias_.count("yaw") &&
      std::isfinite(acceleration_bias_["x"]) &&
      std::isfinite(acceleration_bias_["y"]) &&
      std::isfinite(gyroscope_bias_["x"]) &&
      std::isfinite(gyroscope_bias_["y"]) &&
      std::isfinite(gyroscope_bias_["z"]) &&
      std::isfinite(yaw_bias_["yaw"]);
  if (!calibration_valid)
  {
    // 当前启动链会自动完成一次静止校准；没有预载参数属于正常首次启动状态。
    ROS_INFO("No valid preloaded IMU calibration; starting stationary startup calibration.");
    acceleration_bias_.clear();
    gyroscope_bias_.clear();
    yaw_bias_.clear();
    is_calibrated_ = false;
    perform_calibration_ = true;
  }
  else
  {
    ROS_INFO("IMU calibration found.");
    is_calibrated_ = true;
  }

  //sample 100 data for calibrate
  pnh_.param<int>("imu/calibration_samples", calibration_samples_, 100);
  if (calibration_samples_ <= 0)
  {
    ROS_WARN("Invalid imu/calibration_samples; using 100.");
    calibration_samples_ = 100;
  }

  imu_pub_ = nh_.advertise<sensor_msgs::Imu>("/imu/data", 1000);

  pnh_.param<double>("imu/linear_acc_stdev", linear_acc_stdev_, 0.0);
  ROSIMU::fillRowMajor(linear_acc_covar_, linear_acc_stdev_);
  pnh_.param<double>("imu/angular_vel_stdev", angular_vel_stdev_, 0.0);
  ROSIMU::fillRowMajor(angular_vel_covar_, angular_vel_stdev_);
  pnh_.param<double>("imu/orientation_stdev", magnetic_field_stdev_, 0.0);
  ROSIMU::fillRowMajor(orientation_covar_, magnetic_field_stdev_);

  ROS_INFO("Starting Raw Imu Bridge.");
}


void ROSIMU::rawCallback(const sensor_msgs::Imu::ConstPtr& raw_msg)
{
  const geometry_msgs::Quaternion& orientation = raw_msg->orientation;
  const double orientation_norm = std::sqrt(
      orientation.x * orientation.x + orientation.y * orientation.y +
      orientation.z * orientation.z + orientation.w * orientation.w);
  if (!std::isfinite(raw_msg->linear_acceleration.x) ||
      !std::isfinite(raw_msg->linear_acceleration.y) ||
      !std::isfinite(raw_msg->linear_acceleration.z) ||
      !std::isfinite(raw_msg->angular_velocity.x) ||
      !std::isfinite(raw_msg->angular_velocity.y) ||
      !std::isfinite(raw_msg->angular_velocity.z) ||
      !std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w) ||
      !std::isfinite(orientation_norm) || orientation_norm < 1e-6)
  {
    ROS_WARN_THROTTLE(2.0, "Ignoring non-finite raw IMU sample");
    return;
  }

  if (perform_calibration_ || !is_calibrated_)
  {
    ROS_INFO_ONCE("Calibrating accelerometer and gyroscope; keep the robot stationary and level.");

    //记录前100组数据，累加误差
    if (taken_samples_ < calibration_samples_)
    {
      //calc acc
      acceleration_bias_["x"] += raw_msg->linear_acceleration.x;
      acceleration_bias_["y"] += raw_msg->linear_acceleration.y;
      acceleration_bias_["z"] += raw_msg->linear_acceleration.z;
      
      //calc gyro
      gyroscope_bias_["x"] += raw_msg->angular_velocity.x;
      gyroscope_bias_["y"] += raw_msg->angular_velocity.y;
      gyroscope_bias_["z"] += raw_msg->angular_velocity.z;
      
      //calc yaw
      double roll,pitch,yaw;
      tf::Quaternion quat;
      tf::quaternionMsgToTF(raw_msg->orientation,quat);
      tf::Matrix3x3(quat).getRPY(roll,pitch,yaw);//transform
      // Average an angle on the unit circle. A numeric mean fails when
      // stationary samples straddle -pi and +pi.
      yaw_sin_sum_ += std::sin(yaw);
      yaw_cos_sum_ += std::cos(yaw);

      taken_samples_++;
    }
    //记录满足100个数了，求平均值作为零漂
    else
    {
      acceleration_bias_["x"] /= calibration_samples_;
      acceleration_bias_["y"] /= calibration_samples_;
      acceleration_bias_["z"] = acceleration_bias_["z"] / calibration_samples_;

      gyroscope_bias_["x"] /= calibration_samples_;
      gyroscope_bias_["y"] /= calibration_samples_;
      gyroscope_bias_["z"] /= calibration_samples_;

      yaw_bias_["yaw"] = std::atan2(yaw_sin_sum_, yaw_cos_sum_);

      ROS_INFO("Calibrating accelerometer and gyroscope complete.");
      ROS_INFO("Yaw_bias: %f ", yaw_bias_["yaw"]);

      pnh_.setParam("imu/accelerometer_bias", acceleration_bias_);
      pnh_.setParam("imu/gyroscope_bias", gyroscope_bias_);
      pnh_.setParam("imu/yaw_bias", yaw_bias_);

      is_calibrated_ = true;
      perform_calibration_ = false;
      taken_samples_ = 0;
      yaw_sin_sum_ = 0.0;
      yaw_cos_sum_ = 0.0;
    }
  }
  //再后续的数据上，减去零漂
  else
  {
      sensor_msgs::ImuPtr imu_msg = boost::make_shared<sensor_msgs::Imu>();
      imu_msg->header = raw_msg->header;
      // Apply the gyroscope zero bias collected above. Publishing the raw
      // values here made a stationary robot appear to rotate and destabilised
      // mapping most visibly during in-place turns.
      imu_msg->angular_velocity.x = raw_msg->angular_velocity.x - gyroscope_bias_["x"];
      imu_msg->angular_velocity.y = raw_msg->angular_velocity.y - gyroscope_bias_["y"];
      imu_msg->angular_velocity.z = raw_msg->angular_velocity.z - gyroscope_bias_["z"];
      imu_msg->angular_velocity_covariance = angular_vel_covar_;

      imu_msg->linear_acceleration.x = raw_msg->linear_acceleration.x - acceleration_bias_["x"];
      imu_msg->linear_acceleration.y = raw_msg->linear_acceleration.y - acceleration_bias_["y"];
      imu_msg->linear_acceleration.z = raw_msg->linear_acceleration.z;
      imu_msg->linear_acceleration_covariance = linear_acc_covar_;

      //calc yaw
      double roll,pitch,yaw;
      tf::Quaternion quat;
      tf::quaternionMsgToTF(raw_msg->orientation,quat);
      tf::Matrix3x3(quat).getRPY(roll,pitch,yaw);
      geometry_msgs::Quaternion yaw_quat;
      yaw_quat =tf::createQuaternionMsgFromYaw(yaw - yaw_bias_["yaw"]);
      imu_msg->orientation.x = 0.0;
      imu_msg->orientation.y = 0.0;
      imu_msg->orientation.z = yaw_quat.z;
      imu_msg->orientation.w = yaw_quat.w;
      imu_msg->orientation_covariance = orientation_covar_;
      
      //publish imu data
      imu_pub_.publish(imu_msg);
  }
}

//收到服务，重新校准
bool ROSIMU::calibrateCallback(std_srvs::Empty::Request& request, std_srvs::Empty::Response& response)
{
  ROS_WARN("Calibrating accelerometer and gyroscope, make sure robot is stationary and level.");
  acceleration_bias_.clear();
  gyroscope_bias_.clear();
  yaw_bias_.clear();
  taken_samples_ = 0;
  yaw_sin_sum_ = 0.0;
  yaw_cos_sum_ = 0.0;
  is_calibrated_ = false;
  perform_calibration_ = true;
  return true;
}

void ROSIMU::fillRowMajor(boost::array<double, 9> & covar, double stdev)
{
  std::fill(covar.begin(), covar.end(), 0.0);
  covar[0] = pow(stdev, 2);  // X(roll)
  covar[4] = pow(stdev, 2);  // Y(pitch)
  covar[8] = pow(stdev, 2);  // Z(yaw)
}
