#pragma once
#include <cmath>
#include <math.h>
#include <csignal>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <common_lib.h>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <deque>
#include <mutex>
#include <thread>
#include <fstream>
#include <csignal>
#include <so3_math.h>
#include <condition_variable>
#include <pcl/common/transforms.h>
//#include <eigen_conversions/eigen_msg.h>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/vector3.hpp>
/// *************Preconfiguration

#define MAX_INI_COUNT (300)

/// *************IMU Process and undistortion
void computeEulerAngles(const Vector3d& vec1, const Vector3d& vec2, double& roll, double& pitch, double& yaw) {
  // Normalize vectors
  Vector3d v1 = vec1.normalized();
  Vector3d v2 = vec2.normalized();

  // Calculate the rotation axis and angle between two vectors
  Vector3d rotationAxis = v1.cross(v2);
  double rotationAngle = acos(v1.dot(v2));

  // Convert to quaternion
  Quaterniond q(rotationAngle, rotationAxis.x(), rotationAxis.y(), rotationAxis.z());

  // Convert quaternion to euler angles (in radians)
  double sqw = q.w()*q.w();
  double sqx = q.x()*q.x();
  double sqy = q.y()*q.y();
  double sqz = q.z()*q.z();
  yaw = atan2(2.0 * (q.x()*q.y() + q.z()*q.w()), sqx - sqy - sqz + sqw);
  pitch = asin(-2.0 * (q.x()*q.z() - q.y()*q.w()));
  roll = atan2(2.0 * (q.y()*q.z() + q.x()*q.w()), -sqx - sqy + sqz + sqw);

  // Convert from radians to degrees if necessary
  roll *= 180.0 / M_PI;
  pitch *= 180.0 / M_PI;
  yaw *= 180.0 / M_PI;
}


class ImuProcess
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();
  
  void Reset();
  void Reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void Process(const MeasureGroup &meas, PointCloudXYZI::Ptr pcl_un_);
  void Set_init(Eigen::Vector3d &tmp_gravity, Eigen::Matrix3d &rot);

  ofstream fout_imu;
  //MD(12, 12) state_cov = MD(12, 12)::Identity();
  int    lidar_type;
  bool   imu_en;
  V3D mean_acc, gravity_;
  bool   imu_need_init_ = true;
  //bool   after_imu_init_ = false;
  bool   b_first_frame_ = true;
  bool   gravity_align_ = false;
  // double time_last_scan = 0.0;
  // V3D cov_gyr_scale = V3D(0.0001, 0.0001, 0.0001);
  // V3D cov_vel_scale = V3D(0.0001, 0.0001, 0.0001);

 private:
  void IMU_init(const MeasureGroup &meas, int &N);

  V3D mean_gyr;
  int    init_iter_num = 1;
  rclcpp::Logger logger;
};

//成员函数
ImuProcess::ImuProcess()
    : b_first_frame_(true), imu_need_init_(true), gravity_align_(false), logger(rclcpp::get_logger("ImuProcess"))
{
  imu_en = true;
  init_iter_num = 1;
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  fout_imu.open(std::string(ROOT_DIR) + "Log/imu_data.txt", std::ios::out | std::ios::trunc);
  if (!fout_imu.is_open())
  {
    RCLCPP_ERROR(logger, "Failed to open imu_data.txt for writing!");
  }
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset() 
{
  RCLCPP_WARN(logger, "Reset ImuProcess");
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  imu_need_init_    = true;
  init_iter_num     = 1;
}

void ImuProcess::IMU_init(const MeasureGroup &meas, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  RCLCPP_INFO(logger, "IMU Initializing: %.1f %%", double(N) / MAX_INI_COUNT * 100);
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    // 写入初始 IMU 数据到文本
    // fout_imu << "IMU Initializing - First Frame\n";
    // fout_imu << "Linear Acceleration: " << imu_acc.x << ", " << imu_acc.y << ", " << imu_acc.z << "\n";
    // fout_imu << "Avg Linear Acceleration: " << mean_acc[0] << ", " << mean_acc[1] << ", " << mean_acc[2] << "\n";
    // fout_imu << "Angular Velocity: " << gyr_acc.x << ", " << gyr_acc.y << ", " << gyr_acc.z << "\n";
    // fout_imu << "Avg Angular Velocity: " << mean_gyr[0] << ", " << mean_gyr[1] << ", " << mean_gyr[2] << "\n";
    // cout << "Linear Acceleration: " << imu_acc.x << ", " << imu_acc.y << ", " << imu_acc.z << endl;
    // fout_imu << "Angular Velocity: " << gyr_acc.x << ", " << gyr_acc.y << ", " << gyr_acc.z << "\n";
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc      += (cur_acc - mean_acc) / N;
    mean_gyr      += (cur_gyr - mean_gyr) / N;

    // 写入每次 IMU 数据到文本
    V3D grav(0.0, 0.0, -1.0);
    V3D acc_meas;
    acc_meas << imu_acc.x, imu_acc.y, imu_acc.z;
    double yaw,pitch,roll;
    computeEulerAngles(acc_meas, grav, roll, pitch, yaw);
    fout_imu << init_iter_num << " Yaw: " << yaw << " Pitch: " << pitch  << " Roll: " << roll << " \n";
    // fout_imu << "IMU Measurement #" << N << "\n";
    // fout_imu << "Linear Acceleration: " << imu_acc.x << ", " << imu_acc.y << ", " << imu_acc.z << "\n";
    // cout << "Linear Acceleration: " << imu_acc.x << ", " << imu_acc.y << ", " << imu_acc.z << endl;
    // fout_imu << "Angular Velocity: " << gyr_acc.x << ", " << gyr_acc.y << ", " << gyr_acc.z << "\n";

    N ++;
  }
}

void ImuProcess::Process(const MeasureGroup &meas, PointCloudXYZI::Ptr cur_pcl_un_)
{  
  if (imu_en)
  {
    if(meas.imu.empty())  return;

    if (imu_need_init_)
    {
      /// The very first lidar frame
      IMU_init(meas, init_iter_num);

      imu_need_init_ = true;

      if (init_iter_num > MAX_INI_COUNT)
      {
        RCLCPP_INFO(logger, "IMU Initializing: %.1f %%", 100.0);
        imu_need_init_ = false;
        *cur_pcl_un_ = *(meas.lidar);
      }
      return;
    }
    V3D grav(0.0, 0.0, -1.0);
    double yaw,pitch,roll;
    computeEulerAngles(mean_acc, grav, roll, pitch, yaw);
    fout_imu << "mean acc" << " Yaw: " << yaw << " Pitch: " << pitch  << " Roll: " << roll << " \n";
    fout_imu.close();
    if (!gravity_align_) gravity_align_ = true;
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
  else
  {
    if (!b_first_frame_) 
    {
      if (!gravity_align_) 
      gravity_align_ = true;
    }
    else
    {
      b_first_frame_ = false;
      return;
    }
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
}

void ImuProcess::Set_init(Eigen::Vector3d &tmp_gravity, Eigen::Matrix3d &rot)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  // V3D tmp_gravity = - mean_acc / mean_acc.norm() * G_m_s2; // state_gravity;
  M3D hat_grav;
  hat_grav << 0.0, gravity_(2), -gravity_(1),
              -gravity_(2), 0.0, gravity_(0),
              gravity_(1), -gravity_(0), 0.0;
  double align_norm = (hat_grav * tmp_gravity).norm() / tmp_gravity.norm() / gravity_.norm();
  double align_cos = gravity_.transpose() * tmp_gravity;
  align_cos = align_cos / gravity_.norm() / tmp_gravity.norm();
  if (align_norm < 1e-6)
  {
    if (align_cos > 1e-6)
    {
      rot = Eye3d;
    }
    else
    {
      rot = -Eye3d;
    }
  }
  else
  {
    V3D align_angle = hat_grav * tmp_gravity / (hat_grav * tmp_gravity).norm() * acos(align_cos); 
    rot = Exp(align_angle(0), align_angle(1), align_angle(2));
  }
}
