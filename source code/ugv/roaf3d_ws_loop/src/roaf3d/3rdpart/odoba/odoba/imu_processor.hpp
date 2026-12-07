#pragma once
#include "odoba/ikf.hpp"
#include "odoba/types.hpp"

namespace odoba {
struct pose_6d {
  int64_t dt;
  std::array<double, 3> acc;
  std::array<double, 3> gyr;
  std::array<double, 3> vel;
  std::array<double, 3> pos;
  std::array<double, 9> rot;
};

class imu_processor {
public:
  using ptr = std::shared_ptr<imu_processor>;
  using const_ptr = std::shared_ptr<const imu_processor>;
  imu_processor();
  virtual ~imu_processor();
  virtual void load_param(const imu_processor_cfg &cfg);
  void process(odoba::measure_group &mg, ikf_t &kf,
               odoba::cloud_t::Ptr cldp_undistort);
  debug_info_imu_processor &get_debug_info(){ return dbg_info_; }

private:
  void reset();
  bool try_init(const odoba::measure_group &mg, ikf_t &kf);
  void update_mean_and_cov(const odoba::measure_group &mg);
  void init_state_X(ikf_t &kf);
  void init_cov_P(ikf_t &kf);
  pose_6d new_pose(int64_t dt, const state_ikfom &imu_state);
  void predict_imu_poses(odoba::measure_group &mg, ikf_t &kf);
  void undistort_cld(const odoba::measure_group &mg, ikf_t &kf,
                     odoba::cloud_t::Ptr cldp_out);

  // external parameters
private:
  Eigen::Vector3d cov_gyr_scale_;
  Eigen::Vector3d cov_acc_scale_;
  Eigen::Vector3d cov_bias_gyr_;
  Eigen::Vector3d cov_bias_acc_;
  Eigen::Vector3d T_lidar_wrt_imu_;
  Eigen::Matrix3d R_lidar_wrt_imu_;

private:
  bool is_first_frame_;
  bool is_need_init_;
  bool is_grav_static_;
  int msg_num_used_to_init_;
  Eigen::Vector3d mean_acc_;
  Eigen::Vector3d mean_gyr_;
  Eigen::Vector3d cov_acc_;
  Eigen::Vector3d cov_gyr_;
  Eigen::Matrix<double, 12, 12> cov_noise_;
  Eigen::Vector3d prv_acc_;
  Eigen::Vector3d prv_gyr_;
  std::vector<pose_6d> poses_;
  odoba::imu_msg::const_ptr prv_frame_last_imu_msg_;
  int64_t prv_frame_cld_stop_time_;
  input_ikfom in_state_;
  Eigen::Vector3d cur_frame_acc_;
  Eigen::Vector3d cur_frame_gyr_;
  debug_info_imu_processor dbg_info_;
};
}; // namespace odoba