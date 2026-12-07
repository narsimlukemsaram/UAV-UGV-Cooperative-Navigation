#include "odoba/imu_processor.hpp"
#include "odoba/so3.hpp"
#include "odoba/utils.hpp"
#include "odoba/tiktok.hpp"

using namespace odoba;

constexpr int MAX_INIT_NUM{10};
constexpr double G{9.81};
static auto lgr = logger::get_instance();

imu_processor::imu_processor()
    : cov_noise_(process_noise_cov()),
      cov_acc_(0.1, 0.1, 0.1), cov_gyr_(0.1, 0.1, 0.1), mean_acc_(0, 0, -1.0),
      mean_gyr_(0, 0, 0), cov_bias_acc_(0.0001, 0.0001, 0.0001),
      cov_bias_gyr_(0.0001, 0.0001, 0.0001), prv_acc_(0, 0, 0),
      prv_gyr_(0, 0, 0), is_first_frame_(true), is_need_init_(true),
      msg_num_used_to_init_(1), prv_frame_cld_stop_time_(0) {}

imu_processor::~imu_processor() {}

void imu_processor::reset() {
  cov_acc_ << 0.1, 0.1, 0.1;
  cov_gyr_ << 0.1, 0.1, 0.1;
  mean_acc_ << 0, 0, -1.0;
  mean_gyr_ << 0, 0, 0;
  cov_bias_acc_ << 0.0001, 0.0001, 0.0001;
  cov_bias_gyr_ << 0.0001, 0.0001, 0.0001;
  prv_acc_ << 0, 0, 0;
  prv_gyr_ << 0, 0, 0;
  is_first_frame_ = true;
  is_need_init_ = true;
  msg_num_used_to_init_ = 1;
}

void imu_processor::load_param(const imu_processor_cfg &cfg) {
  auto acc_cov = cfg.acc_cov;
  auto gyr_cov = cfg.gyr_cov;
  auto b_acc_cov = cfg.b_acc_cov;
  auto b_gyr_cov = cfg.b_gyr_cov;
  const auto &T = cfg.extrinsic_T;
  const auto &R = cfg.extrinsic_R;
  is_grav_static_ = cfg.static_grav;
  T_lidar_wrt_imu_ << T[0], T[1], T[2];
  R_lidar_wrt_imu_ << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8];
  cov_gyr_scale_ << gyr_cov, gyr_cov, gyr_cov;
  cov_acc_scale_ << acc_cov, acc_cov, acc_cov;
  cov_bias_gyr_ << b_gyr_cov, b_gyr_cov, b_gyr_cov;
  cov_bias_acc_ << b_acc_cov, b_acc_cov, b_acc_cov;
  cov_noise_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
  cov_noise_.block<3, 3>(3, 3).diagonal() = cov_acc_;
  cov_noise_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
  cov_noise_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;
}

bool imu_processor::try_init(const measure_group &mg, ikf_t &kf) {
  if (is_first_frame_) {
    reset();
    msg_num_used_to_init_ = 1;
    mean_acc_ = mg.imu.front()->acc;
    mean_gyr_ = mg.imu.front()->gyr;
    is_first_frame_ = false;
  }
  update_mean_and_cov(mg);
  init_state_X(kf);
  init_cov_P(kf);
  prv_frame_last_imu_msg_ = mg.imu.back();
  if (msg_num_used_to_init_ < MAX_INIT_NUM) {
    return false;
  }
  cov_acc_ = cov_acc_scale_;
  cov_gyr_ = cov_gyr_scale_;
  lgr->logger_info("IMU Prcessor Initial Done");
  return true;
}

void imu_processor::update_mean_and_cov(const measure_group &mg) {
  std::for_each(
      mg.imu.begin(), mg.imu.end(), [&, this](imu_msg::const_ptr msg) {
        mean_acc_ += (msg->acc - mean_acc_) / msg_num_used_to_init_;
        mean_gyr_ += (msg->gyr - mean_gyr_) / msg_num_used_to_init_;
        cov_acc_ =
            cov_acc_ * (msg_num_used_to_init_ - 1) / msg_num_used_to_init_ +
            (msg->acc - mean_acc_).cwiseProduct(msg->acc - mean_acc_) *
                (msg_num_used_to_init_ - 1) /
                (msg_num_used_to_init_ * msg_num_used_to_init_);
        cov_gyr_ =
            cov_gyr_ * (msg_num_used_to_init_ - 1) / msg_num_used_to_init_ +
            (msg->gyr - mean_gyr_).cwiseProduct(msg->gyr - mean_gyr_) *
                (msg_num_used_to_init_ - 1) /
                (msg_num_used_to_init_ * msg_num_used_to_init_);
        msg_num_used_to_init_++;
      });
  return;
}

void imu_processor::init_state_X(ikf_t &kf) {
  auto init_state = kf.get_x();

  if (is_grav_static_) {
    auto static_grav = -Eigen::Vector3d::UnitZ() * G;
    auto v1 = (-mean_acc_).normalized();
    auto v2 = static_grav.normalized();
    auto axis = v1.cross(v2).normalized();
    auto angle = std::acos(v1.dot(v2));
    init_state.grav = S2(static_grav);
    init_state.rot = SO3(Eigen::AngleAxisd(angle, axis));
  } else {
    init_state.grav = S2(-mean_acc_ / mean_acc_.norm() * G);
  }

  init_state.bg = mean_gyr_;
  init_state.offset_T_L_I = T_lidar_wrt_imu_;
  init_state.offset_R_L_I = R_lidar_wrt_imu_;
  kf.change_x(init_state);
}

void imu_processor::init_cov_P(ikf_t &kf) {
  auto init_P = kf.get_P();
  init_P.setIdentity();
  init_P(6, 6) = init_P(7, 7) = init_P(8, 8) = 0.00001;
  init_P(9, 9) = init_P(10, 10) = init_P(11, 11) = 0.00001;
  init_P(15, 15) = init_P(16, 16) = init_P(17, 17) = 0.0001;
  init_P(18, 18) = init_P(19, 19) = init_P(20, 20) = 0.001;
  init_P(21, 21) = init_P(22, 22) = 0.00001;
  kf.change_P(init_P);
}

pose_6d imu_processor::new_pose(int64_t dt, const state_ikfom &imu_state) {
  prv_gyr_ = cur_frame_gyr_ - imu_state.bg;
  prv_acc_ = imu_state.rot * (cur_frame_acc_ - imu_state.ba);
  for (int j = 0; j < 3; j++) {
    prv_acc_[j] += imu_state.grav[j];
  }
  pose_6d ret;
  ret.dt = dt;
  auto rotmat = imu_state.rot.toRotationMatrix();
  for (int i = 0; i < 3; i++) {
    ret.acc[i] = prv_acc_(i);
    ret.gyr[i] = prv_gyr_(i);
    ret.vel[i] = imu_state.vel(i);
    ret.pos[i] = imu_state.pos(i);
    for (int j = 0; j < 3; j++)
      ret.rot[i * 3 + j] = rotmat(i, j);
  }
  return ret;
}

void imu_processor::predict_imu_poses(measure_group &mg, ikf_t &kf) {
  static tiktok timer;
  timer.tik();
  auto &imu_msgs = mg.imu;
  auto imu_state = kf.get_x();
  mg.imu.push_front(prv_frame_last_imu_msg_);
  poses_.clear();
  poses_.push_back(new_pose(0ll, imu_state));
  int64_t dt;
  input_ikfom in_state;
  for (int i = 0; i < imu_msgs.size() - 1; i++) {
    const auto &cur_msg = imu_msgs[i];
    const auto cur_msg_time = cur_msg->stamp;
    const auto &nxt_msg = imu_msgs[i + 1];
    const auto nxt_msg_time = nxt_msg->stamp;
    if (nxt_msg_time < prv_frame_cld_stop_time_) {
      continue;
    }
    cur_frame_gyr_ = (cur_msg->gyr + nxt_msg->gyr) / 2.0;
    cur_frame_acc_ = (cur_msg->acc + nxt_msg->acc) / 2.0 * G / mean_acc_.norm();
    if (cur_msg_time < prv_frame_cld_stop_time_) {
      dt = nxt_msg_time - prv_frame_cld_stop_time_;
    } else {
      dt = nxt_msg_time - cur_msg_time;
    }
    in_state.acc = cur_frame_acc_;
    in_state.gyro = cur_frame_gyr_;
    kf.predict(dt / 1e9, cov_noise_, in_state);
    poses_.push_back(new_pose((nxt_msg_time - mg.t_start()), kf.get_x()));
#ifdef DEBUG_INFO
    dbg_info_.imu_msgs.push_back(cur_msg->str());
#endif
  }
  dt = std::abs((mg.t_stop() - imu_msgs.back()->stamp));
  kf.predict(dt / 1e9, cov_noise_, in_state);
  prv_frame_last_imu_msg_ = mg.imu.back();
  prv_frame_cld_stop_time_ = mg.t_stop();
#ifdef DEBUG_INFO
  dbg_info_.imu_msgs.push_back(imu_msgs.back()->str());
#endif
  timer.tok();
  dbg_info_.time_ns.predict = timer.time();
}

// TODO: 调整去畸变策略，通过每个点的时间戳去找对应的 imu 区间进行运算
void imu_processor::undistort_cld(const measure_group &mg, ikf_t &kf,
                                  cloud_t::Ptr cldp_out) {
  static tiktok timer;
  timer.tik();
  *cldp_out = *mg.lidar; // copy cld
  double dt = 0;
  auto current = kf.get_x();
  // sort cld according to offset-time
  sort(cldp_out->points.begin(), cldp_out->points.end(),
       [](const point_t &p1, const point_t &p2) {
         return p1.t < p2.t;
       });
  Eigen::Matrix3d R_history;
  Eigen::Vector3d vel_history;
  Eigen::Vector3d pos_history;
  Eigen::Vector3d acc_history;
  Eigen::Vector3d gyr_history;
  Eigen::Affine3d T_Ij_W = Eigen::Affine3d::Identity();
  Eigen::Affine3d T_W_Ik = Eigen::Affine3d::Identity();
  Eigen::Affine3d T_L_I = Eigen::Affine3d::Identity();
  Eigen::Affine3d T_I_L = Eigen::Affine3d::Identity();
  T_W_Ik.linear() = current.rot.matrix().transpose();
  T_W_Ik.translation() = -current.rot.matrix().transpose() * current.pos;
  T_L_I.linear() = current.offset_R_L_I.matrix();
  T_L_I.translation() = current.offset_T_L_I;
  T_I_L.linear() = current.offset_R_L_I.matrix().transpose();
  T_I_L.translation() =
      -current.offset_R_L_I.matrix().transpose() * current.offset_T_L_I;
  auto iter_cld = cldp_out->end() - 1;

  // -----------------------------------------------> now
  //         |<-- dt -->|             |            |
  //      prv_msg       J          cur_msg         K
  for (auto iter_pose = poses_.end() - 1; iter_pose != poses_.begin();
       iter_pose--) {
    auto &prv_msg = *(iter_pose - 1);
    auto &cur_msg = *iter_pose;

    R_history << MAT_FROM_ARRAY(prv_msg.rot);
    vel_history << VEC_FROM_ARRAY(prv_msg.vel);
    pos_history << VEC_FROM_ARRAY(prv_msg.pos);
    acc_history << VEC_FROM_ARRAY(cur_msg.acc);
    gyr_history << VEC_FROM_ARRAY(cur_msg.gyr);
    for (; iter_cld->t > prv_msg.dt; iter_cld--) {
      dt = (iter_cld->t - prv_msg.dt) / 1e9;
      Eigen::Vector3d p_Lj(iter_cld->x, iter_cld->y, iter_cld->z);
      T_Ij_W.linear() = R_history * exp(gyr_history, dt);
      T_Ij_W.translation() =
          pos_history + vel_history * dt + 0.5 * acc_history * dt * dt;
      Eigen::Vector3d p_Lk = T_I_L * T_W_Ik * T_Ij_W * T_L_I * p_Lj;
      iter_cld->x = p_Lk[0];
      iter_cld->y = p_Lk[1];
      iter_cld->z = p_Lk[2];
      if (iter_cld == cldp_out->begin()) {
        break;
      }
    }
  }
  timer.tok();
  dbg_info_.time_ns.undistro = timer.time();
}

void imu_processor::process(measure_group &mg, ikf_t &kf,
                            cloud_t::Ptr cldp_undistort) {
  static tiktok timer;
  timer.tik();
  dbg_info_.clear();
  if (!mg.is_ok()) {
    return;
  }
  if (is_need_init_) {
    if (try_init(mg, kf))
      is_need_init_ = false;
    return;
  }
  predict_imu_poses(mg, kf);
  undistort_cld(mg, kf, cldp_undistort);
  timer.tok();
  dbg_info_.time_ns.process = timer.time();
}
