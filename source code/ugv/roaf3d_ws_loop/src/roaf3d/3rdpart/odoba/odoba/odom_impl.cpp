#include "odoba/odom_impl.hpp"
#include "odoba/imu_processor.hpp"
#include "odoba/localmap_manager.hpp"
#include "odoba/utils.hpp"
#include "odoba/tiktok.hpp"
#include <array>
#include <pcl/filters/voxel_grid.h>
#include <omp.h>
#include <cstdlib>

using namespace odoba;

static auto lgr = logger::get_instance();
constexpr int64_t init_time = 1e8;
constexpr double laser_point_cov = 0.001;

odoba::point_t transform_point(const state_ikfom &s,
                                 const odoba::point_t &p) {
  odoba::point_t ret(p);
  Eigen::Vector3d pi, po;
  pi << p.x, p.y, p.z;
  po = s.rot * (s.offset_R_L_I * pi + s.offset_T_L_I) + s.pos;
  ret.x = po[0];
  ret.y = po[1];
  ret.z = po[2];
  return ret;
}

void transform_cloud(odoba::cloud_t::Ptr in_cldp,
                     odoba::cloud_t::Ptr out_cldp, const state_ikfom &s) {
  out_cldp->clear();
  out_cldp->reserve(in_cldp->size());
  std::transform(
      in_cldp->begin(), in_cldp->end(), std::back_inserter(*out_cldp),
      [&s](const odoba::point_t &p) { return transform_point(s, p); });
}

bool esti_plane(Eigen::Vector4d &pca_result,
                const odoba::point_vector_t &point, const double &threshold) {
  if (point.empty()) {
    return false;
  }
  Eigen::Matrix<double, -1, 3> A;
  Eigen::Matrix<double, -1, 1> b;
  A.resize(point.size(), 3);
  b.resize(point.size(), 1);
  A.setZero();
  b.setOnes();
  b *= -1.0;

  for (int j = 0; j < point.size(); j++) {
    A(j, 0) = point[j].x;
    A(j, 1) = point[j].y;
    A(j, 2) = point[j].z;
  }

  Eigen::Matrix<double, 3, 1> normvec = A.colPivHouseholderQr().solve(b);

  double n = normvec.norm();
  pca_result(0) = normvec(0) / n;
  pca_result(1) = normvec(1) / n;
  pca_result(2) = normvec(2) / n;
  pca_result(3) = 1.0 / n;

  for (int j = 0; j < point.size(); j++) {
    if (fabs(pca_result(0) * point[j].x + pca_result(1) * point[j].y +
             pca_result(2) * point[j].z + pca_result(3)) > threshold) {
      return false;
    }
  }
  return true;
}

odom_impl::odom_impl()
    : imu_proc_(new imu_processor),
      filter_down_surf_(new pcl::VoxelGrid<odoba::point_t>),
      cur_state_(new system_state) {
  std::srand(std::time(nullptr));
}

odom_impl::~odom_impl() {}

void odom_impl::load_param(const odom_cfg &cfg) {
  num_max_iterations_ = cfg.max_iteration;
  num_parallel_threads_ = cfg.parallel_threads_num;
  filter_down_surf_sz_ = cfg.down_sample_filter_size_surf;
  dynamic_downsample_num_ = cfg.dynamic_downsample_num;
  is_esti_extrinsic_ = cfg.extrinsic_est_en;
  is_update_local_map_ = cfg.update_local_map_en;
  std::shared_ptr<localmap_manager_cfg_prv> lmm_cfg;
  if (std::dynamic_pointer_cast<localmap_manager_ikdtree_cfg>(
          cfg.localmap_manager)) {
    lmmp_ = std::make_shared<localmap_manager_ikdtree>();
    lmm_cfg = std::make_shared<localmap_manager_ikdtree_cfg_prv>(
        filter_down_surf_sz_);
  } else if (std::dynamic_pointer_cast<localmap_manager_ivox_cfg>(
                 cfg.localmap_manager)) {
    lmmp_ = std::make_shared<localmap_manager_ivox>();
    lmm_cfg =
        std::make_shared<localmap_manager_ivox_cfg_prv>(filter_down_surf_sz_);
  }
  lmm_cfg->set(*cfg.localmap_manager);
  lmmp_->load_param(*lmm_cfg);
  imu_proc_->load_param(*cfg.imu_processor);
  imu_proc_->load_param(*cfg.imu_processor);
}

void odom_impl::init(const odom_cfg &cfg) {
  load_param(cfg);
  filter_down_surf_->setLeafSize(filter_down_surf_sz_, filter_down_surf_sz_,
                                 filter_down_surf_sz_);
  std::array<double, 23> limit_vector;
  limit_vector.fill(0.001);
  kf_.init_dyn_share(
      get_f, df_dx, df_dw,
      [this](state_ikfom &s,
             esekfom::dyn_share_datastruct<double> &ekfom_data) {
        return this->h_share_model(s, ekfom_data);
      },
      num_max_iterations_, limit_vector.data());
}

void odom_impl::renew_cldps() {
  cld_body_.reset(new odoba::cloud_t);
  cld_body_sampledown_.reset(new odoba::cloud_t);
  cld_world_.reset(new odoba::cloud_t);
  cld_world_sampledown_.reset(new odoba::cloud_t);
}

bool odom_impl::process(odoba::measure_group::ptr mgp) {
  static tiktok timer;
  timer.tik();
  if (!mgp) {
    return false;
  }
  if (!mgp->is_ok()) {
    lgr->logger_warn("Meaure Group: " + mgp->str() + " is not ok");
    return false;
  }

  renew_cldps();
  lgr->logger_debug("handling: " + mgp->str());

  if (!try_handle_measure_group(mgp)) {
    return false;
  }

  if (try_init_local_map()) {
    return false;
  }

  if (!try_run_iesekf()) {
    return false;
  }

  if (!try_add_cld_to_local_map()) {
    return false;
  }

  timer.tok();
  dbg_info_.time_ns = timer.time();
  update_state(mgp);
  update_debug_infO();
  return true;
}

bool odom_impl::try_set_local_map(odoba::cloud_t::ConstPtr cldp) {
  if (cur_state_->is_init_local_map) {
    return false;
  }
  if (lmmp_->try_init_localmap(cldp)) {
    cur_state_->is_init_local_map = true;
  }
  return true;
}

void odom_impl::dynamic_downsample(odoba::cloud_t::Ptr cldp) {
  if (dynamic_downsample_num_ < 10 ||
      int(cldp->size()) - dynamic_downsample_num_ < 500)
    return;
  double ratio = double(dynamic_downsample_num_) / cldp->size();
  odoba::cloud_t::Ptr tmp{new odoba::cloud_t};
  tmp->reserve(cldp->size() * ratio + 1);
  tmp->swap(*cldp);
  for (size_t i = 0; i < tmp->size(); i++) {
    if (double(std::rand()) / RAND_MAX > ratio)
      continue;
    cldp->push_back(tmp->at(i));
  }
}

bool odom_impl::try_handle_measure_group(odoba::measure_group::ptr mgp) {
  static int64_t first_cld_start_time = 0;
  static bool is_first_msg = true;
  if (is_first_msg) {
    is_first_msg = false;
    first_cld_start_time = mgp->t_start();
    return false;
  }
  imu_proc_->process(*mgp, kf_, cld_body_);
  if (cld_body_->empty()) {
    lgr->logger_warn("try_handle_measure_group: cld_body_ is empty after "
                     "imu_proc_->process");
    return false;
  }
  lmmp_->refresh_localmap(kf_.get_x());
  filter_down_surf_->setInputCloud(cld_body_);
  filter_down_surf_->filter(*cld_body_sampledown_);
  if (cld_body_sampledown_->size() < 5) {
    lgr->logger_warn("try_handle_measure_group: cld_body_sampledown_ is empty");
    return false;
  }
  dynamic_downsample(cld_body_sampledown_);
  if (mgp->t_start() - first_cld_start_time > init_time) {
    lmmp_->ekf_is_init();
  }
  return true;
}

bool odom_impl::try_init_local_map() {
  if (cur_state_->is_init_local_map) {
    return false;
  }
  transform_cloud(cld_body_sampledown_, cld_world_sampledown_, kf_.get_x());
  if (lmmp_->try_init_localmap(cld_world_sampledown_)) {
    cur_state_->is_init_local_map = true;
  }
  return true;
}

bool odom_impl::try_run_iesekf() {
  static tiktok timer;
  timer.tik();
  dbg_info_.iekf.clear();
  double t;
  cld_world_sampledown_->resize(cld_body_sampledown_->size());
  pvs_nearest_.resize(cld_body_sampledown_->size());
  vec_is_p_selected_ = std::vector<bool>(cld_body_sampledown_->size(), true);
  kf_.update_iterated_dyn_share_modified(laser_point_cov, t);
  timer.tok();
  dbg_info_.iekf.time_ns = timer.time();
  return true;
}

bool is_search_result_ok(const odoba::point_t &p,
                         const odoba::point_vector_t &pv) {
  bool ret = !pv.empty();
  ret = ret && sqr_distance(p, pv.back()) <= 5.0 * 5.0;
  return ret;
}

double residual(const odoba::point_t &p, const Eigen::Vector4d &norm) {
  return p.x * norm[0] + p.y * norm[1] + p.z * norm[2] + norm[3];
}

double flatness(const odoba::point_t &p_world, const odoba::point_t &p_body,
                const Eigen::Vector4d &norm) {
  return 1 - 0.9 * fabs(residual(p_world, norm)) / sqrt(length(p_body));
}

std::optional<Eigen::Vector4d>
odom_impl::get_nearest_surf(const odoba::point_t &p,
                            odoba::point_vector_t &pv) {
  pv = lmmp_->get_neighboor_points(p);
  if (!is_search_result_ok(p, pv))
    return {};
  Eigen::Vector4d norm;
  if (!esti_plane(norm, pv, 0.1))
    return {};
  return {norm};
}

double odom_impl::cal_norm_and_residual(const state_ikfom &s,
                                        bool is_convergence) {
  static tiktok timer;
  timer.tik();
  double residual_all = 0.0;
#pragma omp parallel for num_threads(num_parallel_threads_)
  for (int i = 0; i < cld_body_sampledown_->size(); i++) {
    Eigen::Vector4d norm;
    auto &p_body = cld_body_sampledown_->at(i);
    auto &p_world = cld_world_sampledown_->at(i);
    p_world = transform_point(s, p_body);
    if (is_convergence) {
      auto tmp = get_nearest_surf(p_world, pvs_nearest_[i]);
      norm = tmp.value_or(Eigen::Vector4d::Zero());
      vec_is_p_selected_[i] =
          tmp.has_value() && flatness(p_world, p_body, norm) > 0.9;
    } else if (!esti_plane(norm, pvs_nearest_[i], 0.1) ||
               flatness(p_world, p_body, norm) <= 0.9) {
      vec_is_p_selected_[i] = false;
    }
    if (!vec_is_p_selected_[i]) {
      continue;
    }
    vec_is_p_selected_[i] = true;
    p_body.residual = residual(p_world, norm);
    residual_all += fabs(p_body.residual);
    p_body.normal_x = norm[0];
    p_body.normal_y = norm[1];
    p_body.normal_z = norm[2];
  }
  timer.tok();
  dbg_info_.iekf.times_ns_cal_norm.push_back(timer.time());
  return residual_all;
}

odoba::cloud_t::Ptr
odom_impl::extract_valid_p_from_cld(odoba::cloud_t::ConstPtr cld) {
  static tiktok timer;
  timer.tik();
  odoba::cloud_t::Ptr ret(new odoba::cloud_t);
  ret->reserve(cld->size());
  for (int i = 0; i < cld->size(); i++) {
    if (vec_is_p_selected_[i]) {
      ret->push_back(cld->at(i));
    }
  }
  timer.tok();
  dbg_info_.iekf.times_ns_extract.push_back(timer.time());
  return ret;
}

void odom_impl::cal_h_matrix(const state_ikfom &s,
                             esekfom::dyn_share_datastruct<double> &ekfom_data,
                             odoba::cloud_t::ConstPtr cld) {
  static tiktok timer;
  timer.tik();
  ekfom_data.h_x = Eigen::MatrixXd::Zero(cld->size(), 12); // 23
  ekfom_data.h.resize(cld->size());
  for (int i = 0; i < cld->size(); i++) {
    const odoba::point_t &p = cld->points[i];
    Eigen::Vector3d point_this_be(p.x, p.y, p.z);
    Eigen::Matrix3d point_be_crossmat;
    point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
    Eigen::Vector3d point_this =
        s.offset_R_L_I * point_this_be + s.offset_T_L_I;
    Eigen::Matrix3d point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);

    /*** get the normal vector of closest surface/corner ***/
    Eigen::Vector3d norm_vec(p.normal_x, p.normal_y, p.normal_z);

    /*** calculate the Measuremnt Jacobian matrix H ***/
    Eigen::Vector3d C(s.rot.conjugate() * norm_vec);
    Eigen::Vector3d A(point_crossmat * C);
    if (is_esti_extrinsic_) {
      Eigen::Vector3d B(point_be_crossmat * s.offset_R_L_I.conjugate() *
                        C); // s.rot.conjugate()*norm_vec);
      ekfom_data.h_x.block<1, 12>(i, 0) << p.normal_x, p.normal_y, p.normal_z,
          VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
    } else {
      ekfom_data.h_x.block<1, 12>(i, 0) << p.normal_x, p.normal_y, p.normal_z,
          VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    }

    /*** Measuremnt: distance to the closest surface/corner ***/
    ekfom_data.h(i) = -p.residual;
  }
  timer.tok();
  dbg_info_.iekf.times_ns_cal_h_mat.push_back(timer.time());
  return;
}

void odom_impl::h_share_model(
    state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) {
  double residual = cal_norm_and_residual(s, ekfom_data.converge);
  dbg_info_.iekf.residuals.push_back(residual);
  dbg_info_.iekf.update_num++;
  odoba::cloud_t::Ptr cld_body_valid =
      extract_valid_p_from_cld(cld_body_sampledown_);
  if (cld_body_valid->size() < 1) {
    ekfom_data.valid = false;
    lgr->logger_warn("h_share_model: no vaild point in cld_body_valid");
    return;
  }
  cal_h_matrix(s, ekfom_data, cld_body_valid);
  return;
}

bool odom_impl::try_add_cld_to_local_map() {
  if (!is_update_local_map_) return true;
  transform_cloud(cld_body_sampledown_, cld_world_sampledown_, kf_.get_x());
  lmmp_->add_cld(cld_world_sampledown_, pvs_nearest_);
  return true;
}

void odom_impl::update_state(measure_group::const_ptr mgp) {
  const auto &s = kf_.get_x();
  cur_state_->stamp = mgp->t_stop();
  cur_state_->position = s.pos;
  cur_state_->orientation = s.rot;
  const auto && q = s.rot.conjugate();
  cur_state_->linear_vel = q * s.vel; // to body frame
  cur_state_->angular_vel = mgp->imu.back()->gyr - s.bg;
  cur_state_->cov = kf_.get_P();
  cur_state_->cov.block<3, 3>(12, 12) = // rotate cov_vel to body frame
      q * cur_state_->cov.block<3, 3>(12, 12) * s.rot; 
}

void odom_impl::update_debug_infO() {
  auto& imu_info = imu_proc_->get_debug_info();
  dbg_info_.imu.time_ns = imu_info.time_ns;
  dbg_info_.imu.imu_msgs.swap(imu_info.imu_msgs);
  auto& lmm_info = lmmp_->get_debug_info();
  dbg_info_.localmap = lmm_info;
}