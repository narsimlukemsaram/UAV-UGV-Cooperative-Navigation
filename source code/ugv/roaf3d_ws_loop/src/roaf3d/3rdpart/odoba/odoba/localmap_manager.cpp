#include "odoba/localmap_manager.hpp"
#include "odoba/utils.hpp"
#include "odoba/tiktok.hpp"
#include <optional>

using namespace odoba;

/* #region utils */

static point_t box_center(const point_t &p, double box_sz) {
  static auto trans = [&](double a) {
    return floor(a / box_sz) * box_sz + 0.5 * box_sz;
  };
  auto ret = p;
  ret.x = trans(ret.x);
  ret.y = trans(ret.y);
  ret.z = trans(ret.z);
  return ret;
}

static bool is_p_out_of_box(const point_t &p,
                            const point_t &mid, double box_sz) {
  static auto is_one_dim_ok = [&](double a, double b) {
    return fabs(a - b) > 0.5 * box_sz;
  };
  return is_one_dim_ok(p.x, mid.x) && is_one_dim_ok(p.y, mid.y) &&
         is_one_dim_ok(p.z, mid.z);
}

static std::optional<bool> is_need_sample_down(
    const point_t &p, const point_vector_t &pv,
    int neighboor_points_limit, float down_sample_filter_size, bool is_init) {
  if (pv.empty() || pv.size() < neighboor_points_limit) {
    return true;
  }
  auto p_center = box_center(p, down_sample_filter_size);
  if (is_p_out_of_box(p, p_center, down_sample_filter_size)) {
    return false;
  }
  auto dis = sqr_distance(p, p_center);
  for (const auto &p : pv) {
    if (sqr_distance(p, p_center) < dis) {
      return {};
    }
  }
  return true;
}

static std::pair<cloud_t::Ptr, cloud_t::Ptr>
split_cld_according_distance_to_box_center(
    const cloud_t::ConstPtr &cldp,
    const std::vector<point_vector_t> &pvs_nearest,
    int neighboor_points_limit, float down_sample_filter_size, bool is_init) {
  cloud_t::Ptr cldp_no_down_sample(new cloud_t);
  cloud_t::Ptr cldp_down_sample(new cloud_t);
  cldp_no_down_sample->reserve(cldp->size());
  cldp_down_sample->reserve(cldp->size());
  for (int i = 0; i < cldp->size(); i++) {
    const auto &p = cldp->at(i);
    const auto &pv = pvs_nearest[i];
    auto is_need = is_need_sample_down(p, pv, neighboor_points_limit,
                                       down_sample_filter_size, is_init);
    if (!is_need.has_value()) {
      continue;
    } else if (is_need.value()) {
      cldp_down_sample->emplace_back(p);
    } else {
      cldp_no_down_sample->emplace_back(p);
    }
  }
  return {cldp_down_sample, cldp_no_down_sample};
}

/* #endregion utils */

/* #region base */

localmap_manager::localmap_manager()
    : is_ekf_init_(false) {}

void localmap_manager::load_param(const localmap_manager_cfg_prv &cfg) {
  neighboor_points_limit_ = cfg.neighboor_points_limit;
  grid_resolution_ = cfg.grid_resolution;
}

void localmap_manager::ekf_is_init() { is_ekf_init_ = true; }

/* #endregion base */

/* #region ikdtree */

localmap_manager_ikdtree::localmap_manager_ikdtree()
    : localmap_manager() {}

localmap_manager_ikdtree::~localmap_manager_ikdtree() {}

void localmap_manager_ikdtree::load_param(const localmap_manager_cfg_prv &cfg) {
  localmap_manager::load_param(cfg);
  auto ikdtree_cfg = *dynamic_cast<const localmap_manager_ikdtree_cfg_prv*>(&cfg);
  refresh_threshold_ = ikdtree_cfg.refresh_threshold;
  localmap_size_ = ikdtree_cfg.localmap_size;
  det_range_ = ikdtree_cfg.det_range;
}

bool localmap_manager_ikdtree::try_init_localmap(
    const cloud_t::ConstPtr cldp) {
  if (ikdtree_.Root_Node != nullptr)
    return false;
  ikdtree_.set_downsample_param(grid_resolution_);

  ikdtree_.Build(cldp->points);
  return true;
}

bool localmap_manager_ikdtree::add_cld(
    const cloud_t::ConstPtr &cldp,
    const std::vector<point_vector_t> &pvs_nearest) {
  static tiktok timer;
  timer.tik();
  auto [cldp_need, cldp_no_need] = split_cld_according_distance_to_box_center(
      cldp, pvs_nearest, neighboor_points_limit_, grid_resolution_,
      is_ekf_init_);
  ikdtree_.Add_Points(cldp_need->points, true);
  ikdtree_.Add_Points(cldp_no_need->points, false);
  timer.tok();
  dbg_info_.time_add_cld_ns = timer.time();
  return true;
}

bool localmap_manager_ikdtree::refresh_localmap(const state_ikfom &s) {
  static bool is_init = false;
  Eigen::Vector3d pose_cur = s.pos + s.rot * s.offset_T_L_I;
  if (!is_init) {
    for (int i = 0; i < 3; i++) {
      box_cur_.vertex_min[i] = pose_cur[i] - localmap_size_ * 0.5;
      box_cur_.vertex_max[i] = pose_cur[i] - localmap_size_ * 0.5;
    }
    is_init = true;
    return true;
  }
  auto [is_need_move, distances] = distance_to_box_edge(pose_cur);
  if (!is_need_move) {
    return true;
  }
  move_localmap(pose_cur, distances);
  return true;
}

point_vector_t
localmap_manager_ikdtree::get_neighboor_points(const point_t &p) {
  point_vector_t pv_near;
  std::vector<float> dis(neighboor_points_limit_);
  ikdtree_.Nearest_Search(p, neighboor_points_limit_, pv_near, dis);
  if (pv_near.size() < neighboor_points_limit_) {
    pv_near.clear();
  }
  return pv_near;
}

std::pair<bool, std::array<double, 6>>
localmap_manager_ikdtree::distance_to_box_edge(
    const Eigen::Vector3d &pose_cur) {
  bool is_need_move = false;
  dist_t dist;
  for (int i = 0; i < 3; i++) {
    dist[i * 2 + 0] = fabs(pose_cur[i] - box_cur_.vertex_min[i]);
    dist[i * 2 + 1] = fabs(pose_cur[i] - box_cur_.vertex_max[i]);
    if (dist[i * 2 + 0] <= refresh_threshold_ * det_range_ ||
        dist[i * 2 + 1] <= refresh_threshold_ * det_range_) {
      is_need_move = true;
    }
  }
  return {is_need_move, dist};
}

void localmap_manager_ikdtree::move_localmap(const Eigen::Vector3d &pose_cur,
                                             const dist_t &dist) {
  std::vector<BoxPointType> cubes_rm;
  BoxPointType box_new = box_cur_;
  float dist_mov =
      max((localmap_size_ - 2.0 * refresh_threshold_ * det_range_) * 0.5 * 0.9,
          double(det_range_ * (refresh_threshold_ - 1)));
  for (int i = 0; i < 3; i++) {
    auto box_tmp = box_cur_;
    if (dist[i * 2 + 0] <= refresh_threshold_ * det_range_) {
      box_new.vertex_min[i] -= dist_mov;
      box_new.vertex_max[i] -= dist_mov;
      box_tmp.vertex_min[i] = box_tmp.vertex_max[i] - dist_mov;
      cubes_rm.push_back(box_tmp);
    } else if (dist[i * 2 + 1] <= refresh_threshold_ * det_range_) {
      box_new.vertex_min[i] += dist_mov;
      box_new.vertex_max[i] += dist_mov;
      box_tmp.vertex_max[i] = box_tmp.vertex_min[i] + dist_mov;
      cubes_rm.push_back(box_tmp);
    }
  }
  box_cur_ = box_new;
  point_vector_t pv_rm;
  // 删除时 ikdtree 会把删掉的东西存入两个向量，下面这句话用来清空向量
  ikdtree_.acquire_removed_points(pv_rm);
  ikdtree_.Delete_Point_Boxes(cubes_rm);
}

/* #endregion ikdtree */

/* #region ivox */

localmap_manager_ivox::localmap_manager_ivox()
    : ivox_(nullptr) {}

localmap_manager_ivox::~localmap_manager_ivox() {}

void localmap_manager_ivox::load_param(const localmap_manager_cfg_prv &cfg) {
  localmap_manager::load_param(cfg);
  auto ivox_cfg = *dynamic_cast<const localmap_manager_ivox_cfg_prv*>(&cfg);
  IVoxType::Options opt;
  opt.resolution_ = grid_resolution_;
  opt.nearby_type_ = static_cast<IVoxType::NearbyType>(ivox_cfg.nearby_type);
  ivox_.reset(new IVoxType(opt));
}

bool localmap_manager_ivox::try_init_localmap(
    const cloud_t::ConstPtr cldp) {
  static bool is_init = false;
  if (is_init) {
    return false;
  }
  ivox_->AddPoints(cldp->points);
  is_init = true;
  return true;
}

bool localmap_manager_ivox::add_cld(
    const cloud_t::ConstPtr &cldp,
    const std::vector<point_vector_t> &pvs_nearest) {
  static tiktok timer;
  timer.tik();
  auto [cldp_need, cldp_no_need] = split_cld_according_distance_to_box_center(
      cldp, pvs_nearest, neighboor_points_limit_, grid_resolution_,
      is_ekf_init_);
  ivox_->AddPoints(cldp_need->points);
  ivox_->AddPoints(cldp_no_need->points);
  timer.tok();
  dbg_info_.time_add_cld_ns = timer.time();
  return true;
}

point_vector_t
localmap_manager_ivox::get_neighboor_points(const point_t &p) {
  point_vector_t pv_near;
  ivox_->GetClosestPoint(p, pv_near, neighboor_points_limit_);
  if (pv_near.size() < neighboor_points_limit_) {
    pv_near.clear();
  }
  return pv_near;
}

/* #endregion ivox */