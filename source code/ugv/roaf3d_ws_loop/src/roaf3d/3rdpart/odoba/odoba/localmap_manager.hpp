#pragma once

#include "odoba/ikd_tree.hpp"
#include "odoba/ikf.hpp"
#include "odoba/ivox3d/ivox3d.hpp"
#include "odoba/types.hpp"

namespace odoba {
struct localmap_manager_cfg_prv : public localmap_manager_cfg {
  double grid_resolution;
  localmap_manager_cfg_prv() = delete;
  localmap_manager_cfg_prv(double resolution) : grid_resolution(resolution) {}
  virtual void set(const localmap_manager_cfg &cfg) {
    neighboor_points_limit = cfg.neighboor_points_limit;
  }
  virtual ~localmap_manager_cfg_prv() {}
};

struct localmap_manager_ikdtree_cfg_prv : public localmap_manager_cfg_prv {
  double refresh_threshold;
  double localmap_size;
  double det_range;
  localmap_manager_ikdtree_cfg_prv() = delete;
  localmap_manager_ikdtree_cfg_prv(double resolution)
      : localmap_manager_cfg_prv(resolution) {}
  virtual void set(const localmap_manager_cfg &cfg) {
    localmap_manager_cfg_prv::set(cfg);
    auto ikdtree_cfg =
        *dynamic_cast<const localmap_manager_ikdtree_cfg *>(&cfg);
    refresh_threshold = ikdtree_cfg.refresh_threshold;
    localmap_size = ikdtree_cfg.localmap_size;
    det_range = ikdtree_cfg.det_range;
  }
};

struct localmap_manager_ivox_cfg_prv : public localmap_manager_cfg_prv {
  int nearby_type;
  localmap_manager_ivox_cfg_prv() = delete;
  localmap_manager_ivox_cfg_prv(double resolution)
      : localmap_manager_cfg_prv(resolution) {}
  virtual void set(const localmap_manager_cfg &cfg) {
    localmap_manager_cfg_prv::set(cfg);
    auto ivox_cfg = *dynamic_cast<const localmap_manager_ivox_cfg *>(&cfg);
    nearby_type = ivox_cfg.nearby_type;
  }
};

class localmap_manager {
public:
  using ptr = std::shared_ptr<localmap_manager>;
  using const_ptr = std::shared_ptr<const localmap_manager>;
  localmap_manager();
  virtual ~localmap_manager(){};
  virtual void load_param(const localmap_manager_cfg_prv &cfg);
  virtual void ekf_is_init();
  virtual bool try_init_localmap(const odoba::cloud_t::ConstPtr) = 0;
  virtual bool
  add_cld(const odoba::cloud_t::ConstPtr &cldp,
          const std::vector<odoba::point_vector_t> &pvs_nearest) = 0;
  virtual bool refresh_localmap(const state_ikfom &) = 0;
  virtual odoba::point_vector_t
  get_neighboor_points(const odoba::point_t &p) = 0;
  virtual debug_info_localmap &get_debug_info() { return dbg_info_; }

protected:
  int neighboor_points_limit_;
  double grid_resolution_;
  bool is_ekf_init_;
  debug_info_localmap dbg_info_;
};

class localmap_manager_ikdtree : public localmap_manager {
  using dist_t = std::array<double, 6>;

public:
  localmap_manager_ikdtree();
  ~localmap_manager_ikdtree();
  virtual void load_param(const localmap_manager_cfg_prv &cfg) override;
  virtual bool try_init_localmap(const odoba::cloud_t::ConstPtr) override;
  virtual bool
  add_cld(const odoba::cloud_t::ConstPtr &cldp,
          const std::vector<odoba::point_vector_t> &pvs_nearest) override;
  virtual bool refresh_localmap(const state_ikfom &) override;
  virtual odoba::point_vector_t
  get_neighboor_points(const odoba::point_t &p) override;

private:
  std::pair<bool, dist_t> distance_to_box_edge(const Eigen::Vector3d &pose_cur);
  void move_localmap(const Eigen::Vector3d &pose_cur, const dist_t &dist);

private:
  double refresh_threshold_;
  double det_range_;
  double localmap_size_;
  KD_TREE<odoba::point_t> ikdtree_;
  BoxPointType box_cur_;
};

class localmap_manager_ivox : public localmap_manager {
#ifdef IVOX_NODE_TYPE_PHC
  using IVoxType = IVox<3, IVoxNodeType::PHC, odoba::point_t>;
#else
  using IVoxType = IVox<3, IVoxNodeType::DEFAULT, odoba::point_t>;
#endif
public:
  localmap_manager_ivox();
  ~localmap_manager_ivox();
  virtual void load_param(const localmap_manager_cfg_prv &cfg) override;
  virtual bool try_init_localmap(const odoba::cloud_t::ConstPtr) override;
  virtual bool
  add_cld(const odoba::cloud_t::ConstPtr &cldp,
          const std::vector<odoba::point_vector_t> &pvs_nearest) override;
  // ivox 用的 LRU 机制维护 localmap 不需要根据设备位置刷新
  virtual bool refresh_localmap(const state_ikfom &) override { return true; }
  virtual odoba::point_vector_t
  get_neighboor_points(const odoba::point_t &p) override;

private:
  std::shared_ptr<IVoxType> ivox_;
};
}; // namespace odoba