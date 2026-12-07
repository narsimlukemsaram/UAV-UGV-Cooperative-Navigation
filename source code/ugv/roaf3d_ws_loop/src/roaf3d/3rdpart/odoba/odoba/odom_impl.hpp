#include "odoba/ikf.hpp"
#include "odoba/types.hpp"
#include <functional>
#include <optional>

namespace rclcpp {
class Node;
};

namespace pcl {
template <typename PointT> class VoxelGrid;
};

namespace odoba {
class imu_processor;
class localmap_manager;
class odom_impl {
public:
  odom_impl();
  ~odom_impl();
  void init(const odom_cfg &cfg);
  bool process(odoba::measure_group::ptr mgp);
  bool try_set_local_map(odoba::cloud_t::ConstPtr cldp);
  system_state::const_ptr get_state() { return cur_state_; }
  ikf_t::cov get_cov() { return kf_.get_P(); }
  odoba::cloud_t::Ptr get_cld_body() { return cld_body_; }
  odoba::cloud_t::Ptr get_cld_body_sampledown() {
    return cld_body_sampledown_;
  }
  odoba::cloud_t::Ptr get_cld_world() { return cld_world_; }
  odoba::cloud_t::Ptr get_cld_world_sampledown() {
    return cld_world_sampledown_;
  }
  const debug_info &get_debug_info() { return dbg_info_; }

private:
  void load_param(const odom_cfg &cfg);
  void renew_cldps();
  void dynamic_downsample(odoba::cloud_t::Ptr cldp);
  bool try_handle_measure_group(odoba::measure_group::ptr);
  bool try_init_local_map();
  bool try_add_cld_to_local_map();
  void update_state(measure_group::const_ptr);
  void update_debug_infO();

  bool try_run_iesekf();
  std::optional<Eigen::Vector4d> get_nearest_surf(const odoba::point_t &p,
                                                  odoba::point_vector_t &pv);
  double cal_norm_and_residual(const state_ikfom &s, bool is_convergence);
  odoba::cloud_t::Ptr
  extract_valid_p_from_cld(odoba::cloud_t::ConstPtr cld);
  void cal_h_matrix(const state_ikfom &s,
                    esekfom::dyn_share_datastruct<double> &ekfom_data,
                    odoba::cloud_t::ConstPtr cld);
  void h_share_model(state_ikfom &s,
                     esekfom::dyn_share_datastruct<double> &ekfom_data);

private:
  double timebias_lidar_wrt_imu_;
  int num_max_iterations_;
  int num_parallel_threads_;
  double filter_down_surf_sz_;
  int dynamic_downsample_num_;
  bool is_esti_extrinsic_;
  bool is_update_local_map_;
  std::shared_ptr<imu_processor> imu_proc_;
  ikf_t kf_;
  std::shared_ptr<localmap_manager> lmmp_;
  std::unique_ptr<pcl::VoxelGrid<odoba::point_t>> filter_down_surf_;
  odoba::cloud_t::Ptr cld_body_;
  odoba::cloud_t::Ptr cld_body_sampledown_;
  odoba::cloud_t::Ptr cld_world_;
  odoba::cloud_t::Ptr cld_world_sampledown_;
  std::vector<odoba::point_vector_t> pvs_nearest_;
  std::vector<bool> vec_is_p_selected_;
  system_state::ptr cur_state_;
  debug_info dbg_info_;
};
}; // namespace odoba