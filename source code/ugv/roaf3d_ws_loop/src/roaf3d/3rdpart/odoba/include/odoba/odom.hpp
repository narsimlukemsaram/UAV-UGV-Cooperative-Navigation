#pragma once
#include "odoba/types.hpp"
#include <functional>
#include <memory>

namespace odoba {
class odom_impl;

class odom {
public:
  odom();
  ~odom();
  void init(const odom_cfg &cfg);
  bool process(std::shared_ptr<odoba::measure_group> mgp);
  bool try_set_local_map(odoba::cloud_t::Ptr cldp);
  system_state::const_ptr get_state();
  std::shared_ptr<odoba::cloud_t> get_cld_body();
  std::shared_ptr<odoba::cloud_t> get_cld_body_sampledown();
  std::shared_ptr<odoba::cloud_t> get_cld_world();
  std::shared_ptr<odoba::cloud_t> get_cld_world_sampledown();
  const debug_info &get_debug_info();

private:
  std::unique_ptr<odom_impl> impl_;
};
}; // namespace odoba