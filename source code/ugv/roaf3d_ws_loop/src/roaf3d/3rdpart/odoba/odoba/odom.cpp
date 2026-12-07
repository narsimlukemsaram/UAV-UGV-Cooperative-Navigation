#include "odoba/odom.hpp"
#include "odoba/odom_impl.hpp"

using namespace odoba;

odom::odom() : impl_(new odom_impl) {}

odom::~odom() {}

void odom::init(const odom_cfg &cfg) { impl_->init(cfg); }

bool odom::process(std::shared_ptr<odoba::measure_group> mgp) {
  return impl_->process(mgp);
}

bool odom::try_set_local_map(odoba::cloud_t::Ptr cldp) {
  return impl_->try_set_local_map(cldp);
}

system_state::const_ptr odom::get_state() { return impl_->get_state(); }

odoba::cloud_t::Ptr odom::get_cld_body() { return impl_->get_cld_body(); }
odoba::cloud_t::Ptr odom::get_cld_body_sampledown() {
  return impl_->get_cld_body_sampledown();
}
odoba::cloud_t::Ptr odom::get_cld_world() { return impl_->get_cld_world(); }
odoba::cloud_t::Ptr odom::get_cld_world_sampledown() {
  return impl_->get_cld_world_sampledown();
}

const debug_info &odom::get_debug_info() { return impl_->get_debug_info(); }