#ifndef FAST_LIO_NODE_H_
#define FAST_LIO_NODE_H_

#include "odoba/types.hpp"
#include "roaf3d/node/lidar_processor.hpp"
//#include "px4_msgs/msg/vehicle_odometry.hpp"
#include <atomic>
#include <deque>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <std_msgs/msg/float64_multi_array.hpp>

#define INIT_TIME (0.1)
#define LASER_POINT_COV (0.001)
#define MAXN (720000)
#define PUBFRAME_PERIOD (20)
#define MOV_THRESHOLD (1.5f)

class ImuProcess;

namespace odoba {
class odom;
};

class roaf3d_node : public rclcpp::Node {
  using dist_t = std::array<double, 6>;

public:
  roaf3d_node();
  ~roaf3d_node() override;
  void init();

private:
  void init_pub_sub();
  void decl_param();
  void load_param();
  void load_prior_map(std::string filepath, std::string topic, double filter_size);

private:
  void pub_cld();
  void pub_odom();
  void pub_path();
  void pub_tf();
  void pub_dbg();
  // void pub_px4();

private: // handle raw ros msg
  template <typename msg_t> void lidar_cb(msg_t msg);
  void imu_cb(sensor_msgs::msg::Imu::SharedPtr msg);
  void save_msg_lidar(odoba::cloud_t::Ptr ptr, rclcpp::Time t);
  void save_msg_imu(sensor_msgs::msg::Imu::SharedPtr msg);
  bool is_ready_to_sync();
  void soft_sync_lidar_imu();
  void try_sync_msgs();
  void recal_imu_time(sensor_msgs::msg::Imu::SharedPtr msg);
  bool is_imu_loopback(rclcpp::Time ct);
  bool is_lidar_loopback(rclcpp::Time ct);
  odoba::measure_group::ptr get_measuregroup_impl();

private: // mainloop
  void mainloop();
  void publoop();
  bool is_main_loop_shutdown() {
    return !rclcpp::ok() || is_thd_mlp_shutdown_.load();
  }
  std::shared_ptr<std::thread> thd_mlp_;
  std::atomic_bool is_thd_mlp_shutdown_;
  std::shared_ptr<std::thread> thd_plp_;
  std::atomic_bool is_thd_plp_shutdown_;

private:
  std::deque<odoba::point_cloud_msg::ptr> clds_;
  std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imus_;
  odoba::cloud_t::Ptr cld_body_undistort_;
  odoba::cloud_t::Ptr cld_body_undistort_down_;
  odoba::cloud_t::Ptr cld_world_undistort_;
  odoba::cloud_t::Ptr cld_world_undistort_down_;
  std::mutex mtx_clds;
  std::mutex mtx_imus;

private:
  rclcpp::Time first_cld_start_time_;
  rclcpp::Time latest_cld_start_time_;
  rclcpp::Time latest_imu_time_;
  rclcpp::Time sys_start_time_;
  double timediff_lidar_wrt_imu_ = 0.0;
  double timebias_lidar_wrt_imu_ = 0.0;

private:
  odoba::system_state::const_ptr cur_state_;
  odoba::system_state::const_ptr prv_state_;

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pc2_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_lvx_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cld_world_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cld_body_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_dbg_;
  // rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr pub_px4_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_odom_to_base_link_;
  rclcpp::CallbackGroup::SharedPtr cld_cb_group_;
  rclcpp::CallbackGroup::SharedPtr imu_cb_group_;
  std::unique_ptr<lidar_processor> lidar_proc_;
  std::unique_ptr<odoba::odom> odomp_;
  odoba::odom_cfg odom_cfg_;

private:
  enum class lidar_type_t { livox = 0, ouster = 1, rslidar = 2 };
  std::array<const char *, 3> lidar_type_str{"livox", "ouster", "rslidar"};
  bool is_need_time_sync_ = false;
  int lidar_type_ = 1;
  std::string prior_map_filepath_, prior_map_topic_;
};

#endif
