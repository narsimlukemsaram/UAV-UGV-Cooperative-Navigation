#include "roaf3d/node/roaf3d_node.hpp"
#include "odoba/odom.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include <rosbag2_cpp/reader.hpp>
#include <rclcpp/serialization.hpp>
#include <pcl/filters/voxel_grid.h>

#define NSEC_TO_RCLTIME(nsec)                                                  \
  (rclcpp::Time((nsec), rcl_clock_type_t::RCL_ROS_TIME))
#define STAMP_TO_NSEC(stamp)                                                   \
  (RCL_S_TO_NS(static_cast<int64_t>((stamp).sec)) + (stamp).nanosec)

odoba::imu_msg::const_ptr to_roaf3d(sensor_msgs::msg::Imu::ConstSharedPtr ros) {
  odoba::imu_msg::ptr ret(new odoba::imu_msg);
  RCL_S_TO_NS(1);
  ret->stamp = RCL_S_TO_NS(static_cast<int64_t>(ros->header.stamp.sec)) +
               static_cast<int64_t>(ros->header.stamp.nanosec);
  ret->acc << ros->linear_acceleration.x, ros->linear_acceleration.y,
      ros->linear_acceleration.z;
  ret->gyr << ros->angular_velocity.x, ros->angular_velocity.y,
      ros->angular_velocity.z;
  return ret;
}

/* #region public & init */
roaf3d_node::roaf3d_node()
    : rclcpp::Node("roaf3d_node"),
      first_cld_start_time_(0ll, rcl_clock_type_t::RCL_ROS_TIME),
      latest_cld_start_time_(0ll, rcl_clock_type_t::RCL_ROS_TIME),
      latest_imu_time_(0ll, rcl_clock_type_t::RCL_ROS_TIME),
      sys_start_time_(0ll, rcl_clock_type_t::RCL_ROS_TIME), thd_mlp_(nullptr),
      is_thd_mlp_shutdown_(false), cld_body_undistort_down_(new odoba::cloud_t),
      cld_world_undistort_down_(new odoba::cloud_t), odomp_(new odoba::odom) {
  sys_start_time_ = get_clock()->now();
  decl_param();
  init();
  init_pub_sub();
  thd_mlp_ = std::make_shared<std::thread>([this]() {
    RCLCPP_INFO_STREAM(
        get_logger(),
        "lidar type: " << lidar_type_str[static_cast<int>(lidar_type_)]);
    RCLCPP_INFO_STREAM(get_logger(),
                       "main loop thread start " << std::this_thread::get_id());
    this->mainloop();
  });
}

roaf3d_node::~roaf3d_node() {
  is_thd_mlp_shutdown_.store(true);
  thd_mlp_->join();
  RCLCPP_WARN(this->get_logger(), "Node exit");
}

void roaf3d_node::init() {
  load_param();
  auto lgr = odoba::logger::get_instance();
  lgr->now = [this]() { return this->now().seconds(); };
  lgr->logger_info = [this](std::string msg) {
    RCLCPP_INFO_STREAM(this->get_logger(), msg);
  };
  lgr->logger_warn = [this](std::string msg) {
    RCLCPP_WARN_STREAM(this->get_logger(), msg);
  };
  lgr->logger_debug = [this](std::string msg) {
    RCLCPP_DEBUG_STREAM(this->get_logger(), msg);
  };
  odomp_->init(odom_cfg_);
  if (!prior_map_filepath_.empty() && !prior_map_topic_.empty()) {
    load_prior_map(prior_map_filepath_, prior_map_topic_, odom_cfg_.down_sample_filter_size_surf);
  }
}

void roaf3d_node::decl_param() {
  this->declare_parameter("odoba.max_iteration", 4);
  this->declare_parameter("odoba.parallel_threads_num", 2);
  this->declare_parameter("odoba.down_sample_filter_size_surf", .5);
  this->declare_parameter("odoba.dynamic_downsample_num", 2000);
  this->declare_parameter("odoba.extrinsic_est_en", false);
  this->declare_parameter("odoba.update_local_map_en", true);
  this->declare_parameter("odoba.imu_processor.acc_cov", .1);
  this->declare_parameter("odoba.imu_processor.gyr_cov", .1);
  this->declare_parameter("odoba.imu_processor.b_acc_cov", .0001);
  this->declare_parameter("odoba.imu_processor.b_gyr_cov", .0001);
  this->declare_parameter("odoba.imu_processor.det_range", 300.0f);
  this->declare_parameter("odoba.imu_processor.extrinsic_T",
                          std::vector<double>());
  this->declare_parameter("odoba.imu_processor.extrinsic_R",
                          std::vector<double>());
  this->declare_parameter("odoba.imu_processor.static_grav", false);
  this->declare_parameter("odoba.localmap.neighboor_points_limit", 5);
  this->declare_parameter("odoba.localmap.down_sample_filter_voxel_size", 0.5);
  this->declare_parameter("odoba.localmap.ikdtree.refresh_threshold", 1.5);
  this->declare_parameter("odoba.localmap.ikdtree.localmap_size", 200.0);
  this->declare_parameter("odoba.localmap.ikdtree.det_range", 450.0);
  this->declare_parameter("odoba.localmap.ivox.grid_resolution", 0.5);
  this->declare_parameter("odoba.localmap.ivox.nearby_type", 18);

  this->declare_parameter("common.time_offset_lidar_to_imu", 0.0);
  this->declare_parameter("common.time_sync_en", false);
  this->declare_parameter("common.lidar_type",
                          static_cast<int>(lidar_type_t::livox));
  this->declare_parameter("common.prior_map_bag_path", std::string(""));
  this->declare_parameter("common.prior_map_topic", std::string(""));
}

void roaf3d_node::load_param() {
  std::shared_ptr<odoba::localmap_manager_ikdtree_cfg> lm_cfg(
      new odoba::localmap_manager_ikdtree_cfg);
  std::shared_ptr<odoba::imu_processor_cfg> imu_cfg(
      new odoba::imu_processor_cfg);
  odom_cfg_.localmap_manager = lm_cfg;
  odom_cfg_.imu_processor = imu_cfg;
  this->get_parameter_or("odoba.max_iteration", odom_cfg_.max_iteration, 4);
  this->get_parameter_or("odoba.parallel_threads_num",
                         odom_cfg_.parallel_threads_num, 2);
  this->get_parameter_or("odoba.down_sample_filter_size_surf",
                         odom_cfg_.down_sample_filter_size_surf, .5);
  this->get_parameter_or("odoba.dynamic_downsample_num",
                         odom_cfg_.dynamic_downsample_num, 2000);
  this->get_parameter_or("odoba.extrinsic_est_en", odom_cfg_.extrinsic_est_en,
                         false);
  this->get_parameter_or("odoba.update_local_map_en", odom_cfg_.update_local_map_en,
                         true);
  this->get_parameter_or("odoba.imu_processor.acc_cov", imu_cfg->acc_cov, .1);
  this->get_parameter_or("odoba.imu_processor.gyr_cov", imu_cfg->gyr_cov, .1);
  this->get_parameter_or("odoba.imu_processor.b_acc_cov", imu_cfg->b_acc_cov,
                         .0001);
  this->get_parameter_or("odoba.imu_processor.b_gyr_cov", imu_cfg->b_gyr_cov,
                         .0001);
  this->get_parameter_or("odoba.imu_processor.extrinsic_T",
                         imu_cfg->extrinsic_T, std::vector<double>());
  this->get_parameter_or("odoba.imu_processor.extrinsic_R",
                         imu_cfg->extrinsic_R, std::vector<double>());
  this->get_parameter_or("odoba.imu_processor.static_grav",
                         imu_cfg->static_grav, false);
  this->get_parameter_or("odoba.localmap.neighboor_points_limit",
                         lm_cfg->neighboor_points_limit, 5);
  this->get_parameter_or("odoba.localmap.ikdtree.refresh_threshold",
   lm_cfg->refresh_threshold, 1.5);
  this->get_parameter_or("odoba.localmap.ikdtree.localmap_size",
  lm_cfg->localmap_size, 200.0);
  this->get_parameter_or("odoba.localmap.ikdtree.det_range", lm_cfg->det_range,
  450.0);
  // this->get_parameter_or("odoba.localmap.ivox.nearby_type", lm_cfg->nearby_type,
  //                        18);
  this->get_parameter_or("common.time_offset_lidar_to_imu",
                         timebias_lidar_wrt_imu_, 0.0);
  this->get_parameter_or("common.time_sync_en", is_need_time_sync_, false);
  this->get_parameter_or("common.lidar_type", lidar_type_,
                         static_cast<int>(lidar_type_t::livox));
  
  this->get_parameter_or("common.prior_map_bag_path", prior_map_filepath_,
                         std::string(""));
  this->get_parameter_or("common.prior_map_topic", prior_map_topic_, std::string(""));
}

void roaf3d_node::init_pub_sub() {
  cld_cb_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  imu_cb_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions cld_opt, imu_opt;
  cld_opt.callback_group = cld_cb_group_;
  imu_opt.callback_group = imu_cb_group_;
  switch (static_cast<lidar_type_t>(lidar_type_)) {
  case lidar_type_t::livox:
    lidar_proc_ =
        std::make_unique<livox_processor>(static_cast<rclcpp::Node *>(this));
    sub_lvx_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "sub/livox", rclcpp::SensorDataQoS(),
        [this](const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
          this->lidar_cb(msg);
        },
        cld_opt);
    break;
  case lidar_type_t::ouster:
    lidar_proc_ =
        std::make_unique<ouster_processor>(static_cast<rclcpp::Node *>(this));
    sub_pc2_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "sub/pc2", 5,
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          this->lidar_cb(msg);
        },
        cld_opt);
    break;
  case lidar_type_t::rslidar:
    lidar_proc_ =
        std::make_unique<rslidar_processor>(static_cast<rclcpp::Node *>(this));
    sub_pc2_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "sub/pc2", 5,
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          this->lidar_cb(msg);
        },
        cld_opt);
    break;
  default:
    break;
  }
  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "sub/imu", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { this->imu_cb(msg); },
      imu_opt);
  
#ifdef PUB_FULL_TOPIC
  pub_cld_world_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("out/cld/world", 5);
  pub_cld_body_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("out/cld/body", 5);
  pub_path_ = this->create_publisher<nav_msgs::msg::Path>("out/path", 5);
  tf_odom_to_base_link_ =
      std::make_unique<tf2_ros::TransformBroadcaster>(*this);
#endif

#ifdef PUB_DEBUG
  pub_dbg_ =
      this->create_publisher<std_msgs::msg::Float64MultiArray>("out/debug", 5);
#endif
  
#ifdef PUB_PX4_ROS2
  // pub_px4_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
  //     "/fmu/in/vehicle_visual_odometry", rclcpp::SensorDataQoS());
#else
  pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "out/odom", rclcpp::SensorDataQoS());
#endif
}

odoba::cloud_t::Ptr from_rosbag(std::string filepath, std::string topic,
                                bool is_load_parial_cld) {
  rclcpp::Duration max_interval(std::chrono::seconds(10));
  rosbag2_cpp::Reader reader;
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serialization;
  sensor_msgs::msg::PointCloud2 cloud_msg;
  reader.open(filepath.c_str());
  odoba::cloud_t::Ptr cldp(new odoba::cloud_t);
  bool is_first_msg = true;
  rclcpp::Time first_msg_t;
  while(reader.has_next()) {
    auto msg = reader.read_next();
    if (msg->topic_name != topic) continue;
    rclcpp::SerializedMessage serialized_msg{*msg->serialized_data};
    serialization.deserialize_message(&serialized_msg, &cloud_msg);
    if (is_first_msg) {
      first_msg_t = rclcpp::Time(cloud_msg.header.stamp);
      is_first_msg = false;
    }
    auto interval = rclcpp::Time(cloud_msg.header.stamp) - first_msg_t;
    if (is_load_parial_cld && interval > max_interval) break;
    odoba::cloud_t cloud;
    pcl::fromROSMsg(cloud_msg, cloud);
    *cldp += cloud;
  }
  reader.close();
  return cldp;
}

void roaf3d_node::load_prior_map(std::string filepath, std::string topic,
                                 double filter_size) {
  auto cldp = from_rosbag(filepath, topic, odom_cfg_.update_local_map_en);
  RCLCPP_INFO_STREAM(get_logger(), "load: " << cldp->size()
                                            << " points from " 
                                            << filepath);

  pcl::VoxelGrid<odoba::point_t> downfilter;
  downfilter.setLeafSize(filter_size, filter_size, filter_size);
  downfilter.setInputCloud(cldp);
  downfilter.filter(*cldp);
  odomp_->try_set_local_map(cldp);
}

void roaf3d_node::pub_cld() {
  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(*cld_world_undistort_down_, msg);
  msg.header.frame_id = "odom";
  msg.header.stamp = NSEC_TO_RCLTIME(cur_state_->stamp);
  pub_cld_world_->publish(msg);

  pcl::toROSMsg(*cld_body_undistort_down_, msg);
  msg.header.frame_id = "base_link";
  msg.header.stamp = NSEC_TO_RCLTIME(cur_state_->stamp);
  pub_cld_body_->publish(msg);
}

geometry_msgs::msg::PoseStamped to_pose_msg(odoba::system_state::const_ptr s) {
  geometry_msgs::msg::PoseStamped ret;
  ret.pose.position.x = s->position(0);
  ret.pose.position.y = s->position(1);
  ret.pose.position.z = s->position(2);
  ret.pose.orientation.x = s->orientation.x();
  ret.pose.orientation.y = s->orientation.y();
  ret.pose.orientation.z = s->orientation.z();
  ret.pose.orientation.w = s->orientation.w();
  ret.header.frame_id = "odom";
  ret.header.stamp = NSEC_TO_RCLTIME(s->stamp);
  return ret;
}

geometry_msgs::msg::PoseWithCovarianceStamped
to_pose_cov_msg(odoba::system_state::const_ptr s) {
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.pose.pose = to_pose_msg(s).pose;
  msg.header.frame_id = "odom";
  msg.header.stamp = NSEC_TO_RCLTIME(s->stamp);
  Eigen::Map<Eigen::Matrix<double, 6, 6>> cov_pose(msg.pose.covariance.data());
  //cov_pose = s->cov.block<6, 6>(0, 0);
  return msg;
}

geometry_msgs::msg::TwistWithCovarianceStamped
to_twist_cov_msg(odoba::system_state::const_ptr s) {
  geometry_msgs::msg::TwistWithCovarianceStamped msg;
  msg.twist.twist.linear.x = s->linear_vel[0];
  msg.twist.twist.linear.y = s->linear_vel[1];
  msg.twist.twist.linear.z = s->linear_vel[2];
  msg.twist.twist.angular.x = s->angular_vel[0];
  msg.twist.twist.angular.y = s->angular_vel[1];
  msg.twist.twist.angular.z = s->angular_vel[2];
  msg.header.frame_id = "base_link";
  msg.header.stamp = NSEC_TO_RCLTIME(s->stamp);
  Eigen::Map<Eigen::Matrix<double, 6, 6>> cov_twist(
      msg.twist.covariance.data());
  // cov_twist.block<3, 3>(0, 0) = s->cov.block<3, 3>(12, 12);
  // cov_twist.block<3, 3>(3, 3) = s->cov.block<3, 3>(15, 15);
  return msg;
}

void roaf3d_node::pub_odom() {
  nav_msgs::msg::Odometry msg;
  msg.pose = to_pose_cov_msg(cur_state_).pose;
  msg.twist = to_twist_cov_msg(cur_state_).twist;
  msg.header.frame_id = "odom";
  msg.child_frame_id = "base_link";
  msg.header.stamp = NSEC_TO_RCLTIME(cur_state_->stamp);
  pub_odom_->publish(msg);
}

void roaf3d_node::pub_path() {
  static nav_msgs::msg::Path path;
  static bool is_init = false;
  static auto time_last_pub = cur_state_->stamp;
  if (!is_init) {
    path.poses.reserve(100);
    path.header.frame_id = "odom";
    is_init = true;
  }
  path.poses.push_back(to_pose_msg(cur_state_));
  if (cur_state_->stamp - time_last_pub < 950000000ll) { // 0.95s
    return;
  }
  path.header.stamp = NSEC_TO_RCLTIME(cur_state_->stamp);
  time_last_pub = STAMP_TO_NSEC(path.header.stamp);
  pub_path_->publish(path);
  auto tmp = path.poses.back();
  path.poses.clear();
  path.poses.push_back(tmp);
}

void roaf3d_node::pub_tf() {
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = NSEC_TO_RCLTIME(cur_state_->stamp);
  msg.header.frame_id = "odom";
  msg.child_frame_id = "base_link";
  msg.transform.translation.x = cur_state_->position[0];
  msg.transform.translation.y = cur_state_->position[1];
  msg.transform.translation.z = cur_state_->position[2];
  msg.transform.rotation.w = cur_state_->orientation.w();
  msg.transform.rotation.x = cur_state_->orientation.x();
  msg.transform.rotation.y = cur_state_->orientation.y();
  msg.transform.rotation.z = cur_state_->orientation.z();
  tf_odom_to_base_link_->sendTransform(msg);
}

void roaf3d_node::pub_dbg() {
  std_msgs::msg::Float64MultiArray msg;
  msg.data.reserve(30);
  auto &dbg_info = odomp_->get_debug_info();
  msg.data.push_back(dbg_info.time_ns / 1e6); // 0
  msg.data.push_back(dbg_info.imu.time_ns.process / 1e6); // 1
  msg.data.push_back(dbg_info.imu.time_ns.predict / 1e6); // 2
  msg.data.push_back(dbg_info.imu.time_ns.undistro / 1e6); // 3
  msg.data.push_back(dbg_info.iekf.time_ns / 1e6); // 4 
  msg.data.push_back(dbg_info.iekf.update_num); // 5
  msg.data.push_back(dbg_info.iekf.residuals.back()); // 6
  msg.data.push_back(*std::max_element(dbg_info.iekf.times_ns_cal_norm.begin(), 
                                       dbg_info.iekf.times_ns_cal_norm.end()) /
                     1e6); // 7
  msg.data.push_back(std::accumulate(dbg_info.iekf.times_ns_extract.begin(),
                                     dbg_info.iekf.times_ns_extract.end(), 0) /
                     1e6); // 8
  msg.data.push_back(std::accumulate(dbg_info.iekf.times_ns_cal_h_mat.begin(),
                                     dbg_info.iekf.times_ns_cal_h_mat.end(),
                                     0) /
                     1e6); // 9
  msg.data.push_back(cld_world_undistort_down_->size()); // 10
  msg.data.push_back(dbg_info.localmap.time_add_cld_ns / 1e6); // 11
  auto &residuals = dbg_info.iekf.residuals;
  for (auto &res : dbg_info.iekf.residuals) {
    msg.data.push_back(res);
  }

  for (auto &imu_msg : dbg_info.imu.imu_msgs) {
    RCLCPP_DEBUG_STREAM(get_logger(), imu_msg);
  }

  pub_dbg_->publish(msg);
}

// void roaf3d_node::pub_px4() {
//   const static Eigen::Quaterniond q_flu_frd(0.0, 1.0, 0.0, 0.0);
//   px4_msgs::msg::VehicleOdometry msg;
//   msg.timestamp = get_clock()->now().nanoseconds() * 1e-3;
//   msg.timestamp_sample = cur_state_->stamp * 1e-3;
//   //msg.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
//   //msg.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD;

//   // set position and orientation
//   Eigen::Isometry3d T_localflu_odomflu = Eigen::Isometry3d::Identity();
//   T_localflu_odomflu.translation() = cur_state_->position;
//   T_localflu_odomflu.linear() = cur_state_->orientation.toRotationMatrix();
//   Eigen::Isometry3d T_localfrd_odomfrd =
//       q_flu_frd * T_localflu_odomflu * q_flu_frd;
//   const auto &pos = T_localfrd_odomfrd.translation().cast<float>();
//   const Eigen::Quaternionf q(T_localfrd_odomfrd.linear().cast<float>());
//   msg.position = {pos.x(), pos.y(), pos.z()};
//   msg.q = {q.w(), q.x(), q.y(), q.z()};

//   // set velocity
//   Eigen::Vector3f lvel = (q_flu_frd * cur_state_->linear_vel).cast<float>();
//   Eigen::Vector3f avel = (q_flu_frd * cur_state_->angular_vel).cast<float>();
//   msg.velocity = {lvel[0], lvel[1], lvel[2]};
//   msg.angular_velocity = {avel[0], avel[1], avel[2]};

//   // set variance
//   msg.position_variance = {static_cast<float>(cur_state_->cov(0, 0)),
//                            static_cast<float>(cur_state_->cov(1, 1)),
//                            static_cast<float>(cur_state_->cov(2, 2))};
//   msg.orientation_variance = {static_cast<float>(cur_state_->cov(3, 3)),
//                               static_cast<float>(cur_state_->cov(4, 4)),
//                               static_cast<float>(cur_state_->cov(5, 5))};
//   msg.velocity_variance = {static_cast<float>(cur_state_->cov(12, 12)),
//                            static_cast<float>(cur_state_->cov(13, 13)),
//                            static_cast<float>(cur_state_->cov(14, 14))};
//   pub_px4_->publish(msg);
// }
/* #endregion public & init */

/* #region loop */
void roaf3d_node::mainloop() {
  rclcpp::Rate r(200);
  while (!is_main_loop_shutdown()) {
    r.sleep();
    auto mgp = get_measuregroup_impl();
    if (!odomp_->process(mgp)) {
      continue;
    }
    prv_state_ = cur_state_;
    cur_state_ = odomp_->get_state();
    cld_world_undistort_down_ = odomp_->get_cld_world_sampledown();
    cld_body_undistort_down_ = odomp_->get_cld_body_sampledown();
    
#ifdef PUB_FULL_TOPIC
    pub_cld();
    pub_path();
    pub_tf();
#endif

#ifdef PUB_PX4_ROS2
    // pub_px4();
#else
    pub_odom();
#endif

#ifdef PUB_DEBUG
    pub_dbg();
    RCLCPP_DEBUG_STREAM(get_logger(), cur_state_->str());
#endif
  }
}

void roaf3d_node::publoop() {}
/* #endregion loop */

/* #region callback */
template <typename msg_t> void roaf3d_node::lidar_cb(msg_t msg) {
  if (is_lidar_loopback(msg->header.stamp)) {
    return;
  }
  odoba::cloud_t::Ptr ptr(new odoba::cloud_t());
  lidar_proc_->process(msg, ptr);
  save_msg_lidar(ptr, msg->header.stamp);
  if (is_need_time_sync_)
    soft_sync_lidar_imu();
}

void roaf3d_node::imu_cb(sensor_msgs::msg::Imu::SharedPtr msg) {
  recal_imu_time(msg);
  if (is_imu_loopback(msg->header.stamp)) {
    return;
  }
  save_msg_imu(msg);
}

void roaf3d_node::recal_imu_time(sensor_msgs::msg::Imu::SharedPtr msg) {
  if (is_need_time_sync_ && abs(timediff_lidar_wrt_imu_) > 0.1) {
    msg->header.stamp =
        rclcpp::Duration::from_seconds(timediff_lidar_wrt_imu_) +
        msg->header.stamp;
  }
  msg->header.stamp = rclcpp::Duration::from_seconds(timebias_lidar_wrt_imu_) +
                      msg->header.stamp;
}

bool roaf3d_node::is_imu_loopback(rclcpp::Time ct) {
  bool ret = ct < latest_imu_time_;
  latest_imu_time_.get_clock_type();
  if (ret) {
    RCLCPP_FATAL(get_logger(), "imu loop back!");
  }
  return ret;
}

bool roaf3d_node::is_lidar_loopback(rclcpp::Time ct) {
  bool ret = ct < latest_cld_start_time_;
  if (ret) {
    RCLCPP_FATAL(get_logger(), "lidar loop back!");
  }
  return ret;
}

void roaf3d_node::save_msg_lidar(odoba::cloud_t::Ptr ptr, rclcpp::Time t) {
  if (ptr->size() <= 1) {
    RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), *get_clock(), 500,
        "save_msg_lidar: cld[" << t.seconds() << "] too few points, drop!");
    return;
  }
  {
    std::unique_lock<std::mutex> ugd_clds(mtx_clds);
    clds_.emplace_back(new odoba::point_cloud_msg(ptr, t.nanoseconds()));
    latest_cld_start_time_ = t;
  }
}

void roaf3d_node::save_msg_imu(sensor_msgs::msg::Imu::SharedPtr msg) {
  {
    std::unique_lock<std::mutex> ugd_imus(mtx_imus);
    imus_.push_back(msg);
    latest_imu_time_ = msg->header.stamp;
  }
}

void roaf3d_node::soft_sync_lidar_imu() {
  static bool is_already_synced = false;
  if (is_already_synced)
    return;
  if (is_ready_to_sync()) {
    try_sync_msgs();
    is_already_synced = true;
  }
}

bool roaf3d_node::is_ready_to_sync() {
  std::scoped_lock scgd{mtx_clds, mtx_imus};
  bool ret = !clds_.empty() && !imus_.empty();
  return ret;
}

void roaf3d_node::try_sync_msgs() {
  std::scoped_lock scgd{mtx_clds, mtx_imus};
  if (abs((latest_cld_start_time_ - latest_imu_time_).seconds()) < 1)
    return;
  timediff_lidar_wrt_imu_ =
      (latest_cld_start_time_ - latest_imu_time_).seconds() + 0.1;
  RCLCPP_INFO_STREAM(get_logger(), "soft_sync_lidar_imu: time diff is "
                                       << timediff_lidar_wrt_imu_);
}
/* #endregion callback */

/* #region measure group */
odoba::measure_group::ptr roaf3d_node::get_measuregroup_impl() {
  static int64_t time_scan_mean = 0;
  static int64_t cnt_scan = 0;
  static auto update_time_scan_mean = [&](int64_t scan_time) {
    cnt_scan++;
    time_scan_mean += (scan_time - time_scan_mean) / cnt_scan;
    time_scan_mean = time_scan_mean <= int64_t(1e8) ? time_scan_mean : int64_t(1e8);
  };

  std::scoped_lock scgd{mtx_clds, mtx_imus};
  if (clds_.empty() || imus_.empty()) {
    return nullptr;
  }
  odoba::measure_group::ptr mgp(new odoba::measure_group);
  // add lidar msg
  while (!clds_.empty()) {
    auto ptr = clds_.front();
    if (ptr->cld->size() < 1) {
      RCLCPP_WARN_STREAM(get_logger(), "cld[" << std::setprecision(15)
                                              << ptr->t_start_s()
                                              << "] too few points drop!");
      clds_.pop_front();
      continue;
    }
    if (ptr->t_scan() < 0.5 * time_scan_mean) {
      ptr->t.scan = time_scan_mean;
      ptr->t.stop = ptr->t.start + ptr->t.scan;
    } else {
      update_time_scan_mean(ptr->t_scan());
    }
    mgp->lidar = ptr->cld;
    mgp->t = ptr->t;
    break;
  }
  // chk time
  rclcpp::Time cld_stop_time = NSEC_TO_RCLTIME(mgp->t_stop());
  if (!mgp->lidar || latest_imu_time_ < cld_stop_time) {
    return nullptr;
  }
  // add imu msg
  while (!imus_.empty()) {
    auto ptr = imus_.front();
    if (cld_stop_time < ptr->header.stamp) {
      break;
    }
    mgp->imu.push_back(to_roaf3d(ptr));
    imus_.pop_front();
  }
  clds_.pop_front();
  return mgp;
}
/* #endregion measure group */
