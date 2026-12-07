#pragma once

#include <any>
#include "odoba/types.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rclcpp {
class Node;
};

class lidar_processor {
public:
  using ptr = std::shared_ptr<lidar_processor>;
  using const_ptr = std::shared_ptr<const lidar_processor>;
  lidar_processor() = delete;
  lidar_processor(rclcpp::Node *node)
      : ndp_(node), cldp_full_(new odoba::cloud_t) {}
  virtual ~lidar_processor() {}
  virtual void load_param() {
    double closest_distance;
    ndp_->get_parameter("lidar_processor.closest_distance", closest_distance);
    ndp_->get_parameter("lidar_processor.point_filter_num", point_filter_num_);
    square_closest_distance_ = closest_distance * closest_distance;
    RCLCPP_INFO_STREAM(ndp_->get_logger(),
                       "lidar_processor param: " << closest_distance);
  }
  virtual void process(std::any msg, odoba::cloud_t::Ptr cldp_out) = 0;

protected:
  virtual void declare_param() {
    ndp_->declare_parameter("lidar_processor.closest_distance", 0.01);
    ndp_->declare_parameter("lidar_processor.point_filter_num", 1);
  }
  template <typename point_type> double square_len(const point_type &p) {
    return p.x * p.x + p.y * p.y + p.z * p.z;
  }
  template <typename PointT>
  bool is_point_too_close(const PointT &p_cur, const PointT &p_prv) {
    return ((abs(p_cur.x - p_prv.x) <= 1e-7) &&
            (abs(p_cur.y - p_prv.y) <= 1e-7) &&
            (abs(p_cur.z - p_prv.z) <= 1e-7)) ||
           square_len(p_cur) <= square_closest_distance_;
  }

protected:
  rclcpp::Node *ndp_;
  double square_closest_distance_;
  int point_filter_num_;
  odoba::cloud_t::Ptr cldp_full_;
};

#include "livox_ros_driver2/msg/custom_msg.hpp"
class livox_processor final : public lidar_processor {
public:
  using ptr = std::shared_ptr<livox_processor>;
  using const_ptr = std::shared_ptr<const livox_processor>;
  livox_processor(rclcpp::Node *node) : lidar_processor(node) {
    declare_param();
    load_param();
  }
  ~livox_processor() override {}
  void process(std::any msg, odoba::cloud_t::Ptr cldp_out) override {
    auto lvx_msg =
        std::any_cast<const livox_ros_driver2::msg::CustomMsg::SharedPtr>(msg);
    cldp_out->reserve(lvx_msg->point_num);
    cldp_full_->resize(lvx_msg->point_num);
    for (int i = 0; i < lvx_msg->point_num; i++) {
      const auto &p_in = lvx_msg->points[i];
      auto &p_out = cldp_full_->at(i);
      p_out.x = p_in.x;
      p_out.y = p_in.y;
      p_out.z = p_in.z;
      p_out.intensity = p_in.reflectivity;
      p_out.t = p_in.offset_time;
      if (i > 0 && !is_point_too_close(p_out, cldp_full_->at(i - 1)) &&
          is_echo_bit_ok(p_in) && i % point_filter_num_ == 0) {
        cldp_out->emplace_back(p_out);
      }
    }
  }

private:
  bool is_echo_bit_ok(const livox_ros_driver2::msg::CustomPoint &p) {
    // 仅接受三种置信度最高的数据
    // chrome-extension://cdonnmffkdaoajfknoeeecmchibpmkmg/assets/pdf/web/viewer.html?file=https%3A%2F%2Fterra-1-g.djicdn.com%2F65c028cd298f4669a7f0e40e50ba1131%2FDownload%2FLivox_Mid-360_User_Manual_CHS.pdf
    return (p.tag & 0x30) == 0x00 || (p.tag & 0x0C) == 0x00 ||
           (p.tag & 0x03) == 0x00;
  }
};

#include "os_point.hpp"
class ouster_processor final : public lidar_processor {
public:
  using ptr = std::shared_ptr<ouster_processor>;
  using const_ptr = std::shared_ptr<const ouster_processor>;
  ouster_processor(rclcpp::Node *node) : lidar_processor(node) {
    declare_param();
    load_param();
  }
  ~ouster_processor() override {}
  void process(std::any msg, odoba::cloud_t::Ptr cldp_out) override {
    auto ost_msg =
        std::any_cast<const sensor_msgs::msg::PointCloud2::SharedPtr>(msg);
    pcl::PointCloud<extern_point_type::ouster> cld;
    pcl::fromROSMsg(*ost_msg, cld);
    cldp_out->reserve(cld.size());
    cldp_full_->resize(cld.size());
    for (int i = 0; i < cld.size() - 1; i++) {
      const auto &p_cur = cld.at(i);
      auto &p_out = cldp_full_->at(i);
      p_out.x = p_cur.x;
      p_out.y = p_cur.y;
      p_out.z = p_cur.z;
      p_out.normal_x = p_out.normal_y = p_out.normal_z = 0;
      p_out.intensity = p_cur.intensity;
      p_out.t = p_cur.t;
      if (i > 0 && !is_point_too_close(p_out, cldp_full_->at(i - 1)) &&
          i % point_filter_num_ == 0) {
        cldp_out->push_back(p_out);
      }
    }
  }
};

class rslidar_processor final : public lidar_processor {
public:
  using ptr = std::shared_ptr<rslidar_processor>;
  using const_ptr = std::shared_ptr<const rslidar_processor>;
  rslidar_processor(rclcpp::Node *node) : lidar_processor(node) {
    declare_param();
    load_param();
  }
  ~rslidar_processor() override {}
  void process(std::any msg, odoba::cloud_t::Ptr cldp_out) override {
    auto rs_msg =
        std::any_cast<const sensor_msgs::msg::PointCloud2::SharedPtr>(msg);
    pcl::PointCloud<extern_point_type::rslidar> cld;
    pcl::fromROSMsg(*rs_msg, cld);
    cldp_out->reserve(cld.size());
    cldp_full_->resize(cld.size());
    for (int i = 0; i < cld.size() - 1; i++) {
      const auto &p_cur = cld.at(i);
      auto &p_out = cldp_full_->at(i);
      p_out.x = p_cur.x;
      p_out.y = p_cur.y;
      p_out.z = p_cur.z;
      p_out.normal_x = p_out.normal_y = p_out.normal_z = 0;
      p_out.intensity = p_cur.intensity;
      p_out.t = p_cur.timestamp;
      if (i > 0 && !is_point_too_close(p_out, cldp_full_->at(i - 1)) &&
          i % point_filter_num_ == 0) {
        cldp_out->push_back(p_out);
      }
    }
  }
};