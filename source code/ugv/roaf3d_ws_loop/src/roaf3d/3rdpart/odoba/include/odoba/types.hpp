#pragma once
#define PCL_NO_PRECOMPILE
#include <Eigen/Eigen>
#include <chrono>
#include <deque>
#include <iomanip>
#include <pcl/memory.h>
#include <pcl/pcl_macros.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

struct EIGEN_ALIGN16 oboba_point_type {
  PCL_ADD_POINT4D;
  PCL_ADD_NORMAL4D;
  float intensity;
  float residual;
  uint32_t t; // nanosec
  PCL_MAKE_ALIGNED_OPERATOR_NEW
};

POINT_CLOUD_REGISTER_POINT_STRUCT (
  oboba_point_type,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (float, residual, residual)
  (uint32_t, t, t)
)

namespace odoba {

using point_t = oboba_point_type;
using cloud_t = pcl::PointCloud<point_t>;
using point_vector_t = std::vector<point_t, Eigen::aligned_allocator<point_t>>;

inline std::string nsec2str(int64_t nsec) {
  std::string ret = std::to_string(nsec);
  if (ret.length() < 10) {
    auto len = ret.length();
    std::string tmp{"0.000000000"};
    tmp.replace(11 - len, len, ret);
    ret = tmp;
  } else {
    ret.insert(ret.end() - 9, '.');
  }
  return ret;
}

struct localmap_manager_cfg {
  int neighboor_points_limit;
  virtual ~localmap_manager_cfg(){}
};

struct localmap_manager_ikdtree_cfg : public localmap_manager_cfg {
  double refresh_threshold;
  double localmap_size;
  double det_range;
};

struct localmap_manager_ivox_cfg : public localmap_manager_cfg {
  int nearby_type; // 6, 18, 26
};

struct imu_processor_cfg {
  double acc_cov;
  double gyr_cov;
  double b_acc_cov;
  double b_gyr_cov;
  std::vector<double> extrinsic_T;
  std::vector<double> extrinsic_R;
  bool static_grav;
};

struct odom_cfg {
  int max_iteration;
  int parallel_threads_num;
  double down_sample_filter_size_surf;
  int dynamic_downsample_num;
  bool extrinsic_est_en;
  bool update_local_map_en;
  std::shared_ptr<localmap_manager_cfg> localmap_manager;
  std::shared_ptr<imu_processor_cfg> imu_processor;
};

struct logger {
  using ptr = std::shared_ptr<logger>;
  std::function<double()> now;
  std::function<void(std::string)> logger_info;
  std::function<void(std::string)> logger_warn;
  std::function<void(std::string)> logger_debug;
  static ptr get_instance() {
    static ptr obj(new logger);
    return obj;
  }

private:
  logger() {
    now = []() {
      auto ct = std::chrono::high_resolution_clock::now().time_since_epoch();
      auto nsec =
          std::chrono::duration_cast<std::chrono::nanoseconds>(ct).count();
      return static_cast<int64_t>(nsec) / 1e9;
    };
    logger_info = [this](std::string msg) {
      std::cout << "[" << std::fixed << std::setprecision(9) << this->now()
                << "]"
                << "[INFO] " << msg << std::endl;
    };
    logger_debug = [this](std::string msg) {
      std::cout << "[" << std::fixed << std::setprecision(9) << this->now()
                << "]"
                << "[DEBUG] " << msg << std::endl;
    };
    logger_warn = [this](std::string msg) {
      std::cerr << "[" << std::fixed << std::setprecision(9) << this->now()
                << "]"
                << "[WARN] " << msg << std::endl;
    };
  }
};

struct scan_time {
  int64_t start;
  int64_t scan;
  int64_t stop;
  std::string str() const {
    std::stringstream ss;
    ss << "[" << nsec2str(start) << ", " << nsec2str(scan) << ", "
       << nsec2str(stop) << "]";
    return ss.str();
  }
};

struct point_cloud_msg {
  using ptr = std::shared_ptr<point_cloud_msg>;
  using const_ptr = std::shared_ptr<const point_cloud_msg>;
  cloud_t::Ptr cld;
  scan_time t;
  point_cloud_msg() : cld(nullptr) {}
  point_cloud_msg(cloud_t::Ptr cldp, int64_t nsec) : cld(cldp) {
    t.start = nsec;
    t.scan = static_cast<int64_t>(cldp->back().t);
    t.stop = t.start + t.scan;
  }
  int64_t t_start() const { return t.start; }
  int64_t t_stop() const { return t.stop; }
  int64_t t_scan() const { return t.scan; }
  double t_start_s() const { return t.start / 1e9; }
  double t_stop_s() const { return t.stop / 1e9; }
  double t_scan_s() const { return t.scan / 1e9; }
  std::string str() const {
    std::stringstream ss;
    ss << t.str() << " [" << cld->size() << "]";
    return ss.str();
  }
};

struct imu_msg {
  using ptr = std::shared_ptr<imu_msg>;
  using const_ptr = std::shared_ptr<const imu_msg>;
  int64_t stamp; // nsec
  Eigen::Vector3d acc;
  Eigen::Vector3d gyr;
  std::string str() const {
    std::stringstream ss;
    ss << nsec2str(stamp) << " - " << std::fixed << std::setprecision(9)
       << acc.transpose() << " - " << gyr.transpose();
    return ss.str();
  }
};

struct measure_group {
  using ptr = std::shared_ptr<measure_group>;
  using const_ptr = std::shared_ptr<const measure_group>;
  cloud_t::Ptr lidar;
  scan_time t;
  std::deque<odoba::imu_msg::const_ptr> imu;
  measure_group() : lidar(nullptr), imu(), t() {}
  bool is_ok() const { return lidar && !lidar->empty() && !imu.empty(); }
  int64_t t_start() const { return t.start; }
  int64_t t_stop() const { return t.stop; }
  int64_t t_scan() const { return t.scan; }
  double t_start_s() const { return t.start / 1e9; }
  double t_stop_s() const { return t.stop / 1e9; }
  double t_scan_s() const { return t.scan / 1e9; }
  std::string str() const {
    std::stringstream ss;
    ss << t.str();
    if (lidar) {
      ss << " [cld size: " << lidar->size() << "]";
    } else {
      ss << " [no cld msg]";
    }
    ss << " [imu sz: " << imu.size() << "]";
    return ss.str();
  }
};

struct system_state {
  using ptr = std::shared_ptr<system_state>;
  using const_ptr = std::shared_ptr<const system_state>;
  int64_t stamp = 0;
  bool is_init_local_map = false;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d linear_vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_vel = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 23, 23> cov = Eigen::Matrix<double, 23, 23>::Identity();
  std::string str() const {
    std::stringstream ss;
    ss << "[" << nsec2str(stamp) << "] [pos: " << position.transpose()
       << "] [ori: " << orientation << "] [vel: " << linear_vel.transpose()
       << "] [gyr: " << angular_vel.transpose() << "]";
    return ss.str();
  }
};

struct debug_info_imu_processor {
  struct {
    int64_t process{0};
    int64_t predict{0};
    int64_t undistro{0};
  } time_ns;
  std::vector<std::string> imu_msgs{20};
  void clear() { imu_msgs.clear(); }
};

struct debug_info_localmap {
  int64_t time_add_cld_ns;
  
};

struct debug_info_iekf {
  int update_num;
  int64_t time_ns;
  std::vector<double> residuals;
  std::vector<int64_t> times_ns_cal_norm;
  std::vector<int64_t> times_ns_extract;
  std::vector<int64_t> times_ns_cal_h_mat;
  void clear() { 
    update_num = 0;
    residuals.clear();
    times_ns_cal_h_mat.clear();
    times_ns_cal_norm.clear();
    times_ns_extract.clear();
  }
};

struct debug_info {
  int64_t time_ns; // total process time per frame
  debug_info_imu_processor imu;
  debug_info_localmap localmap;
  debug_info_iekf iekf;
};
}; // namespace odoba
