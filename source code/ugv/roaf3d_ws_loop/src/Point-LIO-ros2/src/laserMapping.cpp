// #include <so3_math.h>
#include "common_lib.h"
#include <malloc.h>
#include <nav_msgs/msg/detail/path__struct.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/detail/point_cloud2__struct.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <cstdlib>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <tf2/transform_datatypes.h>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "parameters.h"
#include "Estimator.h"
#include <rosbag2_cpp/reader.hpp>
using namespace std;

#define MAXN            (720000)
#define PUBFRAME_PERIOD (20)

const float MOV_THRESHOLD = 1.5f;
mutex mtx_buffer;
condition_variable sig_buffer;
string root_dir = ROOT_DIR;
int feats_down_size = 0, time_log_counter = 0, scan_count = 0, publish_count = 0, SolvedPointNum;

int frame_ct = 0;
double time_update_last = 0.0, time_current = 0.0, time_predict_last_const = 0.0, t_last = 0.0;
double sensor_timestamp;
shared_ptr<ImuProcess> p_imu(new ImuProcess());
bool init_map = false, flg_first_scan = true;
PointCloudXYZI::Ptr  ptr_con(new PointCloudXYZI());
// Time Log Variables
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, propag_time = 0, update_time = 0;

double lose_lidar_time=0.0;

bool   lidar_pushed = false, flg_reset = false, flg_exit = false;
vector<BoxPointType> cub_needrm;

deque<PointCloudXYZI::Ptr>  lidar_buffer;
deque<double>               time_buffer;
std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_deque;

// surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
PointCloudXYZI::Ptr pri_map(new PointCloudXYZI());
PointCloudXYZI::Ptr pri_map_filtered(new PointCloudXYZI());
int relo_init_cnt = 0;
std::atomic<bool> ugv_map_init(false);
PointCloudXYZI::Ptr first_pc_relo(new PointCloudXYZI());
std::deque<PointCloudXYZI::Ptr> depth_feats_world;
PointCloudXYZI::Ptr map_wait_pub(new PointCloudXYZI());
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> dynamic_downSizeFilter;
pcl::VoxelGrid<PointType> downSizeFilterPriMap;

V3D euler_cur;

MeasureGroup Measures;

sensor_msgs::msg::Imu imu_last, imu_next;
sensor_msgs::msg::Imu::ConstSharedPtr imu_last_ptr;
nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;

auto logger = rclcpp::get_logger("laserMapping");
FILE *fp_odom;

void load_pri_map_pcd(const std::string &pcd_dir, PointCloudXYZI::Ptr map)
{   
  if (!std::filesystem::exists(pcd_dir)) {
        std::cerr << "File does not exist: " << pcd_dir << std::endl;
        return;
    }
    if (pcl::io::loadPCDFile<PointType>(pcd_dir, *map) == -1) {
        PCL_ERROR("Couldn't read file %s \n", pcd_dir.c_str());
        return;
    }
}

void load_pri_map_bag(const std::string &bag_dir, PointCloudXYZI::Ptr map, const std::string &topic, bool  is_load_parial_cld)
{
  if (!std::filesystem::exists(bag_dir)) {
        std::cerr << "File does not exist: " << bag_dir << std::endl;
        return;
  }
  std::cout<< "is loading pri map"<<endl;
  rclcpp::Duration max_interval(std::chrono::seconds(10));
  rosbag2_cpp::Reader reader;
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serialization;
  sensor_msgs::msg::PointCloud2 cloud_msg;
  reader.open(bag_dir.c_str());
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
    PointCloudXYZI cloud;
    pcl::fromROSMsg(cloud_msg, cloud);
    *map += cloud;
  }
  reader.close();
}

void dynamic_downsample(PointCloudXYZI::Ptr cldp) {
  if (dynamic_downsample_num < 10 ||
      int(cldp->size()) < dynamic_downsample_num)
    return;
  
  //double targetleaf = filter_size_surf_min * std::pow(static_cast<double>(cldp->size()) / dynamic_downsample_num, 0.95);
  float targetleaf = filter_size_surf_min * static_cast<float>(cldp->size()) / dynamic_downsample_num;
  dynamic_downSizeFilter.setLeafSize(targetleaf, targetleaf, targetleaf);
  dynamic_downSizeFilter.setInputCloud(cldp);
  dynamic_downSizeFilter.filter(*cldp);
  // if (cldp->size() > dynamic_downsample_num) {
  //   double ratio = double(dynamic_downsample_num) / cldp->size();
  //   PointCloudXYZI::Ptr tmp{new PointCloudXYZI};
  //   tmp->reserve(cldp->size() * ratio + 1);
  //   tmp->swap(*cldp);
  //   for (size_t i = 0; i < tmp->size(); i++) {
  //     if (double(std::rand()) / RAND_MAX > ratio)
  //       continue;
  //     cldp->push_back(tmp->at(i));
  //   }
  // }
}

void SigHandle(int sig) {
  flg_exit = true;
  RCLCPP_WARN(logger, "catch sig %d", sig);
  sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang;
    if (!use_imu_as_input)
    {
        rot_ang = SO3ToEuler(kf_output.x_.rot);
    }
    else
    {
        rot_ang = SO3ToEuler(kf_input.x_.rot);
    }
    
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    if (use_imu_as_input)
    {
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2)); // Pos  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2)); // Vel  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));    // Bias_g  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));    // Bias_a  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1), kf_input.x_.gravity(2)); // Bias_a  
    }
    else
    {
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2)); // Pos  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2)); // Vel  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));    // Bias_g  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));    // Bias_a  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1), kf_output.x_.gravity(2)); // Bias_a  
    }
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyLidarToIMU(PointType const *const pi, PointType *const po) {
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu;
  if (extrinsic_est_en) {
    if (!use_imu_as_input) {
      p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
    } else {
      p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
    }
  } else {
    p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
  }
  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

int points_cache_size = 0;

void points_cache_collect() // seems for debug
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    points_cache_size = points_history.size();
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.shrink_to_fit();

    V3D pos_LiD;
    if (use_imu_as_input)
    {
        pos_LiD = kf_input.x_.pos + kf_input.x_.rot * Lidar_T_wrt_IMU;
    }
    else
    {
        pos_LiD = kf_output.x_.pos + kf_output.x_.rot * Lidar_T_wrt_IMU;
    }
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.emplace_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.emplace_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
}

void ugv_map_cbk(const sensor_msgs::msg::PointCloud2::SharedPtr &msg){
  static int cnt = 0;
  if(!use_ugv_map || cnt > 10){
    return;
  }else{
    cnt++;
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    pcl::fromROSMsg(*msg, *cloud);
    *pri_map += *cloud;
    if(cnt > 10){
      ugv_map_init.store(true);
      cout << "ugv map init done!" << endl;
    }
  }
} 
void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) 
{
  mtx_buffer.lock();
  scan_count ++;
  double preprocess_start_time = omp_get_wtime();
  if (rclcpp::Time(msg->header.stamp).seconds() < last_timestamp_lidar)
  {
    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "lidar loop back, clear buffer");
    //lidar_buffer.shrink_to_fit();

    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }

  last_timestamp_lidar = rclcpp::Time(msg->header.stamp).seconds();
  
  PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
  PointCloudXYZI::Ptr  ptr_div(new PointCloudXYZI());
  double time_div = rclcpp::Time(msg->header.stamp).seconds();
  p_pre->process(msg, ptr);
  if (cut_frame)
  {
    sort(ptr->points.begin(), ptr->points.end(), time_list);

    for (int i = 0; i < ptr->size(); i++)
    {
      ptr_div->push_back(ptr->points[i]);
      // cout << "check time:" << ptr->points[i].curvature << endl;
      if (ptr->points[i].curvature / double(1000) + rclcpp::Time(msg->header.stamp).seconds() - time_div > cut_frame_time_interval)
      {
          if(ptr_div->size() < 1) continue;
          PointCloudXYZI::Ptr  ptr_div_i(new PointCloudXYZI());
          *ptr_div_i = *ptr_div;
          lidar_buffer.push_back(ptr_div_i);
          time_buffer.push_back(time_div);
          time_div += ptr->points[i].curvature / double(1000);
          ptr_div->clear();
      }
    }
    if (!ptr_div->empty())
    {
        lidar_buffer.push_back(ptr_div);
        // ptr_div->clear();
        time_buffer.push_back(time_div);
    }
  }
  else if (con_frame)
  {
    if (frame_ct == 0)
    {
        time_con = last_timestamp_lidar; //rclcpp::Time(msg->header.stamp).seconds();
    }
    if (frame_ct < con_frame_num)
    {
      for (int i = 0; i < ptr->size(); i++)
      {
          ptr->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
          ptr_con->push_back(ptr->points[i]);
      }
      frame_ct ++;
    }
    else
    {
      PointCloudXYZI::Ptr  ptr_con_i(new PointCloudXYZI());
      *ptr_con_i = *ptr_con;
      lidar_buffer.push_back(ptr_con_i);
      double time_con_i = time_con;
      time_buffer.push_back(time_con_i);
      ptr_con->clear();
      frame_ct = 0;
    }
  }
    else
    { 
      lidar_buffer.emplace_back(ptr);
      time_buffer.emplace_back(rclcpp::Time(msg->header.stamp).seconds());
    }
  s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg) 
{
  mtx_buffer.lock();
  double preprocess_start_time = omp_get_wtime();
  scan_count ++;
  if (rclcpp::Time(msg->header.stamp).seconds() < last_timestamp_lidar)
  {
      RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "lidar loop back, clear buffer");

      mtx_buffer.unlock();
      sig_buffer.notify_all();
      return;
  }

  last_timestamp_lidar = rclcpp::Time(msg->header.stamp).seconds();    

  PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
  PointCloudXYZI::Ptr  ptr_div(new PointCloudXYZI());
  p_pre->process(msg, ptr);
  double time_div = rclcpp::Time(msg->header.stamp).seconds();
  if (cut_frame)
  {
    sort(ptr->points.begin(), ptr->points.end(), time_list);

    for (int i = 0; i < ptr->size(); i++)
    {
      ptr_div->push_back(ptr->points[i]);
      if (ptr->points[i].curvature / double(1000) + rclcpp::Time(msg->header.stamp).seconds() - time_div > cut_frame_time_interval)
      {
        if(ptr_div->size() < 1) continue;
        PointCloudXYZI::Ptr  ptr_div_i(new PointCloudXYZI());
        // cout << "ptr div num:" << ptr_div->size() << endl;
        *ptr_div_i = *ptr_div;
        // cout << "ptr div i num:" << ptr_div_i->size() << endl;
        lidar_buffer.push_back(ptr_div_i);
        time_buffer.push_back(time_div);
        time_div += ptr->points[i].curvature / double(1000);
        ptr_div->clear();
      }
    }
    if (!ptr_div->empty())
    {
        lidar_buffer.push_back(ptr_div);
        // ptr_div->clear();
        time_buffer.push_back(time_div);
    }
  }
  else if (con_frame)
  {
    if (frame_ct == 0)
    {
        time_con = last_timestamp_lidar; //rclcpp::Time(msg->header.stamp).seconds();
    }
    if (frame_ct < con_frame_num)
    {
        for (int i = 0; i < ptr->size(); i++)
        {
            ptr->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
            ptr_con->push_back(ptr->points[i]);
        }
        frame_ct ++;
    }
    else
    {
        PointCloudXYZI::Ptr  ptr_con_i(new PointCloudXYZI());
        *ptr_con_i = *ptr_con;
        double time_con_i = time_con;
        lidar_buffer.push_back(ptr_con_i);
        time_buffer.push_back(time_con_i);
        ptr_con->clear();
        frame_ct = 0;
    }
  }
  else
  {
    lidar_buffer.emplace_back(ptr);
    time_buffer.emplace_back(rclcpp::Time(msg->header.stamp).seconds());
  }
  s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in) 
{
  publish_count ++;
  sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));

  msg->header.stamp = get_ros_time(get_time_sec(msg_in->header.stamp) - time_diff_lidar_to_imu);
  double timestamp = get_time_sec(msg->header.stamp);

  mtx_buffer.lock();

  if (timestamp < last_timestamp_imu)
  {
    RCLCPP_ERROR(rclcpp::get_logger("li_initialization"), "imu loop back, clear deque");
    // imu_deque.shrink_to_fit();
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }
  imu_deque.emplace_back(msg);
  last_timestamp_imu = timestamp;
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

bool sync_packages (MeasureGroup &meas)
{
  if (!imu_en)
  {
    if (!lidar_buffer.empty())
    {
      meas.lidar = lidar_buffer.front();
      meas.lidar_beg_time = time_buffer.front();
      time_buffer.pop_front();
      lidar_buffer.pop_front();
      if(meas.lidar->points.size() > 0) 
        lose_lidar_time = omp_get_wtime();
      if(omp_get_wtime() - lose_lidar_time > 0.1)
      {
        cout << "lose lidar" << std::endl;
        return false;
      }
      double end_time = meas.lidar->points.back().curvature;
      for (auto pt: meas.lidar->points)
      {
        if (pt.curvature > end_time)
        {
          end_time = pt.curvature;
        }
      }
      lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
      meas.lidar_last_time = lidar_end_time;
      return true;
    }        
    return false;
  }

  if (lidar_buffer.empty() || imu_deque.empty())
  {
    return false;
  }

  /*** push a lidar scan ***/
  if(!lidar_pushed)
  {
    meas.lidar = lidar_buffer.front();
    if(meas.lidar->points.size() > 0) 
      lose_lidar_time = omp_get_wtime();
    if(omp_get_wtime() - lose_lidar_time >= 0.1)
    {
      cout << "lose lidar" << std::endl;
    }
    if(meas.lidar->points.size() < 1) 
    {
      lidar_buffer.pop_front();
      time_buffer.pop_front();
      return false;
    }
    meas.lidar_beg_time = time_buffer.front();
    double end_time = meas.lidar->points.back().curvature;
    for (auto pt: meas.lidar->points)
    {
      if (pt.curvature > end_time)
      {
        end_time = pt.curvature;
      }
    }
    lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
    
    meas.lidar_last_time = lidar_end_time;
    lidar_pushed = true;
  }

  if (last_timestamp_imu < lidar_end_time)
  {
    return false;
  }
  
  if (p_imu->imu_need_init_)
  {
    double imu_time = rclcpp::Time(imu_deque.front()->header.stamp).seconds();//rclcpp::Time(imu_deque.front()->header.stamp).seconds()
    meas.imu.shrink_to_fit();
    while ((!imu_deque.empty()) && (imu_time < lidar_end_time))
    {
      imu_time = rclcpp::Time(imu_deque.front()->header.stamp).seconds(); 
      if(imu_time > lidar_end_time) break;
      meas.imu.emplace_back(imu_deque.front());
      imu_last = imu_next;
      imu_last_ptr = imu_deque.front();
      imu_next = *(imu_deque.front());
      imu_deque.pop_front();
    }
  }
  else if(!init_map)
  {
    double imu_time = rclcpp::Time(imu_deque.front()->header.stamp).seconds();
    meas.imu.shrink_to_fit();
    meas.imu.emplace_back(imu_last_ptr);

    while ((!imu_deque.empty()) && (imu_time < lidar_end_time))
    {
      imu_time = rclcpp::Time(imu_deque.front()->header.stamp).seconds(); 
      if(imu_time > lidar_end_time) break;
      meas.imu.emplace_back(imu_deque.front());
      imu_last = imu_next;
      imu_last_ptr = imu_deque.front();
      imu_next = *(imu_deque.front());
      imu_deque.pop_front();
    }
  }

  lidar_buffer.pop_front();
  time_buffer.pop_front();
  lidar_pushed = false;
  return true;
}

int process_increments = 0;
void map_incremental()
{
  if(!update_local_map_en){
    return;
  }else if(relo_init_cnt < 50){
    relo_init_cnt++;
    return;
  }
  PointVector PointToAdd;
  PointVector PointNoNeedDownsample;
  PointToAdd.reserve(feats_down_size);
  PointNoNeedDownsample.reserve(feats_down_size);
  
  for(int i = 0; i < feats_down_size; i++)
  {
      /* No points found within the given threshold of nearest search*/
      if (Nearest_Points[i].empty()){
          
          PointNoNeedDownsample.emplace_back(feats_down_world->points[i]);
          map_wait_pub->points.emplace_back(feats_down_world->points[i]);
          continue;          
      }      
      /* decide if need add to map */
      
      if (!Nearest_Points[i].empty())
      {
          const PointVector &points_near = Nearest_Points[i];
          bool need_add = true;
          BoxPointType Box_of_Point;
          PointType downsample_result, mid_point; 
          mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
          mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
          mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
          /* If the nearest points is definitely outside the downsample box */
          if (fabs(points_near[0].x - mid_point.x) > 1.732 * filter_size_map_min || fabs(points_near[0].y - mid_point.y) > 1.732 * filter_size_map_min || fabs(points_near[0].z - mid_point.z) > 1.732 * filter_size_map_min){
              PointNoNeedDownsample.emplace_back(feats_down_world->points[i]);
              map_wait_pub->points.emplace_back(feats_down_world->points[i]);
              continue;
          }
          /* Check if there is a point already in the downsample box and closer to the center point */
          float dist  = calc_dist<float>(feats_down_world->points[i],mid_point);
          for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
          {
              if (points_near.size() < NUM_MATCH_POINTS) break;
              /* Those points which are outside the downsample box should not be considered. */
              if (fabs(points_near[readd_i].x - mid_point.x) > 0.5 * filter_size_map_min || fabs(points_near[readd_i].y - mid_point.y) > 0.5 * filter_size_map_min || fabs(points_near[readd_i].z - mid_point.z) > 0.5 * filter_size_map_min) {
                  continue;                    
              }
              if (calc_dist<float>(points_near[readd_i], mid_point) < dist)
              {
                  need_add = false;
                  break;
              }
          }
          if (need_add) PointToAdd.emplace_back(feats_down_world->points[i]);
      }
      else
      {
          PointToAdd.emplace_back(feats_down_world->points[i]);
      }
  }
  ikdtree.Add_Points(PointNoNeedDownsample, false);
}

void publish_init_kdtree(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFullRes) 
{
  int size_init_ikdtree = ikdtree.size();
  PointCloudXYZI::Ptr   laserCloudInit(new PointCloudXYZI(size_init_ikdtree, 1));

  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  PointVector ().swap(ikdtree.PCL_Storage);
  ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                
  laserCloudInit->points = ikdtree.PCL_Storage;
  pcl::toROSMsg(*laserCloudInit, laserCloudmsg);

  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "odom_ugv";
  pubLaserCloudFullRes->publish(laserCloudmsg);

}

Eigen::Vector3d Quaterniond2EulerAngles(Eigen::Quaterniond q) {
    Eigen::Vector3d angles;

    // roll (x-axis rotation)
    double sinr_cosp = 2 * (q.w() * q.x() + q.y() * q.z());
    double cosr_cosp = 1 - 2 * (q.x() * q.x() + q.y() * q.y());
    angles(2) = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = 2 * (q.w() * q.y() - q.z() * q.x());
    if (std::abs(sinp) >= 1)
        angles(1) = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
    else
        angles(1) = std::asin(sinp);

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (q.w() * q.z() + q.x() * q.y());
    double cosy_cosp = 1 - 2 * (q.y() * q.y() + q.z() * q.z());
    angles(0) = std::atan2(siny_cosp, cosy_cosp);

    return angles;
}

void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr  &pubLaserCloudFullRes) 
{
  // if(pri_map_filtered->size()>0 && relo_init_cnt < 30){
  //   return;
  // }
  if (scan_pub_en) 
  {
    PointCloudXYZI::Ptr laserCloudFullRes(feats_down_body);
    int size = laserCloudFullRes->points.size();

    PointCloudXYZI::Ptr   laserCloudWorld(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++) 
    {
      laserCloudWorld->points[i].x = feats_down_world->points[i].x;
      laserCloudWorld->points[i].y = feats_down_world->points[i].y;
      laserCloudWorld->points[i].z = feats_down_world->points[i].z;
      laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity; // feats_down_world->points[i].y; //
    }
    /*追加两个点代表本帧地图的位姿*/
        // PointType xyz,rpy;
        // xyz.x=kf_input.x_.pos(0);
        // xyz.y=kf_input.x_.pos(1);
        // xyz.z=kf_input.x_.pos(2);

        // //Eigen::Quaterniond eigenQuaternion( kf_input.x_.rot.coeffs()[3],  kf_input.x_.rot.coeffs()[0],  kf_input.x_.rot.coeffs()[1],  kf_input.x_.rot.coeffs()[2]);
        // //Eigen::Vector3d euler = eigenQuaternion.toRotationMatrix().eulerAngles(0, 1, 2);
        // Eigen::Quaterniond rot= kf_input.x_.rot;
        // Eigen::Vector3d euler = Quaterniond2EulerAngles(rot);
        // rpy.x=euler[2];
        // rpy.y=euler[1];
        // rpy.z=euler[0];
        // laserCloudWorld->push_back(xyz);
        // laserCloudWorld->push_back(rpy);
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);

    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "odom_ugv";
    pubLaserCloudFullRes->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
  }

  /**************** save map ****************/
  /* 1. make sure you have enough memories
     2. noted that pcd save will influence the real-time performences **/
  if (pcd_save_en) 
  {
    int size = feats_down_world->points.size();
    PointCloudXYZI::Ptr   laserCloudWorld(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++) 
    {
      laserCloudWorld->points[i].x = feats_down_world->points[i].x;
      laserCloudWorld->points[i].y = feats_down_world->points[i].y;
      laserCloudWorld->points[i].z = feats_down_world->points[i].z;
      laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
    }

    *pcl_wait_save += *laserCloudWorld;

    static int scan_wait_num = 0;
    scan_wait_num ++;
    if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval) 
    {
      pcd_index ++;
      string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
      pcl::PCDWriter pcd_writer;
      cout << "current scan saved to /PCD/" << all_points_dir << endl;
      pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
      pcl_wait_save->clear();
      scan_wait_num = 0;
    }
  }
}

void publish_frame_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull_map) 
{
  PointCloudXYZI::Ptr laserCloudMap(map_wait_pub);

  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*laserCloudMap, laserCloudmsg);
  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "odom_ugv";
  pubLaserCloudFull_map->publish(laserCloudmsg);
  map_wait_pub->clear();
}

void publish_frame_body(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull_body) 
{
  int size = feats_down_world->points.size();
  PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++) 
  {
    pointWorldToBody(&feats_down_world->points[i], &laserCloudIMUBody->points[i]);
  }

  // for (int i = 0; i < size; i++) 
  // {
  //   pointBodyLidarToIMU(&feats_undistort->points[i], \
  //                       &laserCloudIMUBody->points[i]);
  // }
   /*追加两个点代表本帧地图的位姿*/
        // PointType xyz,rpy;
        // xyz.x=kf_input.x_.pos(0);
        // xyz.y=kf_input.x_.pos(1);
        // xyz.z=kf_input.x_.pos(2);

        // Eigen::Quaterniond rot;
        // rot.w()=kf_input.x_.rot.coeffs()[3];
        // rot.x()=kf_input.x_.rot.coeffs()[0];
        // rot.y()=kf_input.x_.rot.coeffs()[1];
        // rot.z()=kf_input.x_.rot.coeffs()[2];
        // Eigen::Vector3d euler = Quaterniond2EulerAngles(rot);
        // rpy.x=euler[2];
        // rpy.y=euler[1];
        // rpy.z=euler[0];
        // laserCloudIMUBody->push_back(xyz);
        // laserCloudIMUBody->push_back(rpy);

  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "body_ugv";
  pubLaserCloudFull_body->publish(laserCloudmsg);
  publish_count -= PUBFRAME_PERIOD;
}

template <typename T> 
void set_posestamp(T & out) 
{
  if (!use_imu_as_input) {
    out.position.x = kf_output.x_.pos(0);
    out.position.y = kf_output.x_.pos(1);
    out.position.z = kf_output.x_.pos(2);
    Eigen::Quaterniond q(kf_output.x_.rot);
    out.orientation.x = q.coeffs()[0];
    out.orientation.y = q.coeffs()[1];
    out.orientation.z = q.coeffs()[2];
    out.orientation.w = q.coeffs()[3];
  } 
  else 
  {
    out.position.x = kf_input.x_.pos(0);
    out.position.y = kf_input.x_.pos(1);
    out.position.z = kf_input.x_.pos(2);
    Eigen::Quaterniond q(kf_input.x_.rot);
    out.orientation.x = q.coeffs()[0];
    out.orientation.y = q.coeffs()[1];
    out.orientation.z = q.coeffs()[2];
    out.orientation.w = q.coeffs()[3];
  }
}
void set_pose_cov(nav_msgs::msg::Odometry & out) 
{
  Eigen::Map<Eigen::Matrix<double, 6, 6>> cov_pose(out.pose.covariance.data());
  if(!use_imu_as_input)
    cov_pose = kf_output.get_P().block<6, 6>(0, 0);
  else
    cov_pose = kf_input.get_P().block<6, 6>(0, 0);
}
template <typename T> 
void set_vel(T & out)
{
  Eigen::Vector3d linear_vel_body = Eigen::Vector3d::Zero();
  Eigen::Vector3d omg_bg = Eigen::Vector3d::Zero();
  Eigen::Map<Eigen::Matrix<double, 6, 6>> cov_twist(out.covariance.data());
  if (!use_imu_as_input)
  {
    //Eigen::Quaterniond q = kf_output.x_.rot.conjugate();
    linear_vel_body = kf_output.x_.vel;// to body frame
    omg_bg = kf_output.x_.bg;
    // out.angular.x = kf_output.x_.omg[0];
    // out.angular.y = kf_output.x_.omg[1];
    // out.angular.z = kf_output.x_.omg[2];
    //cov_twist.block<3, 3>(0, 0) = q * kf_output.get_P().block<3, 3>(12, 12) * kf_output.x_.rot;// rotate cov_vel to body frame
    cov_twist.block<3, 3>(0, 0) = kf_output.get_P().block<3, 3>(12, 12);
    cov_twist.block<3, 3>(3, 3) = kf_output.get_P().block<3, 3>(15, 15);
  }
  else{
    //Eigen::Quaterniond q = kf_input.x_.rot.conjugate();
    linear_vel_body = kf_input.x_.vel;
    omg_bg = kf_input.x_.bg;
    //cov_twist.block<3, 3>(0, 0) = q * kf_input.get_P().block<3, 3>(12, 12) * kf_input.x_.rot;
    cov_twist.block<3, 3>(0, 0) = kf_input.get_P().block<3, 3>(12, 12);
    cov_twist.block<3, 3>(3, 3) = kf_input.get_P().block<3, 3>(24, 24);
  }
    out.twist.linear.x = linear_vel_body[0];
    out.twist.linear.y = linear_vel_body[1];
    out.twist.linear.z = linear_vel_body[2];
    out.twist.angular.x = imu_next.angular_velocity.x - omg_bg[0];
    out.twist.angular.y = imu_next.angular_velocity.y - omg_bg[1];
    out.twist.angular.z = imu_next.angular_velocity.z - omg_bg[2];
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr &pubOdomAftMapped,
    std::shared_ptr<tf2_ros::TransformBroadcaster> &tf_br) {
  odomAftMapped.header.frame_id = "world";
  odomAftMapped.child_frame_id = "base_link_ugv";
  
  if (publish_odometry_without_downsample) {
    odomAftMapped.header.stamp = get_ros_time(time_current);
  } else {
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time); 
  }
  set_posestamp(odomAftMapped.pose.pose);
  set_pose_cov(odomAftMapped);
  set_vel(odomAftMapped.twist);

  pubOdomAftMapped->publish(odomAftMapped);
  // 提取位置和四元数信息
  geometry_msgs::msg::Pose pose = odomAftMapped.pose.pose;
  double x = pose.position.x;
  double y = pose.position.y;
  double z = pose.position.z;

  double qx = pose.orientation.x;
  double qy = pose.orientation.y;
  double qz = pose.orientation.z;
  double qw = pose.orientation.w;

  // 计算欧拉角
  tf2::Quaternion quat(qx, qy, qz, qw);
  tf2::Matrix3x3 mat(quat);
  double roll, pitch, yaw;
  mat.getRPY(roll, pitch, yaw); // 按照 (roll, pitch, yaw) 顺序提取欧拉角

  double timestamp = odomAftMapped.header.stamp.sec + odomAftMapped.header.stamp.nanosec * 1e-9;

  // 写入文件
  fprintf(fp_odom, "%.6f, %.6f, %.6f, %.6f, %.6f, %.6f, %.6f\n", 
          x, y, z, roll, pitch, yaw, timestamp);

  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom_ugv";
  transform.child_frame_id = "body_ugv";
  transform.transform.translation.x = odomAftMapped.pose.pose.position.x;
  transform.transform.translation.y = odomAftMapped.pose.pose.position.y;
  transform.transform.translation.z = odomAftMapped.pose.pose.position.z;
  transform.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
  transform.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
  transform.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
  transform.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
  transform.header.stamp = odomAftMapped.header.stamp;
  tf_br->sendTransform(transform);
}

void publish_path(
    const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath) {
  set_posestamp(msg_body_pose.pose);
  // msg_body_pose.header.stamp = rclcpp::Time::now();
  msg_body_pose.header.stamp = get_ros_time(lidar_end_time);
  msg_body_pose.header.frame_id = "odom_ugv";
  static int jjj = 0;
  jjj++;
  // if (jjj % 2 == 0) // if path is too large, the rvis will crash
  {
    path.poses.emplace_back(msg_body_pose);
    pubPath->publish(path);
  }
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto nh = std::make_shared<rclcpp::Node>("laserMapping");
  // rclcpp::AsyncSpinner spinner(0);
  // spinner.start();
  readParameters(nh);
  auto sub_ugv_map = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
        ugv_map_topic, rclcpp::SensorDataQoS(),
        [](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          ugv_map_cbk(msg);
        });
  while (use_ugv_map && !ugv_map_init.load()) {
    rclcpp::spin_some(nh);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  sub_ugv_map.reset();  // 释放订阅对象，取消回调
  cout << "lidar_type: " << lidar_type << endl;
  cout << "use imu as input: " << use_imu_as_input << endl;
  cout << "space down sample: " << space_down_sample << endl;
  cout << "point_filter_num: " << p_pre->point_filter_num << endl;
  cout << "down_sample_filter_size_surf: " << filter_size_surf_min << endl;
  cout << "down_sample_filter_size_map: " << filter_size_map_min << endl;
  cout << "update_local_map_en: " << update_local_map_en << endl;
  cout << "use_ugv_map: " << use_ugv_map << endl;
  cout << "dynamic_downsample_num: " << dynamic_downsample_num << endl;
  if(prior_map_bag_path.empty() && prior_map_pcd_path.empty())
    cout<<"It is SLAMing"<<endl;
  else
  {
    cout<<"It is Relocating" <<endl;
    cout<<"prior_map_bag_path is: " << prior_map_bag_path<<endl;
    cout<<"prior_map_pcd_path is:" << prior_map_pcd_path<<endl;
  }
  cout << "pcd_save_en: " << pcd_save_en << endl;
  //ivox_ = std::make_shared<IVoxType>(ivox_options_);

  path.header.stamp = get_ros_time(lidar_end_time);
  path.header.frame_id = "odom_ugv";

  /*** variables definition for counting ***/
  int frame_num = 0;
  double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0,
         aver_time_incre = 0, aver_time_solve = 0, aver_time_propag = 0,
         aver_time_search=0,aver_time_search_per_point=0,aver_time_t8=0;
  std::time_t startTime, endTime;
    
  /*** initialize variables ***/
  double FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
  double HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

  memset(point_selected_surf, true, sizeof(point_selected_surf));
  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min,
                                 filter_size_surf_min);
  downSizeFilterPriMap.setLeafSize(filter_size_pri_map_min, filter_size_pri_map_min,
                                filter_size_pri_map_min);
  Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT);
  Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR);

  if (extrinsic_est_en) 
  {
    if (!use_imu_as_input) 
    {
      kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
      kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
    }
    else 
    {
      kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
      kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
    }
  }
  p_imu->lidar_type = p_pre->lidar_type = lidar_type;
  p_imu->imu_en = imu_en;

  kf_input.init_dyn_share_modified(get_f_input, df_dx_input, h_model_input);
  kf_output.init_dyn_share_modified_2h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
  Eigen::Matrix<double, 24, 24> P_init = MD(24,24)::Identity() * 0.01;
  P_init.block<3, 3>(21, 21) = MD(3,3)::Identity() * 0.0001;
  P_init.block<6, 6>(15, 15) = MD(6,6)::Identity() * 0.001;
  P_init.block<6, 6>(6, 6) = MD(6,6)::Identity() * 0.0001;
  kf_input.change_P(P_init);
  Eigen::Matrix<double, 30, 30> P_init_output = MD(30,30)::Identity() * 0.01;
  P_init_output.block<3, 3>(21, 21) = MD(3,3)::Identity() * 0.0001;
  P_init_output.block<6, 6>(6, 6) = MD(6,6)::Identity() * 0.0001;
  P_init_output.block<6, 6>(24, 24) = MD(6,6)::Identity() * 0.001;
  kf_input.change_P(P_init);
  kf_output.change_P(P_init_output);
  Eigen::Matrix<double, 24, 24> Q_input = process_noise_cov_input();
  Eigen::Matrix<double, 30, 30> Q_output = process_noise_cov_output();
  /*** debug record ***/
  FILE *fp;
  // string pos_log_dir = root_dir + "/Log/pos_log.txt";
  string runtime_log_dir = root_dir + "/Log/runtime_log.txt";
  string odom_log_dir = root_dir + "/Log/odom-tum.txt";
  fp = fopen(runtime_log_dir.c_str(),"w");
  fp_odom = fopen(odom_log_dir.c_str(),"w");


  ofstream fout_out, fout_imu_pbp;
  //ofstream fout_runtime;
  fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
  fout_imu_pbp.open(DEBUG_FILE_DIR("imu_pbp.txt"),ios::out);
  //fout_runtime.open(runtime_log_dir,ios::out);
  if (fout_out && fout_imu_pbp)
      cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
  else
      cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

  /*** ROS subscribe initialization ***/
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;
  if (p_pre->lidar_type == AVIA) {
    sub_pcl_livox_ = nh->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        lid_topic, rclcpp::SensorDataQoS(),
        [](const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) {
          livox_pcl_cbk(msg);
        });
  } else {
    sub_pcl_pc_ = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
        lid_topic, rclcpp::SensorDataQoS(),
        [](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          standard_pcl_cbk(msg);
        });
  }

  auto sub_imu = nh->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(), imu_cbk);
  auto pubLaserCloudFullRes =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>("/out/cld/world_ugv",
        rclcpp::SensorDataQoS());
  auto pubLaserCloudFullRes_body =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/out/cld/body_ugv", rclcpp::SensorDataQoS());
  auto pubLaserCloudFullRes_map =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/out/cld/map_ugv", rclcpp::SensorDataQoS());
  auto pubLaserCloudEffect =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected_ugv",
        rclcpp::SensorDataQoS());
  auto pubLaserCloudMap =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map_ugv", rclcpp::SensorDataQoS());
  auto pubOdomAftMapped = nh->create_publisher<nav_msgs::msg::Odometry>(
      "/out/odom_ugv", rclcpp::SensorDataQoS());
  auto pubPath = nh->create_publisher<nav_msgs::msg::Path>("/path_ugv", rclcpp::SensorDataQoS());
  auto plane_pub = nh->create_publisher<visualization_msgs::msg::Marker>(
      "/planner_normal_ugv", rclcpp::SensorDataQoS());
  auto tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(nh);
  //------------------------------------------------------------------------------------------------------
  if(!prior_map_pcd_path.empty())
    load_pri_map_pcd(prior_map_pcd_path,pri_map);
  else if(!prior_map_bag_path.empty())
    load_pri_map_bag(prior_map_bag_path,pri_map,prior_map_topic,false);
  if(pri_map->points.size() > 0)
  {
    cout << "pri_map size is: " << pri_map->points.size()<<endl;
    cout << "filter_size_pri_map_min is : " << filter_size_pri_map_min <<endl;
    downSizeFilterPriMap.setInputCloud(pri_map);
    downSizeFilterPriMap.filter(*pri_map_filtered);
    cout << "pri_map after filtered size is: "<<pri_map_filtered->points.size()<<endl;
  }
  signal(SIGINT, SigHandle);
  rclcpp::Rate rate(5000);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);
  bool status = rclcpp::ok();
  while (status) 
  {
    if (flg_exit) break;
    executor.spin_some(); // 处理当前可用的回调
    // cout << "lidar buffer size :" << lidar_buffer.size() <<endl;
    // cout << "imu deque size :" << imu_deque.size() <<endl;
    if(sync_packages(Measures)) 
    {
      if (flg_first_scan)
      {
        first_lidar_time = Measures.lidar_beg_time;
        flg_first_scan = false;
        cout << "first lidar time" << first_lidar_time << endl;
      }

      if (flg_reset)
      {
        RCLCPP_WARN(logger, "reset when rosbag play back\n");
        p_imu->Reset();
        flg_reset = false;
        continue;
      }
      double t0,t1,t2,t3,t4,t5,match_start, solve_start;
      match_time = 0;
      solve_time = 0;
      propag_time = 0;
      update_time = 0;
      t0 = omp_get_wtime();
      
      p_imu->Process(Measures, feats_undistort);

      if (feats_undistort->empty() || feats_undistort == NULL)
      {
        continue;
      }
      if(imu_en)
      {
        if (!p_imu->gravity_align_)
        {
          while (Measures.lidar_beg_time > rclcpp::Time(imu_next.header.stamp).seconds())
          {
            imu_last = imu_next;
            imu_next = *(imu_deque.front());
            imu_deque.pop_front();
            // imu_deque.pop();
          }
          // state_in.gravity << VEC_FROM_ARRAY(gravity_init);
          // state_out.gravity << VEC_FROM_ARRAY(gravity_init);
          // state_out.acc << VEC_FROM_ARRAY(gravity_init);
          // state_out.acc *= -1;

          state_in.gravity =  -1 * p_imu->mean_acc * G_m_s2 / acc_norm; 
          state_out.gravity = -1 * p_imu->mean_acc * G_m_s2 / acc_norm; 
          state_out.acc = p_imu->mean_acc * G_m_s2 / acc_norm;
          if (gravity_align)
          {
            Eigen::Matrix3d rot_init;
            p_imu->gravity_ << VEC_FROM_ARRAY(gravity);
            p_imu->Set_init(state_in.gravity, rot_init);
            state_in.gravity = state_out.gravity = p_imu->gravity_;
            state_in.rot = state_out.rot = rot_init;
            state_in.rot.normalize();
            state_out.rot.normalize();
            state_out.acc = -rot_init.transpose() * state_out.gravity;
          }
          if(use_ugv_map){
            state_in.pos[0] += relo_init_T[0];
            state_in.pos[1] += relo_init_T[1];
            state_in.pos[2] += relo_init_T[2];
            state_out.pos[0] += relo_init_T[0];
            state_out.pos[1] += relo_init_T[1];
            state_out.pos[2] += relo_init_T[2];
          }
          kf_input.change_x(state_in);
          kf_output.change_x(state_out);
        }
      }
      else
      {
        if (!p_imu->gravity_align_)
        {
          state_in.gravity << VEC_FROM_ARRAY(gravity_init);
          state_out.gravity << VEC_FROM_ARRAY(gravity_init);
          state_out.acc << VEC_FROM_ARRAY(gravity_init);
          state_out.acc *= -1;
        }
      }
      /*** Segment the map in lidar FOV ***/
      if(pri_map_filtered->points.size() > 0 && relo_init_cnt < 10){
        *first_pc_relo += *feats_undistort;
        *feats_undistort = *first_pc_relo;
        relo_init_cnt++;
        continue;
      }
      lasermap_fov_segment();
      /*** downsample the feature points in a scan ***/
      if(space_down_sample) 
      {
        downSizeFilterSurf.setInputCloud(feats_undistort);
        downSizeFilterSurf.filter(*feats_down_body);
        dynamic_downsample(feats_down_body);
        sort(feats_down_body->points.begin(), feats_down_body->points.end(),
             time_list);
      }
      else 
      {
        feats_down_body = Measures.lidar;
        sort(feats_down_body->points.begin(), feats_down_body->points.end(),
             time_list);
      }

      t1 = omp_get_wtime();
      time_seq = time_compressing<int>(feats_down_body);
      feats_down_size = feats_down_body->points.size();
      SolvedPointNum = 0;

      /*** initialize the map ***/
      if(!init_map) 
      {
        if(ikdtree.Root_Node == nullptr) //
        // if(feats_down_size > 5)
        {
          ikdtree.set_downsample_param(filter_size_map_min);
        }
            
        if(pri_map_filtered->points.size()==0)
        {
          feats_down_world->resize(feats_down_size);
          for(int i = 0; i < feats_down_size; i++)
          {
            pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
          }
          for (size_t i = 0; i < feats_down_world->size(); i++) {
          init_feats_world->points.emplace_back(feats_down_world->points[i]);}
          if(init_feats_world->size() < init_map_size) continue;
          *map_wait_pub += *init_feats_world;
          ikdtree.Build(init_feats_world->points); 
        }
        else
        {
          ikdtree.Build(pri_map_filtered->points);
        }
        init_map = true;
        publish_init_kdtree(pubLaserCloudMap); //(pubLaserCloudFullRes);
        continue;
      }
      /*** ICP and Kalman filter update ***/
      normvec->resize(feats_down_size);
      feats_down_world->resize(feats_down_size);

      Nearest_Points.resize(feats_down_size);

      t2 = omp_get_wtime();

      /*** iterated state estimation ***/
      crossmat_list.reserve(feats_down_size);
      pbody_list.reserve(feats_down_size);
      // pbody_ext_list.reserve(feats_down_size);

      for (size_t i = 0; i < feats_down_body->size(); i++) 
      {
        V3D point_this(feats_down_body->points[i].x,
                       feats_down_body->points[i].y,
                       feats_down_body->points[i].z);
        pbody_list[i]=point_this;
        if (extrinsic_est_en)
        {
          if (!use_imu_as_input)
          {
            point_this = kf_output.x_.offset_R_L_I * point_this + kf_output.x_.offset_T_L_I;
          }
          else
          {
            point_this = kf_input.x_.offset_R_L_I * point_this + kf_input.x_.offset_T_L_I;
          }
        }
        else
        {
          point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
        }
        M3D point_crossmat;
        point_crossmat << SKEW_SYM_MATRX(point_this);
        crossmat_list[i]=point_crossmat;
      }
      if (!use_imu_as_input) 
      {
        bool imu_upda_cov = false;
        effct_feat_num = 0;
        /**** point by point update ****/
        double pcl_beg_time = Measures.lidar_beg_time;
        idx = -1;

        for (k = 0; k < time_seq.size(); k++) 
        {
          PointType &point_body  = feats_down_body->points[idx+time_seq[k]];

          time_current = point_body.curvature / 1000.0 + pcl_beg_time;

          if (is_first_frame)
          {
            if(imu_en) 
            {
              while (time_current > get_time_sec(imu_next.header.stamp)) 
              {
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
                imu_deque.pop_front();
                // imu_deque.pop();
              }
              angvel_avr << imu_last.angular_velocity.x,
                  imu_last.angular_velocity.y, imu_last.angular_velocity.z;
              acc_avr << imu_last.linear_acceleration.x,
                  imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
            }
            is_first_frame = false;
            imu_upda_cov = true;
            time_update_last = time_current;
            time_predict_last_const = time_current;
          }
          if(imu_en) 
          {
            bool imu_comes = time_current > get_time_sec(imu_next.header.stamp);
            while (imu_comes) 
            {
              imu_upda_cov = true;
              angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
              acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;

              /*** covariance update ***/
              imu_last = imu_next;
              imu_next = *(imu_deque.front());
              imu_deque.pop_front();
              double dt = get_time_sec(imu_last.header.stamp) - time_predict_last_const;
              kf_output.predict(dt, Q_output, input_in, true, false);
              time_predict_last_const = get_time_sec(imu_last.header.stamp); // big problem
              imu_comes = time_current > get_time_sec(imu_next.header.stamp);
              // if (!imu_comes)
              //{
                double dt_cov = get_time_sec(imu_last.header.stamp) - time_update_last; 

                if (dt_cov > 0.0)
                {
                    time_update_last = get_time_sec(imu_last.header.stamp);
                    double propag_imu_start = omp_get_wtime();

                    kf_output.predict(dt_cov, Q_output, input_in, false, true);

                    propag_time += omp_get_wtime() - propag_imu_start;
                    double solve_imu_start = omp_get_wtime();
                    kf_output.update_iterated_dyn_share_IMU();
                    solve_time += omp_get_wtime() - solve_imu_start;
                }
              //}
            }
          }
          double dt = time_current - time_predict_last_const;
          double propag_state_start = omp_get_wtime();
          if (!prop_at_freq_of_imu) {
            double dt_cov = time_current - time_update_last;
            if (dt_cov > 0.0) {
              kf_output.predict(dt_cov, Q_output, input_in, false, true);
              time_update_last = time_current;
            }
          }
          kf_output.predict(dt, Q_output, input_in, true, false);
          propag_time += omp_get_wtime() - propag_state_start;
          time_predict_last_const = time_current;

          if (feats_down_size < 1) {
            RCLCPP_WARN(logger, "No point, skip this scan!\n");
            idx += time_seq[k];
            continue;
          }
          solve_start = omp_get_wtime();
          double t_update_start = omp_get_wtime();
          if (!kf_output.update_iterated_dyn_share_modified()) 
          {
            idx = idx+time_seq[k];
            continue;
          }
          update_time += omp_get_wtime() - t_update_start;
          solve_time += omp_get_wtime() - solve_start;

          if(prop_at_freq_of_imu)
          {
            double dt_cov = time_current - time_update_last;
            if (!imu_en && (dt_cov >= imu_time_inte)) // (point_cov_not_prop && imu_prop_cov)
            {
              double propag_cov_start = omp_get_wtime();
              kf_output.predict(dt_cov, Q_output, input_in, false, true);
              imu_upda_cov = false;
              time_update_last = time_current;
              propag_time += omp_get_wtime() - propag_cov_start;
            }
          }


          if (publish_odometry_without_downsample)
          {
            /******* Publish odometry *******/

            publish_odometry(pubOdomAftMapped, tf_broadcaster);
            if (runtime_pos_log) 
            {
              state_out = kf_output.x_;
              euler_cur = SO3ToEuler(state_out.rot);
              fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_out.pos.transpose() << " " << state_out.vel.transpose() \
              <<" "<<state_out.omg.transpose()<<" "<<state_out.acc.transpose()<<" "<<state_out.gravity.transpose()<<" "<<state_out.bg.transpose()<<" "<<state_out.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
            }
          }

          for (int j = 0; j < time_seq[k]; j++) 
          {
            PointType &point_body_j  = feats_down_body->points[idx+j+1];
            PointType &point_world_j = feats_down_world->points[idx+j+1];
            pointBodyToWorld(&point_body_j, &point_world_j);
          }


          idx += time_seq[k];
          // cout << "pbp output effect feat num:" << effct_feat_num << endl;
          double current_solve_time = omp_get_wtime() - t0;
          if(current_solve_time >= lidar_time_inte)
            {
              RCLCPP_WARN(logger, "Current frame %0.6f over time, lose %d points! %0.6f\n", 
                            sensor_timestamp,feats_down_size - SolvedPointNum,current_solve_time);
              break;
            }
          SolvedPointNum++;
        }
      }
      else 
      {
        bool imu_prop_cov = false;
        effct_feat_num = 0;

        double pcl_beg_time = Measures.lidar_beg_time;
        idx = -1;
        for (k = 0; k < time_seq.size(); k++) 
        {
          PointType &point_body  = feats_down_body->points[idx+time_seq[k]];
          time_current = point_body.curvature / 1000.0 + pcl_beg_time;
          if (is_first_frame) 
          {
            while (time_current > get_time_sec(imu_next.header.stamp)) 
            {
              imu_last = imu_next;
              imu_next = *(imu_deque.front());
              imu_deque.pop_front();
              // imu_deque.pop();
            }
            imu_prop_cov = true;

            is_first_frame = false;
            t_last = time_current;
            time_update_last = time_current;
            {
              input_in.gyro << imu_last.angular_velocity.x,
                  imu_last.angular_velocity.y, 
                  imu_last.angular_velocity.z;
              input_in.acc << imu_last.linear_acceleration.x,
                  imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
              input_in.acc = input_in.acc * G_m_s2 / acc_norm;
            }
          }

          while (time_current > get_time_sec(imu_next.header.stamp)) // && !imu_deque.empty())
          {
            imu_last = imu_next;
            imu_next = *(imu_deque.front());
            imu_deque.pop_front();

            input_in.gyro << imu_last.angular_velocity.x,
                imu_last.angular_velocity.y, 
                imu_last.angular_velocity.z;
            input_in.acc << imu_last.linear_acceleration.x,
                imu_last.linear_acceleration.y,
                imu_last.linear_acceleration.z;
            input_in.acc = input_in.acc * G_m_s2 / acc_norm;
            double dt = get_time_sec(imu_last.header.stamp) - t_last;

            double dt_cov = get_time_sec(imu_last.header.stamp) - time_update_last;
            if (dt_cov > 0.0) 
            {
              kf_input.predict(dt_cov, Q_input, input_in, false, true);
              time_update_last = get_time_sec(imu_last.header.stamp); // time_current;
            }
            kf_input.predict(dt, Q_input, input_in, true, false);
            t_last = get_time_sec(imu_last.header.stamp);
            imu_prop_cov = true;
          }
          double dt = time_current - t_last;
          t_last = time_current;
          double propag_start = omp_get_wtime();

          if (!prop_at_freq_of_imu) 
          {
            double dt_cov = time_current - time_update_last;
            if (dt_cov > 0.0) 
            {
              kf_input.predict(dt_cov, Q_input, input_in, false, true);
              time_update_last = time_current;
            }
          }
          kf_input.predict(dt, Q_input, input_in, true, false);

          propag_time += omp_get_wtime() - propag_start;

          double t_update_start = omp_get_wtime();

          if (feats_down_size < 1) 
          {
            RCLCPP_WARN(logger, "No point, skip this scan!\n");

            idx += time_seq[k];
            continue;
          }
          if (!kf_input.update_iterated_dyn_share_modified()) 
          {
            idx = idx+time_seq[k];
            continue;
          }
          solve_start = omp_get_wtime();
          update_time += omp_get_wtime() - t_update_start;

          if (publish_odometry_without_downsample)
          {
            /******* Publish odometry *******/

            publish_odometry(pubOdomAftMapped, tf_broadcaster);
            if (runtime_pos_log) 
            {
              state_in = kf_input.x_;
              euler_cur = SO3ToEuler(state_in.rot);
              fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_in.pos.transpose() << " " << state_in.vel.transpose() \
              <<" "<<state_in.bg.transpose()<<" "<<state_in.ba.transpose()<<" "<<state_in.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
            }
          }
          for (int j = 0; j < time_seq[k]; j++) 
          {
            PointType &point_body_j  = feats_down_body->points[idx+j+1];
            PointType &point_world_j = feats_down_world->points[idx+j+1];
            pointBodyToWorld(&point_body_j, &point_world_j);
          }
          solve_time += omp_get_wtime() - solve_start;
          idx = idx + time_seq[k];
          double current_solve_time = omp_get_wtime() - t0;
          if(current_solve_time >= lidar_time_inte)
            {
              RCLCPP_WARN(logger, "Current frame %0.6f over time, lose %d points! %0.6f\n", 
                            sensor_timestamp,feats_down_size - SolvedPointNum,current_solve_time);
              break;
            }
          SolvedPointNum++;
        }
      }
      /******* Publish odometry downsample *******/
      if (!publish_odometry_without_downsample) 
      {
        publish_odometry(pubOdomAftMapped, tf_broadcaster);
      }

      /*** add the feature points to map ***/

      t3 = omp_get_wtime();
      if (feats_down_size > 4) {
        map_incremental();
      }
      t5 = omp_get_wtime();

      /******* Publish points *******/
      if (path_en)
        publish_path(pubPath);
      if (scan_pub_en)
        publish_frame_map(pubLaserCloudFullRes_map);
      if (scan_pub_en || pcd_save_en)
        publish_frame_world(pubLaserCloudFullRes);
      if (scan_pub_en && scan_body_pub_en)
        publish_frame_body(pubLaserCloudFullRes_body);

      /*** Debug variables Logging ***/
      if (runtime_pos_log) 
      {
        sensor_timestamp = odomAftMapped.header.stamp.sec + odomAftMapped.header.stamp.nanosec / 1e9;
        frame_num ++;
        // aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
        // aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + update_time/frame_num;
        // aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
        // aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + solve_time/frame_num;
        // aver_time_propag = aver_time_propag * (frame_num - 1)/frame_num + propag_time / frame_num;
        // aver_time_search = aver_time_search* (frame_num - 1)/frame_num + (t6)/frame_num;
        // aver_time_search_per_point = aver_time_search_per_point* (frame_num - 1)/frame_num + (t6/feats_down_size)/frame_num;//平均每个点的搜索时间
        // aver_time_t8 = aver_time_t8* (frame_num - 1)/frame_num + (t8)/frame_num;
        // T1[time_log_counter] = Measures.lidar_beg_time;
        // s_plot[time_log_counter] = t5 - t0;
        // s_plot2[time_log_counter] = feats_undistort->points.size();
        // s_plot3[time_log_counter] = aver_time_consu;
        time_log_counter++;

        // fprintf(fp,"[ mapping ]: time: timestamp: %0.6f IMU + Map + Input Downsample: %0.6f ave solve: %0.6f "
        //        "ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f "
        //        "aver_time_search: %0.8f time_search_per_point: %0.8f "
        //        "ikdtree Treesize: %d ikdtree invalid_point_num: %d frame_size: %d total time: %0.6f \n",
        //        timestamp, t1 - t0, aver_time_solve, 
        //        t3 - t1, t5 - t3, aver_time_consu, aver_time_icp, aver_time_propag,
        //        aver_time_search, t6/feats_down_size,
        //        ikdtree.Root_Node->TreeSize, ikdtree.Root_Node->invalid_point_num, feats_down_size, t5 - t0);
        fprintf(fp,"[ mapping ]: time: timestamp: %0.6f IMU + Map + Input Downsample: %0.6f map incre: %0.6f "
               "update: %0.6f propogate: %0.6f update_per_point: %0.8f "
               "ikdtree Treesize: %d frame_size: %d total time: %0.6f \n",
               sensor_timestamp, t1 - t0, t5 - t3, 
               update_time, propag_time, update_time/feats_down_size,
               ikdtree.Root_Node->TreeSize, feats_down_size, t5 - t0);
        if (!publish_odometry_without_downsample)
        {
          if (!use_imu_as_input)
          {
              state_out = kf_output.x_;
              euler_cur = SO3ToEuler(state_out.rot);
              fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_out.pos.transpose() << " " << state_out.vel.transpose() \
              <<" "<<state_out.omg.transpose()<<" "<<state_out.acc.transpose()<<" "<<state_out.gravity.transpose()<<" "<<state_out.bg.transpose()<<" "<<state_out.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
          }
          else
          {
              state_in = kf_input.x_;
              euler_cur = SO3ToEuler(state_in.rot);
              fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_in.pos.transpose() << " " << state_in.vel.transpose() \
              <<" "<<state_in.bg.transpose()<<" "<<state_in.ba.transpose()<<" "<<state_in.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
          }
        }
        //dump_lio_state_to_log(fp);
      }
    }
    status = rclcpp::ok();
    rate.sleep();
  }
  //--------------------------save map-----------------------------------
  /* 1. make sure you have enough memories
     2. noted that pcd save will influence the real-time performences **/
  if (pcl_wait_save->size() > 0 && pcd_save_en) 
  {
    string file_name = string("scans.pcd");
    string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
    pcl::PCDWriter pcd_writer;
    pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
  }
  fout_out.close();
  fout_imu_pbp.close();
  //fout_runtime.close();
  
  return 0;
}
