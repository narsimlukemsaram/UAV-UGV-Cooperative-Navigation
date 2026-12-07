#include "bspline_opt/uniform_bspline.h"
#include "nav_msgs/Odometry.h"
#include "traj_utils/Bspline.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "std_msgs/Empty.h"
#include "visualization_msgs/Marker.h"
#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/tf.h>
#include <nav_msgs/Odometry.h>
//20250111
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

ros::Publisher pos_cmd_pub;
ros::Publisher ego_output_pub;
ros::Publisher ego_series_pub;//20250111

quadrotor_msgs::PositionCommand cmd;
double pos_gain[3] = {0, 0, 0};
double vel_gain[3] = {0, 0, 0};

using ego_planner::UniformBspline;

bool receive_traj_ = false;
vector<UniformBspline> traj_;
double traj_duration_;
ros::Time start_time_;
int traj_id_;

// yaw control
double last_yaw_, last_yaw_dot_, last_yaw_inc;  //20250111
double time_forward_;

void bsplineCallback(traj_utils::BsplineConstPtr msg)
{
  // parse pos traj

  Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());

  Eigen::VectorXd knots(msg->knots.size());
  for (size_t i = 0; i < msg->knots.size(); ++i)
  {
    knots(i) = msg->knots[i];
  }

  for (size_t i = 0; i < msg->pos_pts.size(); ++i)
  {
    pos_pts(0, i) = msg->pos_pts[i].x;
    pos_pts(1, i) = msg->pos_pts[i].y;
    pos_pts(2, i) = msg->pos_pts[i].z;
  }

  UniformBspline pos_traj(pos_pts, msg->order, 0.1);
  pos_traj.setKnot(knots);

  // parse yaw traj

  // Eigen::MatrixXd yaw_pts(msg->yaw_pts.size(), 1);
  // for (int i = 0; i < msg->yaw_pts.size(); ++i) {
  //   yaw_pts(i, 0) = msg->yaw_pts[i];
  // }

  //UniformBspline yaw_traj(yaw_pts, msg->order, msg->yaw_dt);

  start_time_ = msg->start_time;
  traj_id_ = msg->traj_id;

  traj_.clear();
  traj_.push_back(pos_traj);
  traj_.push_back(traj_[0].getDerivative());
  traj_.push_back(traj_[1].getDerivative());

  traj_duration_ = traj_[0].getTimeSum();

  receive_traj_ = true;
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, ros::Time &time_now, ros::Time &time_last)
{
  constexpr double PI = 3.1415926;
  constexpr double YAW_DOT_MAX_PER_SEC = PI;
  // constexpr double YAW_DOT_DOT_MAX_PER_SEC = PI;
  std::pair<double, double> yaw_yawdot(0, 0);
  double yaw = 0;
  double yawdot = 0;

  Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
  double yaw_temp = dir.norm() > 0.1 ? atan2(dir(1), dir(0)) : last_yaw_;
  //double max_yaw_change = YAW_DOT_MAX_PER_SEC * (time_now - time_last).toSec();
  //if (yaw_temp - last_yaw_ > PI)
  //{
  //  if (yaw_temp - last_yaw_ - 2 * PI < -max_yaw_change)
  //  {
  //    yaw = last_yaw_ - max_yaw_change;
  //    if (yaw < -PI)
  //      yaw += 2 * PI;
  //
  //    yawdot = -YAW_DOT_MAX_PER_SEC;
  //  }
  //  else
  //  {
  //    yaw = yaw_temp;
  //    if (yaw - last_yaw_ > PI)
  //      yawdot = -YAW_DOT_MAX_PER_SEC;
  //    else
  //      yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).toSec();
  //  }
  //}
  //else if (yaw_temp - last_yaw_ < -PI)
  //{
  //  if (yaw_temp - last_yaw_ + 2 * PI > max_yaw_change)
  //  {
  //    yaw = last_yaw_ + max_yaw_change;
  //    if (yaw > PI)
  //      yaw -= 2 * PI;

  //    yawdot = YAW_DOT_MAX_PER_SEC;
  //  }
  //  else
  //  {
  //    yaw = yaw_temp;
  //    if (yaw - last_yaw_ < -PI)
  //      yawdot = YAW_DOT_MAX_PER_SEC;
  //    else
  //      yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).toSec();
  //  }
  //}
  //else
  //{
  //  if (yaw_temp - last_yaw_ < -max_yaw_change)
  //  {
  //    yaw = last_yaw_ - max_yaw_change;
  //    if (yaw < -PI)
  //      yaw += 2 * PI;

  //    yawdot = -YAW_DOT_MAX_PER_SEC;
  //  }
  //  else if (yaw_temp - last_yaw_ > max_yaw_change)
  //  {
  //    yaw = last_yaw_ + max_yaw_change;
  //    if (yaw > PI)
  //      yaw -= 2 * PI;

  //    yawdot = YAW_DOT_MAX_PER_SEC;
  //  }
  //  else
  //  {
  //    yaw = yaw_temp;
  //    if (yaw - last_yaw_ > PI)
  //      yawdot = -YAW_DOT_MAX_PER_SEC;
  //    else if (yaw - last_yaw_ < -PI)
  //      yawdot = YAW_DOT_MAX_PER_SEC;
  //    else
  //      yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).toSec();
  //  }
  //}

  //if (fabs(yaw - last_yaw_) <= max_yaw_change)
  //  yaw = 0.5 * last_yaw_ + 0.5 * yaw; // nieve LPF
    yaw=yaw_temp;
  yawdot = 0.5 * last_yaw_dot_ + 0.5 * yawdot;
  last_yaw_ = yaw;
  last_yaw_dot_ = yawdot;

  yaw_yawdot.first = yaw;
  yaw_yawdot.second = yawdot;

  return yaw_yawdot;
}
Eigen::Vector3d temp_pos_;
void temp_odomCallback(const nav_msgs::OdometryConstPtr &odom)
{
  temp_pos_(0) = odom->pose.pose.position.x;
  temp_pos_(1) = odom->pose.pose.position.y;
  temp_pos_(2) = odom->pose.pose.position.z;

}
// ros::Subscriber bspline_sub = nh.subscribe("planning/bspline", 10, bsplineCallback);
// ros::Subscriber temp_odom_sub_ = nh.subscribe("/mavros/odometry/out", 10, temp_odomCallback);


void cmdCallback(const ros::TimerEvent &e)
{
  /* no publishing before receive traj_ */
  if (!receive_traj_)
    return;

  ros::Time time_now = ros::Time::now();
  double t_cur = (time_now - start_time_).toSec();

  Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), pos_f;
  std::pair<double, double> yaw_yawdot(0, 0);

  static ros::Time time_last = ros::Time::now();
  if (t_cur < traj_duration_ && t_cur >= 0.0)
  {
    //20250107
    // pos = traj_[0].evaluateDeBoorT(0.2);
    pos = traj_[0].evaluateDeBoorT(t_cur);
    vel = traj_[1].evaluateDeBoorT(t_cur);
    acc = traj_[2].evaluateDeBoorT(t_cur);

    /*** calculate yaw ***/
    yaw_yawdot = calculate_yaw(t_cur, pos, time_now, time_last);
    /*** calculate yaw ***/

    double tf = min(traj_duration_, t_cur + 2.0);
    pos_f = traj_[0].evaluateDeBoorT(tf);
  }
  else if (t_cur >= traj_duration_)
  {
    /* hover when finish traj_ */
    pos = traj_[0].evaluateDeBoorT(traj_duration_);
    vel.setZero();
    acc.setZero();

    yaw_yawdot.first = last_yaw_;
    yaw_yawdot.second = 0;

    pos_f = pos;
  }
  else
  {
    cout << "[Traj server]: invalid time." << endl;
  }



  //发布一系列航点  20250111
  //创建一个PCL点云对象来存储XYZI数据
  Eigen::Vector3d pos_inc(Eigen::Vector3d::Zero());
  // std::list<pcl::PointXYZI, Eigen::aligned_allocator<pcl::PointXYZI>> cloud_list;
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_inc(new pcl::PointCloud<pcl::PointXYZI>);
  double t_inc;
  pcl::PointXYZI point_inc;
  // for(t_inc=traj_duration_;t_inc>0;t_inc-=0.2)
  for(t_inc=0.1; t_inc<traj_duration_; t_inc+=0.05)
  {
    // 添加一系列航点到点云中
    pos_inc = traj_[0].evaluateDeBoorT(t_inc);
    // 不发布已经跑过的点
    // if((pos_inc - temp_pos_).dot(traj_[0].evaluateDeBoorT(t_inc+2) - temp_pos_) < 0)
    //   continue;
    // 计算当前时刻机器人目标位置与当前位置的方向向量
    Eigen::Vector3d dir_inc = t_inc + 1 <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_inc + 1) - pos_inc : traj_[0].evaluateDeBoorT(traj_duration_) - pos_inc;
    // 根据方向向量计算临时偏航角
    double yaw_inc = dir_inc.norm() > 0.1 ? atan2(dir_inc(1), dir_inc(0)) : last_yaw_inc;
    last_yaw_inc = yaw_inc;
        
    point_inc.x = pos_inc(0);
    point_inc.y = pos_inc(1);
    point_inc.z = pos_inc(2);
    point_inc.intensity = yaw_inc; 
    cloud_inc->points.push_back(point_inc);
    // 设置点云的宽度、高度和密集性
    // cloud->width = cloud->points.size();
    // cloud->height = 1;
    // cloud->is_dense = true;
    
    // printf("\033[32m*********[目标航点]: pos : %.3f %.3f %.3f  yaw: %.3f \n***********\033[0m\n", point_inc.x, point_inc.y, point_inc.z, point_inc.intensity);
    // printf("\033[32m*********[当前位置]: pos : %.3f %.3f %.3f   \n***********\033[0m\n",temp_pos_(0),temp_pos_(1),temp_pos_(2));
  }
  //给终点赋值
  pos_inc = traj_[0].evaluateDeBoorT(traj_duration_);
  point_inc.x = pos_inc(0);
  point_inc.y = pos_inc(1);
  point_inc.z = pos_inc(2);
  point_inc.intensity = last_yaw_inc; 
  cloud_inc->points.push_back(point_inc);
  //将PCL点云转换为ROS消息格式
  sensor_msgs::PointCloud2 ros_point_cloud_inc;
  pcl::toROSMsg(*cloud_inc, ros_point_cloud_inc);
  ros_point_cloud_inc.header.frame_id = "world"; // 设置正确的frame_id
  // 发布点云消息
  if((traj_[0].evaluateDeBoorT(traj_duration_) - temp_pos_).norm()>0.0)
  {
  ego_series_pub.publish(ros_point_cloud_inc);
  // ROS_INFO("Published a point cloud with %lu points.", cloud_inc->points.size());
  }



  time_last = time_now;

  cmd.header.stamp = time_now;
  cmd.header.frame_id = "world";
  cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = traj_id_;

  cmd.position.x = pos(0);
  cmd.position.y = pos(1);
  cmd.position.z = pos(2);

  cmd.velocity.x = vel(0);
  cmd.velocity.y = vel(1);
  cmd.velocity.z = vel(2);

  cmd.acceleration.x = acc(0);
  cmd.acceleration.y = acc(1);
  cmd.acceleration.z = acc(2);

  cmd.yaw = yaw_yawdot.first;
  cmd.yaw_dot = yaw_yawdot.second;

  last_yaw_ = cmd.yaw;

  // geometry_msgs::Point ego_output_point;
  // ego_output_point.x = pos(0);
  // ego_output_point.y = pos(1);
  // ego_output_point.z = pos(2);
  geometry_msgs::PoseStamped pose_msg;
  pose_msg.header.stamp = ros::Time::now(); // 设置当前时间戳
  pose_msg.header.frame_id = "odom"; // 设置参考坐标系
  // 设置位置
  pose_msg.pose.position.x = pos(0); // x坐标
  pose_msg.pose.position.y = pos(1); // y坐标
  pose_msg.pose.position.z = pos(2); // z坐标
  // 设置偏航角（yaw），并转换为四元数
  //double yaw = 0.5; // 假设偏航角为0.5弧度
  tf::Quaternion q = tf::createQuaternionFromYaw(yaw_yawdot.first);
  geometry_msgs::Quaternion orientation;
  orientation.x = q.x();
  orientation.y = q.y();
  orientation.z = q.z();
  orientation.w = q.w();
  pose_msg.pose.orientation = orientation;
  //20250111
  // if (t_cur < traj_duration_ && t_cur >= 0.0)
  // {
  // //ego_output_pub.publish(ego_output_point);
  // ego_output_pub.publish(pose_msg);
  // //printf("traj point  !!!!!!pos: %.3f %.3f %.3f!!!!\n", cmd.position.x, cmd.position.y, cmd.position.z);
  // printf("\033[32m*********[目标航点]: pos : %.3f %.3f %.3f  yaw: %.3f \n***********\033[0m\n", cmd.position.x, cmd.position.y, cmd.position.z, cmd.yaw);
  // printf("\033[32m*********[当前位置]: pos : %.3f %.3f %.3f   \n***********\033[0m\n",temp_pos_(0),temp_pos_(1),temp_pos_(2));

  // }
  //printf("traj point  !!!!!!pos: %.3f %.3f %.3f!!!!" cmd.position.x, cmd.position.y, cmd.position.z);
  pos_cmd_pub.publish(cmd);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "traj_server");
  // ros::NodeHandle node;
  ros::NodeHandle nh("~");

  ros::Subscriber bspline_sub = nh.subscribe("planning/bspline", 10, bsplineCallback);
  ros::Subscriber temp_odom_sub_ = nh.subscribe<nav_msgs::Odometry>("/mavros/odometry/out", 10, temp_odomCallback);

  //ego_output_pub = nh.advertise<geometry_msgs::Point>("/ego_output", 50);
  ego_output_pub = nh.advertise<geometry_msgs::PoseStamped>("/ego_output", 50);

  ego_series_pub = nh.advertise<sensor_msgs::PointCloud2>("/ego_series_output", 1);  //20250111

  pos_cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("/position_cmd", 50);

  ros::Timer cmd_timer = nh.createTimer(ros::Duration(0.35), cmdCallback);

  /* control parameter */
  cmd.kx[0] = pos_gain[0];
  cmd.kx[1] = pos_gain[1];
  cmd.kx[2] = pos_gain[2];

  cmd.kv[0] = vel_gain[0];
  cmd.kv[1] = vel_gain[1];
  cmd.kv[2] = vel_gain[2];

  nh.param("traj_server/time_forward", time_forward_, -1.0);
  last_yaw_ = 0.0;
  last_yaw_dot_ = 0.0;

  ros::Duration(1.0).sleep();

  ROS_WARN("[Traj server]: ready.");

  ros::spin();

  return 0;
}