#ifndef TRACKING_NODE_H
#define TRACKING_NODE_H

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <cstdlib>
#include <chrono>
#include <filesystem>
//#include <Eigen/Eigen>
//#include <Eigen/Dense>
#include <thread>
#include <chrono>
#include <fstream>
#include "std_msgs/msg/float32.hpp"
#include "fdcl_common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "mavros_msgs/msg/position_target.hpp"
#include "mavros_msgs/msg/rc_in.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "mavros_msgs/msg/status_text.hpp"
#include "aruco_msgs/msg/aruco_pose.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/point.hpp>
#include "camera/srv/save_image.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "yaml-cpp/yaml.h"
#include "std_msgs/msg/int8_multi_array.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "sensor_msgs/msg/battery_state.hpp"  // 电池状态消息


#define NORM_FLY_HEIHT   (norm_fly_height)  //起飞高度设定为2m
#define OVER_TIME_S      (over_time_s)      //二维码超时 时间
#define FALL_DOWN_VEL    (Fall_speed)       //下降速度 

#define MAX_VEL_ABS     (max_vel_abs)       //单轴最大速度 宏 1m/s
#define MODEL_TAKE_OFF  (0)
#define MODEL_TRACKING  (1)
#define MODEL_LANDING   (2)
#define MODEL_UNLOCK    (3)

class tracking_node : public rclcpp::Node
{
    public:
        tracking_node(std::string name);
        ~tracking_node();
        // MAV里程计消息接收回调函数
        void mavpose_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
        // 订阅TagPose
        void tagpose_callback(const aruco_msgs::msg::ArucoPose::SharedPtr msg);
        // 订阅无人机通道
        void rc_callback(const mavros_msgs::msg::RCIn::SharedPtr msg);
        // 订阅egp_planer
        void way_point_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
        // 订阅egp_planer发布的系列点
        void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
        // 订阅地面机器人发布的位置信息
        void ugvpose_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
        // 订阅地面机器人发来的控制指令
        void uav_control_callback(const std_msgs::msg::Int8MultiArray msg);
        // 订阅飞机状态
        void state_callback(const mavros_msgs::msg::State::SharedPtr msg);
        // 订阅电池状态*
        void battery_callback(const sensor_msgs::msg::BatteryState::SharedPtr msg);  // 电池回调
        // 向飞行器发送控制指令
        void uav_speed_control(const double vx, const  double cy, const double cz, const double yaw_rate);
        void uav_speed_control_without_yaw(const double vx, const  double vy, const double vz);
        // 控制器线程
        void controller_task(void);
        // 等待线程结束
        void wait_for_all_tasks_finished(void);
        // 二维码是否收到
        bool recv_new_qrcode_info(void);
        // 二维码是否超时
        int recv_qrcode_overtime(void);
        // 向地面发送飞机起飞状态
        void publish_uav_flying_status();
        // 向地面发送飞机快降落状态
        void publish_uav_landed_status();
        // 速度限制
        double limit_vel(double x);
        // 采点函数
        void addWaypoint(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue,const tf2::Vector3& position, double yaw, bool camera);
        // 跑点函数
        double runWaypoint(tf2::Vector3& dest_position, double dest_yaw, bool camera, int model);
        // 跑点函数_ego
        void runWaypointWithEgo(tf2::Vector3& dest_position);
        // 获取目标点函数
        bool getNextWaypoint(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue,tf2::Vector3& position, double& yaw, bool& camera);
        // 输出所有点
        void printAllWaypoints(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue);
        // 清空所有点
        void clearAllWaypoints(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue);
        // 从 YAML 文件读取航点队列
        void load_waypoints(const std::string& file_path);
        // 获取路径点文件的路径
        void get_waypoint_file_name(std::string& file_path);
        // 将航点队列保存到 YAML 文件
        void save_waypoints(const std::string& file_path, const tf2::Vector3& position, double yaw, bool capture);
        // 向qgc发送调试信息
        void messages_send(uint8_t severity, const std::string& text);
        // 解锁
        void arming();
    private:
        // 订阅器
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr mavpose_sub_;                  // 订阅无人机里程计信息
        rclcpp::Subscription<aruco_msgs::msg::ArucoPose>::SharedPtr tagpose_sub_;               // 订阅二维码信息
        rclcpp::Subscription<mavros_msgs::msg::RCIn>::SharedPtr rc_sub_;                        // 订阅无人机通道
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr way_point_sub_;        // 订阅ego_planer发出的单个点信息
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr way_point_series_sub_;   // 订阅ego_planer发出的系列点信息
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ugvpose_sub_;                  // 订阅地面机器人的位置
        rclcpp::Subscription<std_msgs::msg::Int8MultiArray>::SharedPtr uav_control_sub_;        // 订阅地面机器人的控制信息
        rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;                    // 订阅飞机的状态
        rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;           // 订阅电池状态
        // 发布器
        rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr uav_target_pub_;         // 发布无人机控制指令    
        rclcpp::Publisher<mavros_msgs::msg::StatusText>::SharedPtr status_text_publisher_;      // 发布QGC的log
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr servo_pwm_publisher_;              // 发布舵机pwm和开关灯
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ego_waypoint_publisher_;  // 发布目标点
        rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr uav_status_pub_;            // 向地面机器人发布无人机状态
        // 客户端
        rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_;                // 解锁服务
        rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;                      
        rclcpp::Client<camera::srv::SaveImage>::SharedPtr camera_client_;                       // 控制相机拍照的服务
        // 无人机里程计位姿
        tf2::Vector3 mav_p;                 //无人机自身三轴位置
        tf2::Quaternion mav_q;           
        // 地面机器人里程计位姿
        tf2::Vector3 ugv_p;                 //无人车三轴位置
        tf2::Quaternion ugv_q;              //姿态四元数。
        tf2::Vector3 track_ugv_p;           //追踪无人车的坐标(机巢)
        double mav_yaw=0.0;
        double mav_pitch=0.0;
        double mav_roll=0.0;
        double ugv_yaw=0.0;
        // tag码在世界坐标系中的位置
        tf2::Vector3 tag_position_w;     
        // tag码在无人机坐标系中的位置
        tf2::Vector3 tag_position_u;
        // 降落点的坐标
        tf2::Vector3 land_position;
        // 目标点队列                                       //---------*----------*---------*---------  --为循迹队列 是路径规划生成的 *为目标点 是提前给的或者遥控器采集的   
        std::queue<std::tuple<tf2::Vector3, double, bool>> target_point_queue;
        // 循迹队列 
        std::queue<std::tuple<tf2::Vector3, double, bool>> way_point_queue;
        // 保证里程计信息必须先获得
        bool gotodom_flag = false;
        // 控制线程句柄
        std::thread controller_handler_;    
        // 目标Yaw角度
        double target_yaw = 0;  
        // 追踪模式目标点坐标
        tf2::Vector3 target_position;   
        // 目标点拍照标志变量
        bool camera; 
        // 线程信号
        bool stop_requested_ = false;
        // 二维码信号计数器
        bool qrcode_cnt_start_ = false;
        unsigned int qrcode_cnt_ = 0;
        // MODEL飞行模式  0-空闲  1-跟踪 2-降落
        int fly_model_ = MODEL_UNLOCK;
        bool offboard_state=false;
        // 打杆解锁标志变量
        bool arm_lock = false; 
        // 二维码接受状态 0:接收到了 1:未超时 2:超时
        int status_info_rev = 0;
        //标定起飞时的坐标
        tf2::Vector3 take_off_position;   
        //起飞状态 解锁电机用
        bool take_off_state=false;    
        //相机状态 开关摄像头用
        bool usb_cam_state=false;
        bool usb_cam_running = false;
        // 地面控制状态量
        bool ugv_land_flag=false;
        bool ugv_takeoff_flag = false;
        //循迹状态 
        bool tracking_state=false;      
        // 路径点文件路径
        std::string waypoint_file_name;                    
        // 控制器PID参数
        double P=0.0;
        double I=0.0; 
        double D=0.0; 
        double Integral_sum=0.0;  
        double Fall_speed=0.0;   
        double yaw_p=0.0;
        double camera_time=0.0;
        double over_time_s=0.0;
        double max_vel_abs=0.0;
        double norm_fly_height=0.0;
        double Fall_yaw_p=0.0;
        double Fall_yaw_angle=0.0;
        double tracking_radius=0.0;
        double tracking_angle=10.0;
        double big_mark_distance_y= -0.28413;
        double big_mark_distance_z=-0.28413;
        double small_mark_distance=0.0;
        double debug_mode=0.0;
        double landing_search_height=1.5;
        double tracking_mode=0.0;
        double uav_ugv_mode=0.0;
        // 电池状态
        double battery_percentage_ = 100.0;  // 当前电量百分比
        bool force_low_battery_ = false;     // 强制低电量模式标志（通过C键触发）
        bool low_battery_mode_ = false;      // 当前是否处于低电量模式
};

#endif // TRACKING_NODE_H