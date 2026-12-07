#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <nav_msgs/msg/path.hpp>
#include "std_msgs/msg/int8_multi_array.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"  
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <thread>
#include <atomic>
#include <queue>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp> 
#include "yaml-cpp/yaml.h"
#include <filesystem>
#include <fstream> 

class TrackingNode : public rclcpp::Node {
public:
    TrackingNode() : Node("ugv_tracking_node") {
        // 订阅地面机器人位置信息
        ugv_pose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/out_ugv", rclcpp::SensorDataQoS(),
            std::bind(&TrackingNode::ugvpose_callback, this, std::placeholders::_1));
        // 车发布给飞机的控制指令
        uav_control_pub_ = create_publisher<std_msgs::msg::Int8MultiArray>(
            "/ugv/control_flags", 
            rclcpp::SensorDataQoS());
        // 订阅无人机的状态
        uav_status_sub_ = create_subscription<std_msgs::msg::Int8MultiArray>(
            "/uav/status_flags",  rclcpp::SensorDataQoS(),
            std::bind(&TrackingNode::uavstatus_callback, this, std::placeholders::_1));
        // 订阅遥控通道数据
        rc_channel_sub_ = this->create_subscription<std_msgs::msg::Int8MultiArray>(
            "/ugv/rc_channel",  rclcpp::SensorDataQoS(),
            std::bind(&TrackingNode::rc_channel_callback, this, std::placeholders::_1));
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel",  rclcpp::SensorDataQoS(),
            std::bind(&TrackingNode::TwistCmdCallback, this,
            std::placeholders::_1));
        get_waypoint_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/ugv/get_waypoint",  10,
            std::bind(&TrackingNode::GetWaypoint_Callback, this,
            std::placeholders::_1));
        ugv_mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
            "/ugv/mode",  1,
            std::bind(&TrackingNode::UgvMode_Callback, this,
            std::placeholders::_1));
        // 发布控制指令
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_hunter", 10);
        // 向fast_planner发送目标轨迹
        watpoints_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);
        // 声明参数（带默认值）
        this->declare_parameter<bool>("uav_ugv_mode", false); 
        this->declare_parameter<double>("max_speed", 1.5); 
        this->declare_parameter<double>("kp_linear", 1.5); 
        this->declare_parameter<double>("kp_angular", 1.0); 
        this->declare_parameter<double>("max_steering", 0.5); 
        this->declare_parameter<double>("yaw_tight_tolerance", 1.0); 
        this->declare_parameter<double>("yaw_loose_tolerance", 0.5); 
        this->declare_parameter<double>("tracking_radius", 0.05); 
        this->declare_parameter<bool>("use_fast_planner", false); 
        this->declare_parameter<bool>("rescue_mode", false); 
        // 读取参数
        bool uav_ugv_mode = this->get_parameter("uav_ugv_mode").as_bool();
        control_params_.max_speed  = this->get_parameter("max_speed").as_double();
        control_params_.kp_linear = this->get_parameter("kp_linear").as_double();
        control_params_.kp_angular = this->get_parameter("kp_angular").as_double();
        control_params_.max_steering = this->get_parameter("max_steering").as_double();
        YAW_TIGHT_TOLERANCE = this->get_parameter("yaw_tight_tolerance").as_double();
        YAW_LOOSE_TOLERANCE = this->get_parameter("yaw_loose_tolerance").as_double();
        tracking_radius = this->get_parameter("tracking_radius").as_double();
        use_fast_planner= this->get_parameter("use_fast_planner").as_bool();
        rescue_mode= this->get_parameter("rescue_mode").as_bool();
        if(uav_ugv_mode)    //根据模式选择是否需要飞机状态才能动
        {
            uav_takeoff=false;
            uav_landed=false;
        }
        else
        {
            uav_takeoff=true;
            uav_landed=true;
        }
        RCLCPP_INFO_STREAM(this->get_logger(),
            "uav_ugv_mode: " << std::boolalpha << uav_ugv_mode
            << " | max_speed: " << control_params_.max_speed
            << " | kp_linear: " << control_params_.kp_linear
            << " | kp_angular: " << control_params_.kp_angular
            << " | max_steering: " << control_params_.max_steering
            << " | yaw_tight_tolerance: " << YAW_TIGHT_TOLERANCE
            << " | yaw_loose_tolerance: " << YAW_LOOSE_TOLERANCE
            << " | tracking_radius: " << tracking_radius
            << " | use_fast_planner: " << std::boolalpha << use_fast_planner
            << " | rescue_mode: " << std::boolalpha << rescue_mode
        );
        get_waypoint_file_name(waypoint_file_name);
        RCLCPP_INFO(this->get_logger(), "Tracking node initialized");
        running_ = true;
        std::filesystem::remove("/home/khadas/roaf3d_ws_loop/waypoints_processed.yaml");      //删除一下伤员模式的waypoint文件 
        background_thread_ = std::thread(&TrackingNode::background_loop, this);
    }
    ~TrackingNode() {
        running_ = false;
        if (background_thread_.joinable()) {
          background_thread_.join();
        }
    }

private:
    // 成员变量
    std::thread background_thread_;
    std::atomic<bool> running_;
    geometry_msgs::msg::Pose ugv_pose;
    geometry_msgs::msg::Twist ugc_twist;
    std::vector<int8_t> rc_channels_;
    double ugv_yaw, ugv_pitch, ugv_roll;
    std::queue<std::tuple<tf2::Vector3, double, bool>> way_point_queue;
    tf2::Vector3 target_position; 
    tf2::Vector3 ugv_p;  
    // 路径点文件路径
    std::string waypoint_file_name;     
    double target_yaw;
    double target_distance;      
    bool wait=false;
    bool cmd_vel_pub_flag=false;
    bool uav_takeoff=false;
    bool uav_landed=false;
    double tracking_radius=0.05;
    bool use_fast_planner=false;
    bool reverse_parking=false;                 //全向车特有的 会在最后一个点倒车到充电桩
    bool rescue_mode=false;
    double max_speed;
    double YAW_TIGHT_TOLERANCE = 3.0 * M_PI / 180.0;  // ±3度
    double YAW_LOOSE_TOLERANCE = 10.0 * M_PI / 180.0; // ±10度
    int way_point_num=0;                //当前正在跑哪个点
    int way_point_total_num=0;          //要跑的总点数 
    // 状态变量（类成员）
    enum class NavState { YAW_ADJUSTMENT, POSITION_ADJUSTMENT };
    NavState nav_state_ = NavState::YAW_ADJUSTMENT;
    // PID参数
    struct {
        double kp_linear = 1.5;
        double kp_angular = 1.0;
        double max_speed = 0.8;           // m/s
        double max_steering = 3.5;        // rad
        double wheelbase = 0.4;      // 轴距 (m)
        double min_lookahead = 0.3;  // 最小前瞻距离 (建议0.3-0.5m)
    } control_params_;
    uint8_t swb_state=1;
    enum Ch9State { NEUTRAL, NEGATIVE, TRIGGERED } ch9_state_ = NEUTRAL;
    enum SWBState { OFFBOARD, MANUAL, MANUAL_1 } swb_state_ = OFFBOARD;
    // ROS2接口
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ugv_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Int8MultiArray>::SharedPtr rc_channel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr get_waypoint_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr ugv_mode_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr uav_control_pub_;
    rclcpp::Subscription<std_msgs::msg::Int8MultiArray>::SharedPtr uav_status_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr watpoints_pub_;
    // 订阅车的位姿
    void ugvpose_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // 获取当前位置和姿态
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        double z = msg->pose.pose.position.z;
        double ox = msg->pose.pose.orientation.x;
        double oy = msg->pose.pose.orientation.y;
        double oz = msg->pose.pose.orientation.z;
        double ow = msg->pose.pose.orientation.w;
        ugv_p.setValue(x, y, z);
        // 位置
        ugv_p.setValue(x, y, z);
        //偏航角
        ugv_yaw = atan2(2.0 * (ow * oz + ox * oy), 1.0 - 2.0 * (oy * oy + oz * oz));
        // 俯仰角 (Pitch)
        ugv_pitch = asin(2.0 * (ow * oy - oz * ox));
        // 滚转角 (Roll)
        ugv_roll = atan2(2.0 * (ow * ox + oy * oz), 1.0 - 2.0 * (ox * ox + oy * oy));
    }
    // 订阅无人机状态
    void uavstatus_callback(const std_msgs::msg::Int8MultiArray::SharedPtr msg) {
        if (msg->data.size() >= 2) {
            bool is_airborne = (msg->data[0] != 0);
            bool is_landed = (msg->data[1] != 0);
            if (is_airborne) {
                uav_takeoff=true;// 车开始任务
                RCLCPP_INFO(this->get_logger(), "Received uav takeoff!");
            }
            if (is_landed) {
                uav_landed=true;// 车最后移动
                RCLCPP_INFO(this->get_logger(), "Received uav land!");
            }
        }
    }
    // 将航点队列保存到 YAML 文件
    void save_waypoints(const std::string& file_path, const tf2::Vector3& position, double yaw, bool capture) {
        try {
            // 读取现有的 YAML 文件
            YAML::Node config;
            if (std::ifstream(file_path)) {
                config = YAML::LoadFile(file_path);
            }
            // 如果没有找到 "waypoints" 节点，初始化一个空数组
            if (!config["waypoints"]) {
                config["waypoints"] = YAML::Node(YAML::NodeType::Sequence);
            }
            // 创建新的航点并追加到 "waypoints" 中
            YAML::Node wp_node;
            wp_node["point"]["x"] = position.x();
            wp_node["point"]["y"] = position.y();
            wp_node["point"]["z"] = position.z();
            wp_node["yaw"] = yaw;
            wp_node["capture"] = capture;
            config["waypoints"].push_back(wp_node);  // 追加新航点
            // 保存更新后的内容到文件
            std::ofstream fout(file_path);
            fout << config;  // 写入 YAML 数据
            fout.close();
            RCLCPP_INFO(this->get_logger(), "write yaml file success");
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to save YAML file: %s", e.what());
        }
    }
    // 从 YAML 文件读取航点队列
    void load_waypoints(const std::string& file_path) {
        try {
        YAML::Node config = YAML::LoadFile(file_path);
        for (const auto& wp_node : config["waypoints"]) {
            // 读取坐标和其他信息
            double x = wp_node["point"]["x"].as<double>();
            double y = wp_node["point"]["y"].as<double>();
            double z = 0.0;//wp_node["point"]["z"].as<double>();
            double yaw = wp_node["yaw"].as<double>();
            //double time = wp_node["time"].as<double>();
            bool capture = wp_node["capture"].as<bool>();
            // 创建 tf2::Vector3
            tf2::Vector3 position(x, y, z);
            // 将读取的数据存入队列
            add_waypoint(way_point_queue,position, yaw, capture);
            way_point_total_num = way_point_queue.size();               //刷新总点数
        }
        } catch (const YAML::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load YAML file: %s", e.what());
        }
    }
    // 获取航点存储的文件路径
    void get_waypoint_file_name(std::string& file_path)
    {
        // 加载 YAML 配置文件
        std::string config_path="/home/khadas/roaf3d_ws_loop/src/ugv_tracking/config/config.yaml";
        YAML::Node config;
        try {
            config = YAML::LoadFile(config_path);
        } catch (const YAML::BadFile& e) {
            RCLCPP_ERROR(this->get_logger(), "配置文件加载失败: %s", e.what());
            return;
        }
        // 从配置文件中读取 priorfilename
        if (!config["priorfilename"]) {
            RCLCPP_ERROR(this->get_logger(), "配置文件中缺少 priorfilename 字段。");
            return;
        }
        std::string prior_filename = config["priorfilename"].as<std::string>();
        file_path = "/home/khadas/prior_map/waypoints/" + prior_filename + "/waypoints_" + prior_filename + ".yaml";
        RCLCPP_INFO_STREAM(this->get_logger(), "file_path : " << file_path ); 
        // 确保目录存在，如果不存在则创建
        namespace fs = std::filesystem;
        fs::path dir_path = fs::path("/home/khadas/prior_map/waypoints/" + prior_filename + "/").parent_path();  // 提取目录部分
        if (!fs::exists(dir_path)) {
            fs::create_directories(dir_path);  // 递归创建目录
            RCLCPP_INFO(this->get_logger(), "创建目录: %s", dir_path.string().c_str());
        }
    }
    // 发送起飞指令
    void allow_takeoff() {
        auto msg = std_msgs::msg::Int8MultiArray();
        msg.data = {1, 0, 0, 0, 0, 0, 0, 0}; // 允许起飞
        uav_control_pub_->publish(msg);
    }
    // 发送降落指令
    void allow_landing() {
        auto msg = std_msgs::msg::Int8MultiArray();
        msg.data = {0, 1, 0, 0, 0, 0, 0, 0}; // 允许降落
        uav_control_pub_->publish(msg);
    }
    // 发布控制指令
    void TwistCmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        if(cmd_vel_pub_flag)
        {
            cmd_vel_pub_->publish(*msg);
            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),100,  // 100毫秒间隔
                "State tracking -------------------------------------- \n"
                "target_position = (%.2f, %.2f, %.2f), \n"
                "ugv_p = (%.2f, %.2f, %.2f), \n"
                "cmd_vel=(linear.x=%.2f, angular.z=%.2f)\n"
                "target_distance = %.2f\n"
                "ugv_yaw = %.2f \n"
                "way_point_num = %d \n",
                target_position.x(), target_position.y(), target_position.z(),
                ugv_p.x(), ugv_p.y(), ugv_p.z(),
                msg->linear.x, msg->angular.z,
                target_distance,
                ugv_yaw,
                way_point_num
            );
        }
        else
        {
            if(!reverse_parking)            //非倒车模式下 强行停止不动
            {
                auto zero_msg = std::make_unique<geometry_msgs::msg::Twist>();
                zero_msg->linear.x = 0.0;
                zero_msg->linear.y = 0.0;
                zero_msg->linear.z = 0.0;
                zero_msg->angular.x = 0.0;
                zero_msg->angular.y = 0.0;
                zero_msg->angular.z = 0.0;
                cmd_vel_pub_->publish(std::move(zero_msg));
                RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000, "cmd_vel stop!" );
            }
        }     
    }
    // 订阅底层驱动或者yhs车的模式
    void UgvMode_Callback(const std_msgs::msg::UInt8 msg) {
        static uint8_t last_swb_state = 0;  
        if (msg.data != last_swb_state) {   // 仅当状态变化时处理
            last_swb_state = msg.data;      // 更新状态缓存
            switch (msg.data) {
                case 1:
                    swb_state = MANUAL;
                    RCLCPP_INFO(this->get_logger(), "SWB_state changed to: MANUAL");
                    break;
                case 0:
                    swb_state = OFFBOARD;
                    RCLCPP_INFO(this->get_logger(), "SWB_state changed to: OFFBOARD");
                    break;
                case 2:
                    swb_state = OFFBOARD;
                    RCLCPP_INFO(this->get_logger(), "SWB_state changed to: OFFBOARD");
                    break;
                default:
                    RCLCPP_INFO(this->get_logger(), "SWB_state changed to: Unknown (%d)", msg.data);
            }
        }
    }
    // 采点函数
    void GetWaypoint_Callback(const std_msgs::msg::Bool msg)
    {
        static bool start_file_flag=false;
        if(!start_file_flag)
        {
            start_file_flag=true;
            //删除路径点文件
            std::filesystem::remove(waypoint_file_name);
            //std::filesystem::remove("/home/khadas/roaf3d_ws_loop/waypoints.yaml");
            RCLCPP_INFO_STREAM(this->get_logger(), "remove old waypoint!" );
        }
        //save_waypoints("/home/khadas/roaf3d_ws_loop/waypoints.yaml",ugv_p,ugv_yaw,false);
        save_waypoints(waypoint_file_name,ugv_p,ugv_yaw,false);
        RCLCPP_INFO(this->get_logger(), "Waypoint added by server!");
    }
    // 松林车的遥控器通道订阅
    void rc_channel_callback(const std_msgs::msg::Int8MultiArray::SharedPtr msg) {
        if (msg->data.size() == 6) 
        {
            // 解析RC通道数据 
            rc_channels_ = msg->data;
            // 通道9状态机检测
            int8_t current_ch9 = rc_channels_[5];
            static int8_t last_swb_value_ = -1;  // 记录上一次swb的值
            static bool start_file_flag=false;
            switch(ch9_state_) {
                case NEUTRAL:
                    if(current_ch9 <= -50) {  // 进入负值区域
                        ch9_state_ = NEGATIVE;
                        //RCLCPP_DEBUG(this->get_logger(), "Ch9 entered negative zone");
                    }
                    break;
                case NEGATIVE:
                    if(current_ch9 >= -10 && current_ch9 <= 10) {  // 回到中立区
                        ch9_state_ = TRIGGERED;
                        //add_waypoint(way_point_queue,ugv_p,ugv_yaw,false);    // 触发添加航点
                        if(!start_file_flag)
                        {
                            start_file_flag=true;
                            //删除路径点文件
                            std::filesystem::remove(waypoint_file_name);
                            //std::filesystem::remove("/home/khadas/roaf3d_ws_loop/waypoints.yaml");
                            RCLCPP_INFO_STREAM(this->get_logger(), "remove old waypoint!" );
                        }
                        //save_waypoints("/home/khadas/roaf3d_ws_loop/waypoints.yaml",ugv_p,ugv_yaw,false);
                        save_waypoints(waypoint_file_name,ugv_p,ugv_yaw,false);
                        RCLCPP_INFO(this->get_logger(), "Waypoint added by Ch9 trigger");
                    }
                    break;
                case TRIGGERED:
                    if(abs(current_ch9) > 20) {  // 确保已经离开中立区
                        ch9_state_ = NEUTRAL;
                    }
                    break;
            }
        }
        if (msg->data.size() >= 10) 
        {
            // 解析RC通道数据 
            rc_channels_ = msg->data;
            // 通道9状态机检测
            int8_t current_swb = rc_channels_[1];
            int8_t current_ch9 = rc_channels_[8];
            static int8_t last_swb_value_ = -1;  // 记录上一次swb的值
            static bool start_file_flag=false;
            switch(ch9_state_) {
                case NEUTRAL:
                    if(current_ch9 <= -50) {  // 进入负值区域
                        ch9_state_ = NEGATIVE;
                        //RCLCPP_DEBUG(this->get_logger(), "Ch9 entered negative zone");
                    }
                    break;
                case NEGATIVE:
                    if(current_ch9 >= -10 && current_ch9 <= 10) {  // 回到中立区
                        ch9_state_ = TRIGGERED;
                        //add_waypoint(way_point_queue,ugv_p,ugv_yaw,false);    // 触发添加航点
                        if(!start_file_flag)
                        {
                            start_file_flag=true;
                            //删除路径点文件
                            std::filesystem::remove(waypoint_file_name);
                            //std::filesystem::remove("/home/khadas/roaf3d_ws_loop/waypoints.yaml");
                            RCLCPP_INFO_STREAM(this->get_logger(), "remove old waypoint!" );
                        }
                        //save_waypoints("/home/khadas/roaf3d_ws_loop/waypoints.yaml",ugv_p,ugv_yaw,false);
                        save_waypoints(waypoint_file_name,ugv_p,ugv_yaw,false);
                        RCLCPP_INFO(this->get_logger(), "Waypoint added by Ch9 trigger");
                    }
                    break;
                case TRIGGERED:
                    if(abs(current_ch9) > 20) {  // 确保已经离开中立区
                        ch9_state_ = NEUTRAL;
                    }
                    break;
            }
            if(current_swb!=last_swb_value_)
            {
                switch(current_swb) {
                    case 2:
                        swb_state= OFFBOARD;
                        RCLCPP_INFO(this->get_logger(), "SWB_state: OFFBOARD");
                        break;
                    case 1:
                        swb_state= MANUAL;
                        RCLCPP_INFO(this->get_logger(), "SWB_state: MANUAL");
                        break;
                    case 3:
                        swb_state= MANUAL_1;
                        RCLCPP_INFO(this->get_logger(), "SWB_state: MANUAL_1");
                        start_file_flag=false;              //复原路径点读写标志量 允许删掉旧路径点
                        break;
                }
            }
            last_swb_value_= current_swb;
        }
    }
    // 添加一个点到队列的函数
    void add_waypoint(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue, const tf2::Vector3& position, double yaw, bool wait) {
        point_queue.push(std::make_tuple(position, yaw, wait));
    }
    // 获取并移除队列中的下一个点
    bool get_next_waypoint(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue, tf2::Vector3& position, double& yaw, bool& wait) {
        if (!point_queue.empty()) {
            std::tie(position, yaw, wait) = point_queue.front(); // 获取队首点
            point_queue.pop(); // 从队列中移除该点
            return true;
        }
        return false;
    }
    // 输出队列中所有点的函数
    void print_all_waypoints(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue) const {
        // 创建队列的副本来遍历，以免修改原始队列
        std::queue<std::tuple<tf2::Vector3, double, bool>> temp_queue = point_queue;
        RCLCPP_INFO(this->get_logger(), "Printing all waypoints in the queue:");
        while (!temp_queue.empty()) {
            tf2::Vector3 position;
            double yaw;
            bool wait;
            // 获取队首点并打印
            std::tie(position, yaw, wait) = temp_queue.front();
            RCLCPP_INFO_STREAM(this->get_logger(), "Position: (" << position.x() << ", " << position.y() << ", " << position.z() << "), Yaw: " << yaw << ", wait:" << wait);
            // 移除队首点
            temp_queue.pop();
        }
    }
    // 清空队列
    void clear_all_waypoints(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue) {
        // 通过循环逐个弹出队列元素直到队列为空
        while (!point_queue.empty()) {
            point_queue.pop();
        }
        RCLCPP_INFO(this->get_logger(), "All waypoints have been cleared from the queue.");
    }
    // 角度归一化到[-π, π]
    double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }
    // 计算控制指令
    geometry_msgs::msg::Twist calculate_ackermann_cmd()
    {
        geometry_msgs::msg::Twist cmd;
        // 计算与目标点的全局误差向量
        tf2::Vector3 error = target_position - ugv_p;
        double distance = hypot(error.x(), error.y());
        // 当前车头朝向
        double current_yaw = ugv_yaw;
        // 将误差转换到车体坐标系（前为 +x，左为 +y）
        double dx = error.x() * cos(current_yaw) + error.y() * sin(current_yaw);
        double dy = -error.x() * sin(current_yaw) + error.y() * cos(current_yaw);
        double angle_to_target = atan2(dy, dx);  // 相对车体的角度误差
        // 简单比例控制
        double linear_speed = std::min(distance * control_params_.kp_linear, control_params_.max_speed); // 线速度与距离成正比
        double angular_speed = std::clamp(angle_to_target * control_params_.kp_angular, -control_params_.max_steering, control_params_.max_steering);       // 角速度与偏差角成正比
        // 到达目标附近时停止
        if (distance < tracking_radius) {
            cmd.linear.x = 0;
            cmd.angular.z = 0;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
            "Target reached!");
            //allow_takeoff();
        } else {
            cmd.linear.x = linear_speed;
            cmd.angular.z = angular_speed;
        }
        return cmd;
    }   
    geometry_msgs::msg::Twist calculate_omni_cmd() {
        geometry_msgs::msg::Twist cmd;
        // 1. 坐标系转换
        double current_yaw = ugv_yaw;
        tf2::Vector3 error_global = target_position - ugv_p;
        // 旋转误差向量到车体坐标系
        double dx = error_global.x() * cos(current_yaw) + error_global.y() * sin(current_yaw);
        double dy = -error_global.x() * sin(current_yaw) + error_global.y() * cos(current_yaw);
        double distance = sqrt(dx*dx + dy*dy);
        // 2. 角度计算（车体坐标系）
        double yaw_error = normalize_angle(target_yaw - current_yaw);
        // 3. 控制阶段判断
        // 4. 分阶段控制（基于车体坐标系）
        switch(nav_state_) {
            case NavState::YAW_ADJUSTMENT: {
                // 纯旋转控制
                cmd.linear.x = 0;
                cmd.linear.y = 0;
                cmd.angular.z = std::clamp(
                    1.0 * yaw_error,
                    -control_params_.max_steering,
                    control_params_.max_steering
                );
                // 检查是否满足转向精度
                if (fabs(yaw_error) < YAW_TIGHT_TOLERANCE) {
                    nav_state_ = NavState::POSITION_ADJUSTMENT;
                    RCLCPP_INFO(this->get_logger(), "Yaw aligned, start moving");
                }
                break;
            }
            case NavState::POSITION_ADJUSTMENT: {
                // 矢量速度控制
                if (distance >= 0.01) {
                    // 计算期望速度
                    double desired_vx = control_params_.kp_linear * dx;
                    double desired_vy = control_params_.kp_linear * dy;
                    // 矢量限速
                    double desired_speed = hypot(desired_vx, desired_vy);
                    if (desired_speed > control_params_.max_speed) {
                        double scale = control_params_.max_speed / desired_speed;
                        desired_vx *= scale;
                        desired_vy *= scale;
                    }
                    cmd.linear.x = desired_vx;
                    cmd.linear.y = desired_vy;
                    // 检查角度是否超限
                    if (fabs(yaw_error) > YAW_LOOSE_TOLERANCE) {
                        nav_state_ = NavState::YAW_ADJUSTMENT;
                        RCLCPP_WARN(this->get_logger(), "Yaw deviation detected, realigning");
                    }
                } else {
                    // 到达目标位置
                    cmd.linear.x = 0;
                    cmd.linear.y = 0;
                    cmd.angular.z = 0;
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                        "Target reached!");
                }
                break;
            }
        }
        RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,  // 每100ms输出一次
        "\n"
        "===== Navigation Status =====\n"
        "Current Position: (%.2f, %.2f, %.2f)\n"
        "Target Position:  (%.2f, %.2f, %.2f)\n"
        "Distance Error:   %.2f m\n"
        "Dx: %.2f, Dy: %.2f\n"
        "Control Output:\n"
        "  Linear Speed X:   %.2f m/s\n"
        "  Linear Speed Y:   %.2f m/s\n"
        "  Angular Speed:  %.2f rad/s (Steering: %.2f°)\n"
        "============================",
        // 当前位置
        ugv_p.x(), ugv_p.y(), ugv_p.z(),
        // 目标位置
        target_position.x(), target_position.y(), target_position.z(),
        // 误差计算
        distance,
        dx,dy,
        // 控制输出
        cmd.linear.x,
        cmd.linear.y,
        cmd.angular.z, cmd.angular.z * 180.0/M_PI  // 转向角可视化
        );
        return cmd;
    }
    void publish_path(const std::vector<std::tuple<double, double, double, double>>& waypoints)
    {
        geometry_msgs::msg::PoseStamped pose_stamped;
       
        for (const auto& [x, y, z, yaw] : waypoints)
        {
            //pose_stamped.header.stamp = ;
            pose_stamped.header.frame_id = "map";
            pose_stamped.pose.position.x = x;
            pose_stamped.pose.position.y = y;
            pose_stamped.pose.position.z = 0;
            tf2::Quaternion q;
            q.setRPY(0, 0, yaw);  // 只设置偏航角
            pose_stamped.pose.orientation = tf2::toMsg(q);
        }
        // {
        //     geometry_msgs::msg::PoseStamped pose_stamped;
        //     pose_stamped.header = path_msg.header;
        //     pose_stamped.pose.position.x = x;
        //     pose_stamped.pose.position.y = y;
        //     if(rescue_mode){
        //         pose_stamped.pose.position.z = 0;       //救援模式利用飞机规划的路径走 z强行给0
        //     }
        //     else{
        //         pose_stamped.pose.position.z = z;
        //     }
        //     tf2::Quaternion q;
        //     q.setRPY(0, 0, yaw);  // 只设置偏航角
        //     pose_stamped.pose.orientation = tf2::toMsg(q);
        //     path_msg.pose.push_back(pose_stamped);
        // }

        watpoints_pub_->publish(pose_stamped);
        RCLCPP_INFO(this->get_logger(), "Published path with %zu waypoints", waypoints.size());
    }

    void background_loop() {
        rclcpp::Rate rate(50);  // 50 Hz
        static bool start_tracking=false;
        static bool pub_f=false;
        while (rclcpp::ok() && running_) {
            switch(swb_state)
            {
                case OFFBOARD:{
                    //获取点坐标 跑点
                    if(!start_tracking){    
                        if(rescue_mode)         //伤员救援模式 
                        {
                            if(std::filesystem::exists("/home/khadas/roaf3d_ws_loop/waypoints_processed.yaml"))        //文件有效
                            {
                                RCLCPP_INFO(this->get_logger(), "Get uav waypoint!");
                                load_waypoints("/home/khadas/roaf3d_ws_loop/waypoints_processed.yaml");   
                                uav_takeoff=true;
                                uav_landed=true;
                            }
                            else
                            {
                                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                        "Rescue_Mode! Waiting for uav waypoint!");
                                allow_takeoff();
                                continue;       //没有飞机传过来的文件 就跳过本次循环 原地等待
                            }
                        }
                        else                   //常规跑点模式
                        {
                            load_waypoints(waypoint_file_name); 
                        }
                        print_all_waypoints(way_point_queue);
                        if(get_next_waypoint(way_point_queue,target_position,target_yaw,wait))
                        {
                            pub_f=false;
                            way_point_num++;            
                            start_tracking=true;
                            cmd_vel_pub_flag=true;
                            RCLCPP_INFO(this->get_logger(), "enable cmd_vel pub!"); 
                            RCLCPP_INFO(this->get_logger(), "Start Tracking!");   
                        }
                    }else{
                        if(uav_takeoff)
                        {
                            cmd_vel_pub_flag=true;
                            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000,  // 时间间隔（毫秒）
                                "enable cmd_vel pub!"
                            );
                            bool is_penultimate_point = (way_point_queue.size() == 1); //倒数第二个点 降落点的判定
                            target_distance = ugv_p.distance(target_position);      // 计算当前点与目标点的距离
                            if( target_distance <= tracking_radius )
                            {                                
                                if(is_penultimate_point && !uav_landed)             // 倒数第二个点  降落点
                                {
                                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                    "Waiting for uav land");
                                    allow_landing();
                                    cmd_vel_pub_flag=false;         //原地等待
                                    RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000,  // 时间间隔（毫秒）
                                        "disable cmd_vel pub!"
                                    );
                                }
                                else
                                {
                                    cmd_vel_pub_flag=true;
                                    RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),1000,  // 时间间隔（毫秒）
                                        "enable cmd_vel pub!"
                                    );
                                    //切换点
                                    if( get_next_waypoint(way_point_queue,target_position,target_yaw,wait))   //获取成功         way_point
                                    {
                                        pub_f=false;
                                        way_point_num++;
                                        target_distance = ugv_p.distance(target_position);     //更新距离
                                    }
                                    else
                                    {
                                        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                        "Tracking finished!");
                                    }
                                }
                            }
                            else
                            {
                                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                "Tracking!");
                                RCLCPP_INFO(this->get_logger(), "distance:  %f", target_distance);
                            }
                        }
                        else{
                            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                            "Waiting for uav takeoff!");
                        }
                    }
                    if(!use_fast_planner)       //不用避障
                    {
                        if(way_point_queue.size() == 0)                 //跑最后一个点 采用全向模式倒车进去
                        {
                            cmd_vel_pub_flag=false; 
                            auto cmd_vel = calculate_ackermann_cmd();
                            cmd_vel_pub_->publish(cmd_vel);
                            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 100, 
                            // "Reverse parking!");
                            //reverse_parking=true;         //全向车特有的最后一个点会原地旋转➕倒车
                        }
                        else
                        {
                            //reverse_parking=false;
                            auto cmd_vel = calculate_ackermann_cmd();
                            cmd_vel_pub_->publish(cmd_vel);
                        }
                        target_distance=ugv_p.distance(target_position);   
                        if(target_distance <= tracking_radius && way_point_num == 1 && !uav_takeoff)    //到达第一个点 放飞飞机 并且不动
                        {
                            allow_takeoff();
                            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 100, 
                            "Send takeoff signal!");
                            cmd_vel_pub_flag=false; 
                            RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),100,  // 时间间隔（毫秒）
                                "disable cmd_vel pub!"
                            );
                        }
                    }
                    else                        //用避障
                    {
                        // if(way_point_queue.size() == 0)                 //跑最后一个点 采用全向模式倒车进去
                        // {
                        //     cmd_vel_pub_flag=false; 
                        //     auto cmd_vel = calculate_ackermann_cmd();
                        //     cmd_vel_pub_->publish(cmd_vel);
                        //     RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 100, 
                        //     "Reverse parking!");
                        //     reverse_parking=true;         //全向车特有的最后一个点会原地旋转➕倒车
                        // }
                        // else
                        // {
                            //reverse_parking=false;
                            std::vector<std::tuple<double, double, double, double>> waypoints = {
                                std::make_tuple(target_position.x(), target_position.y(), target_position.z(), target_yaw)
                            };
                            if(rescue_mode)
                            {
                                waypoints = {
                                    std::make_tuple(target_position.x(), target_position.y(), 0.01, target_yaw)        //飞机规划出来的路径 单独z设置为0       
                                };
                            }
                           
                            if(!pub_f)
                            {
                                pub_f=true;
                                publish_path(waypoints);
                            }

                            target_distance=ugv_p.distance(target_position);   
                            if(target_distance <= tracking_radius && way_point_num == 1 && !uav_takeoff)    //到达第一个点 放飞飞机 并且不动
                            {
                                allow_takeoff();
                                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 100, 
                                "Send takeoff signal!");
                                cmd_vel_pub_flag=false; 
                                RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),100,  // 时间间隔（毫秒）
                                    "disable cmd_vel pub!"
                                );
                            }
                        //}
                    }
                    break;
                }
                case MANUAL:{
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "Manual mode!");
                    break;
                }
                case MANUAL_1:{
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "Manual_1 mode!");
                    start_tracking=false;
                    break;
                }
            }
            rate.sleep();  // 控制频率
        }
    }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackingNode>());
  rclcpp::shutdown();
  return 0;
}
