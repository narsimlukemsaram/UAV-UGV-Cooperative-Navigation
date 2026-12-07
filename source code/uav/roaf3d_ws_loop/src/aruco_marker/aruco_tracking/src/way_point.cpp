#include "tracking_node.h"

// 跑点函数
double tracking_node::runWaypoint(tf2::Vector3& dest_position, double dest_yaw, bool camera, int model)
{
    double delta_x = dest_position.x() - mav_p.x();         
    double delta_y = dest_position.y() - mav_p.y();   
    double delta_z = dest_position.z() - mav_p.z();   
    switch (model)                  //根据模式计算坐标偏差
    {
    case MODEL_TAKE_OFF: 
        RCLCPP_INFO_STREAM(this->get_logger(), "MODEL_TAKE_OFF");
        break;
    case MODEL_LANDING:
        if(!qrcode_cnt_start_ || !ugv_land_flag)      //还没识别到码 按照车的位置追踪
        {
            delta_z = dest_position.z() + landing_search_height - mav_p.z();    //在搜寻码的高度进行追踪
            RCLCPP_INFO_STREAM(this->get_logger(), "MODEL_LANDING -- tracking car");
        }
        else
        {
            delta_z = mav_p.z()-dest_position.z(); 
            RCLCPP_INFO_STREAM(this->get_logger(), "MODEL_LANDING -- tracking aruco");
        }
        break;
    case MODEL_TRACKING:
        delta_z = dest_position.z() - mav_p.z();
        RCLCPP_INFO_STREAM(this->get_logger(), "MODEL_TRACKING");
        break;
    default:
        break;
    }   
    // PID控制器
    static double delta_x_last,delta_y_last,delta_z_last = 0.0;
    static double delta_x_integral,delta_y_integral,delta_z_integral = 0.0;
    // 更新积分项（带限幅）
    delta_x_integral += delta_x;
    delta_y_integral += delta_y;
    delta_z_integral += delta_z;
    // 积分限幅
    delta_x_integral = fmax(fmin(delta_x_integral, Integral_sum), -Integral_sum);
    delta_y_integral = fmax(fmin(delta_y_integral, Integral_sum), -Integral_sum);
    delta_z_integral = fmax(fmin(delta_z_integral, Integral_sum), -Integral_sum);
    // PID计算
    double output_vx = P * delta_x + I * delta_x_integral + D * (delta_x - delta_x_last);
    double output_vy = P * delta_y + I * delta_y_integral + D * (delta_y - delta_y_last);
    double output_vz = P * delta_z + I * delta_z_integral + D * (delta_z - delta_z_last); 
    // 更新上一个误差
    delta_x_last = delta_x;
    delta_y_last = delta_y;            
    delta_z_last = delta_z;
    double velocity_magnitude = sqrt(output_vx * output_vx + output_vy * output_vy + output_vz * output_vz);
    // 检查是否超出最大速度限制
    if (velocity_magnitude > MAX_VEL_ABS) {     
        // 计算缩放因子
        double scaling_factor = MAX_VEL_ABS / velocity_magnitude;           //矢量限速
        // 按比例缩放速度矢量
        output_vx *= scaling_factor;
        output_vy *= scaling_factor;
        output_vz *= scaling_factor;
    }
    output_vx = limit_vel(output_vx);
    output_vy = limit_vel(output_vy);
    output_vz = limit_vel(output_vz);

    static double last_vx,last_vy,last_vz=0;

    double dvx = output_vx-last_vx;
    bool speeding_up=fabs(output_vx)>fabs(last_vx) && (output_vx * last_vx >=0 );
    double limit_x =speeding_up?0.05:0.5;
    if(dvx>limit_x)
        dvx=limit_x;
    else if(dvx<-limit_x)
        dvx=-limit_x;
    output_vx=last_vx+dvx;

    double dvy = output_vy-last_vy;
    speeding_up=fabs(output_vy)>fabs(last_vy) && (output_vy * last_vy >=0 );
    double limit_y =speeding_up?0.05:0.5;
    if(dvy>limit_y)
        dvy=limit_y;
    else if(dvy<-limit_y)
        dvy=-limit_y;
    output_vy=last_vy+dvy;

    double dvz = output_vz-last_vz;
    speeding_up=fabs(output_vz)>fabs(last_vz) && (output_vz * last_vz >=0 );
    double limit_z =speeding_up?0.05:0.5;
    if(dvz>limit_z)
        dvz=limit_z;
    else if(dvz<-limit_z)
        dvz=-limit_z;
    output_vz=last_vz+dvz;

    last_vx=output_vx; 
    last_vy=output_vy; 
    last_vz=output_vz; 

    switch (model)              //根据模式选择日志的内容 对于降落模式还有额外的处理
    {
    case MODEL_TAKE_OFF:
        RCLCPP_INFO_STREAM(this->get_logger(), "Take_off : " << dest_position.x() << "," << dest_position.y() << "," << dest_position.z());  
        break;
    case MODEL_TRACKING:
        RCLCPP_INFO_STREAM(this->get_logger(), "Targe : " << dest_position.x() << "," << dest_position.y() << "," << dest_position.z());  
        break;
    case MODEL_LANDING:
        if ( !qrcode_cnt_start_  || !ugv_land_flag){
            RCLCPP_INFO_STREAM(this->get_logger(), "Ugv_p : " << dest_position.x() << "," << dest_position.y() << "," << dest_position.z());  
        }
        else{
            if ( delta_z > 0.1 ) {
                output_vz = -std::abs(FALL_DOWN_VEL);    //高度不低于目标点才下降
            }
            if(delta_z <= 0.3)      //高度足够低 
            {
                output_vz=-0.35;             //给个向下的速度 遇到地面就锁定了
                if(take_off_state==true)
                {
                    auto request_arming = std::make_shared<mavros_msgs::srv::CommandBool::Request>();   // 锁定电机的信息
                    request_arming->value=false;            //锁定电机
                    auto result_feture_ = arming_client_->async_send_request(request_arming,
                        [this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future_arming){
                            auto response_arming =future_arming.get();
                            if(response_arming->success){
                                RCLCPP_INFO_STREAM(this->get_logger(), "Disarm successful, motors stop!" );
                                publish_uav_landed_status();
                                take_off_state=false;               //释放起飞状态
                                qrcode_cnt_start_=false;            //摄像头接受状态关闭
                                // const std::string script_path = "/home/khadas/roaf3d_ws_loop/kill_usb_cam_downward.sh"; // 关闭摄像头
                                // std::system(script_path.c_str());  
                                usb_cam_state=false;     
                                auto message = std_msgs::msg::Float32();                //控制pwm和io的话题
                                message.data=10;
                                servo_pwm_publisher_->publish(message);                 //让前置摄像头向前
                                message.data=0;
                                publish_uav_landed_status();
                                servo_pwm_publisher_->publish(message);                 //关灯
                                publish_uav_landed_status();
                                messages_send(mavros_msgs::msg::StatusText::INFO,"Disarm!");
                                publish_uav_landed_status();
                                messages_send(mavros_msgs::msg::StatusText::DEBUG,"Land: "+std::to_string(land_position.x())+","+std::to_string(land_position.y())+","+std::to_string(land_position.z()));
                                publish_uav_landed_status();
                                messages_send(mavros_msgs::msg::StatusText::DEBUG,"Posi: "+std::to_string(mav_p.x())+","+std::to_string(mav_p.y())+","+std::to_string(mav_p.z()));
                                publish_uav_landed_status();
                            }
                            else{
                                RCLCPP_INFO_STREAM(this->get_logger(), "Disarm failed!" );
                            }
                        }
                    );
                }
                RCLCPP_INFO_STREAM(this->get_logger(), "Decline finished! okokokokokok" );
            }
            //先平移，再下落 大码期间限定0.3m圆 小码0.2m圆
            if(delta_z>0.6 && sqrt( delta_x*delta_x + delta_y*delta_y ) > 0.3)
            {   
                output_vz=0;
                RCLCPP_INFO_STREAM(this->get_logger(), "distance too much! "<< sqrt( delta_x*delta_x + delta_y*delta_y ) );
            }
            if(delta_z<=0.6 && sqrt( delta_x*delta_x + delta_y*delta_y ) > 0.2)
            {   
                output_vz=0;
                RCLCPP_INFO_STREAM(this->get_logger(), "distance too much! "<< sqrt( delta_x*delta_x + delta_y*delta_y ) );
            }
            RCLCPP_INFO_STREAM(this->get_logger(), "Aruco : " << dest_position.x() << "," << dest_position.y() << "," << dest_position.z());  
        }
        break;
    default:
        break;
    }
    // 先旋转，角度误差小于设定值再开始平移和下落
    double yaw_error = dest_yaw - mav_yaw;                  // 计算角度误差
    if (yaw_error > M_PI) yaw_error -= 2 * M_PI;            // 保证误差在 [-π, π] 范围内
    if (yaw_error < -M_PI) yaw_error += 2 * M_PI;
    double yaw_error_degrees = yaw_error * (180.0 / M_PI);  // 将误差从弧度转换为度数
    double yaw_angle=0.0;
    model==MODEL_LANDING?yaw_angle=Fall_yaw_angle:yaw_angle=tracking_angle;     //根据模式确定角度限制
    if (fabs(yaw_error_degrees) > yaw_angle) {         // 检查误差绝对值是否大于 设定值 (这个角度是自己定的
        output_vz=0;
        if(model==MODEL_TRACKING)
        {
            output_vx=0;
            output_vy=0;
        }
        RCLCPP_INFO_STREAM(this->get_logger(), "mav_yaw : "<< mav_yaw );
        RCLCPP_INFO_STREAM(this->get_logger(), "des_yaw : "<< dest_yaw );
        RCLCPP_INFO_STREAM(this->get_logger(), "err_yaw : "<< yaw_error_degrees );
        RCLCPP_INFO_STREAM(this->get_logger(), "yaw_err too much! " );
    } 
    double yaw_rate_p=0.0;
    model==MODEL_LANDING?yaw_rate_p=Fall_yaw_p:yaw_rate_p=yaw_p;     //根据模式确定角度限制
    double yaw_rate = yaw_p * yaw_error;               //计算角速度
    if (yaw_rate > 1.0) yaw_rate = 1.0;         //角速度限幅
    if (yaw_rate < -1.0) yaw_rate = -1.0;
    RCLCPP_INFO_STREAM(this->get_logger(), "Local : " << mav_p.x() << "," << mav_p.y() << "," << mav_p.z()); 
    RCLCPP_INFO_STREAM(this->get_logger(), "Speed : " << output_vx << "," << output_vy << "," << output_vz);  
    uav_speed_control(output_vx, output_vy, output_vz, yaw_rate);
    return mav_p.distance(dest_position);
}

// 调用ego跑点
void tracking_node::runWaypointWithEgo(tf2::Vector3& dest_position)
{
    // 调用 EGO 跑点
    geometry_msgs::msg::PoseStamped ego_waypoint;
    // 填充 header 部分
    ego_waypoint.header.stamp = this->get_clock()->now();   // 当前时间戳
    ego_waypoint.header.frame_id = "odom";                  // 设置坐标系为 "odom"
    ego_waypoint.pose.position.x = dest_position.x();
    ego_waypoint.pose.position.y = dest_position.y();
    ego_waypoint.pose.position.z = dest_position.z();
    ego_waypoint.pose.orientation.w=target_yaw;
    ego_waypoint_publisher_->publish(ego_waypoint);
}

// 添加一个点到队列的函数
void tracking_node::addWaypoint(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue, const tf2::Vector3& position, double yaw, bool camera) {
    point_queue.push(std::make_tuple(position, yaw, camera));
}
// 获取并移除队列中的下一个点
bool tracking_node::getNextWaypoint(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue, tf2::Vector3& position, double& yaw, bool& camera) {
    if (!point_queue.empty()) {
        std::tie(position, yaw, camera) = point_queue.front(); // 获取队首点
        point_queue.pop(); // 从队列中移除该点
        return true;
    }
    return false;
}
// 输出队列中所有点的函数
void tracking_node::printAllWaypoints(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue) {
    // 创建队列的副本来遍历，以免修改原始队列
    std::queue<std::tuple<tf2::Vector3, double, bool>> temp_queue = point_queue;
    RCLCPP_INFO(this->get_logger(), "Printing all %zu waypoints in the queue:", temp_queue.size());
    messages_send(mavros_msgs::msg::StatusText::DEBUG,"Printing all "+std::to_string(temp_queue.size())+"waypoints in the queue:" );
    while (!temp_queue.empty()) {
        tf2::Vector3 position;
        double yaw;
        bool camera;
        // 获取队首点并打印
        std::tie(position, yaw, camera) = temp_queue.front();
        RCLCPP_INFO_STREAM(this->get_logger(), "Position: (" << position.x() << ", " << position.y() << ", " << position.z() << "), Yaw: " << yaw << ", camera:" << camera);
        messages_send(mavros_msgs::msg::StatusText::DEBUG,"Target_posi: "+std::to_string(position.x())+","+std::to_string(position.y())+","+std::to_string(position.z()));
        // 移除队首点
        temp_queue.pop();
    }
}
// 清空队列
void tracking_node::clearAllWaypoints(std::queue<std::tuple<tf2::Vector3, double, bool>>& point_queue) {
    // 通过循环逐个弹出队列元素直到队列为空
    while (!point_queue.empty()) {
        point_queue.pop();
    }
    RCLCPP_INFO(this->get_logger(), "All waypoints have been cleared from the queue.");
}
// 从 YAML 文件读取航点队列
void tracking_node::load_waypoints(const std::string& file_path) {
    try {
      YAML::Node config = YAML::LoadFile(file_path);
      for (const auto& wp_node : config["waypoints"]) {
        // 读取坐标和其他信息
        double x = wp_node["point"]["x"].as<double>();
        double y = wp_node["point"]["y"].as<double>();
        double z = wp_node["point"]["z"].as<double>();
        double yaw = wp_node["yaw"].as<double>();
        //double time = wp_node["time"].as<double>();
        bool capture = wp_node["capture"].as<bool>();
        
        // 创建 tf2::Vector3
        tf2::Vector3 position(x, y, z);
        
        // 将读取的数据存入队列
        addWaypoint(target_point_queue,position, yaw, capture);
      }
    } catch (const YAML::Exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load YAML file: %s", e.what());
    }
}
// 从server获取存储路径点的文件名
void tracking_node::get_waypoint_file_name(std::string& file_path)
{
    // 加载 YAML 配置文件
    std::string config_path="/home/khadas/roaf3d_ws_loop/src/aruco_marker/aruco_tracking/config/config.yaml";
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
    // 获取当前时间戳（秒形式）
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    long seconds = std::chrono::duration_cast<std::chrono::seconds>(duration).count();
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
// 将航点队列保存到 YAML 文件
void tracking_node::save_waypoints(const std::string& file_path, const tf2::Vector3& position, double yaw, bool capture) {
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
// 配合路径规划 轨迹点回调函数
void tracking_node::way_point_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) 
{
    // 从 PoseStamped 中提取 position 和 orientation
    tf2::Vector3 position(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    double yaw = 0.0, roll, pitch; // 固定 yaw 为 0
    // 如果需要，可以从 orientation 中计算 yaw（通过四元数转欧拉角）
    tf2::Quaternion quat(msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z, msg->pose.orientation.w);
    tf2::Matrix3x3(quat).getEulerYPR(yaw, pitch, roll); // yaw 就是转角
    if(debug_mode==0.0)
    {
        // 调用 addWaypoint 写入 循迹队列
        addWaypoint(target_point_queue,position, yaw, false);
    }
    else
    {
        target_position=position;  
        target_yaw=yaw;
        camera=false;
    }
    // 打印接收到的数据
    RCLCPP_INFO(this->get_logger(),
        "Received Pose: x=%.2f, y=%.2f, z=%.2f, yaw=%.2f. Queue size: %zu",
        msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, yaw, target_point_queue.size());   
}
// 配合路径规划 一系列轨迹点回调函数
void tracking_node::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    // 检查点云是否为空
    if (msg->data.empty()) {
        RCLCPP_WARN(this->get_logger(), "Received empty point cloud!");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Received point cloud with width: %u, height: %u", 
                msg->width, msg->height);
    // 使用 ROS 2 的 PointCloud2 迭代器解析 xyzi 数据
    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_intensity(*msg, "intensity");

    clearAllWaypoints(target_point_queue);                  //清空当前队列

    while (iter_x != iter_x.end()) {
        float x = *iter_x;
        float y = *iter_y;
        float z = *iter_z;
        float intensity = *iter_intensity;
        // 打印解析出来的 xyzi 数据
        RCLCPP_INFO(this->get_logger(), "Point: x=%.3f, y=%.3f, z=%.3f, intensity=%.3f", 
                    x, y, z, intensity);
        //这里解析出来了 写保存的逻辑 先清空队列再压入新数据

        // 从 PoseStamped 中提取 position 和 orientation
        tf2::Vector3 position(x, y, z);
        // 调用 addWaypoint 写入 循迹队列
        addWaypoint(target_point_queue,position, intensity, false);
        // 获取新的点
        // getNextWaypoint(target_point_queue,target_position,target_yaw,camera);

        ++iter_x;
        ++iter_y;
        ++iter_z;
        ++iter_intensity;
    }
}
