#include "tracking_node.h"
// 构造函数
tracking_node::tracking_node(std::string name) : Node(name)
{
    // 订阅无人机里程计信息	
    #define USE_MAVROS_GPS
    #ifdef  USE_MAVROS_GPS
    mavpose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(          //订阅飞控的位姿和速度信息
        //"/mavros/local_position/odom",
        "/mavros/odometry/out",
        rclcpp::SensorDataQoS(),
        std::bind(&tracking_node::mavpose_callback, this, std::placeholders::_1)
    );
    #else
    mavpose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/out/odom",
        rclcpp::SensorDataQoS(),
        std::bind(&tracking_node::mavpose_callback, this, std::placeholders::_1)
    );
    #endif
    // 订阅二维码识别情况
    tagpose_sub_ = this->create_subscription<aruco_msgs::msg::ArucoPose>(
        "/aruco_pose",
        100,
        std::bind(&tracking_node::tagpose_callback, this, std::placeholders::_1)
    );
    // 订阅无人机通道状态
    rc_sub_ = this->create_subscription<mavros_msgs::msg::RCIn>(
        "/mavros/rc/in",
        100,
        std::bind(&tracking_node::rc_callback, this, std::placeholders::_1)
    );
    // 订阅ego_planer发布的目标点信息
    way_point_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        //"/ego_output", 
        "/nouse1",
        10,
        std::bind(&tracking_node::way_point_callback, this, std::placeholders::_1)
    );   
    // 订阅ego_planer发布的系列目标点信息
    way_point_series_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        //"/ego_series_output", 
        "/nouse2",
        10,
        std::bind(&tracking_node::pointCloudCallback, this, std::placeholders::_1)
    );
    // 订阅地面机器人的位置
    ugvpose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(  
        "/out_ugv", 
        rclcpp::SensorDataQoS(),
        std::bind(&tracking_node::ugvpose_callback, this, std::placeholders::_1)
    );
    uav_control_sub_ = this->create_subscription<std_msgs::msg::Int8MultiArray>(
        "/ugv/control_flags", 
        rclcpp::SensorDataQoS(),
        std::bind(&tracking_node::uav_control_callback, this, std::placeholders::_1)
    );
    state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", 10,
      std::bind(&tracking_node::state_callback, this, std::placeholders::_1)
    );
    // 订阅电池状态
    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
        "/mavros/battery",  // 电池状态话题
        rclcpp::SensorDataQoS(),
        std::bind(&tracking_node::battery_callback, this, std::placeholders::_1)
    );
    // 锁定的服务
    arming_client_=this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    // 控制相机拍照的服务
    camera_client_ = this->create_client<camera::srv::SaveImage>("save_image");
    // 发布无人机控制指令
    uav_target_pub_ = this->create_publisher<mavros_msgs::msg::PositionTarget>("/mavros/setpoint_raw/local", 10);
    // QGC的log发布
    status_text_publisher_ = this->create_publisher<mavros_msgs::msg::StatusText>("/mavros/statustext/send", 10);
    // 舵机pwm发布
    servo_pwm_publisher_ = this->create_publisher<std_msgs::msg::Float32>("pwm_duty", 10);
    // 飞机状态发布
    uav_status_pub_ = this->create_publisher<std_msgs::msg::Int8MultiArray>("/uav/status_flags",10);
    // 采集到的点发布
    ego_waypoint_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/move_base_simple/goal", 10);
    // 获取路径点文件的路径
    get_waypoint_file_name(waypoint_file_name);
    // 读取外部参数
    this->declare_parameter<double>("P", 1.5);
    this->declare_parameter<double>("I", 0.0);
    this->declare_parameter<double>("D", 4.5);
    this->declare_parameter<double>("Integral_sum", 0.05);
    this->declare_parameter<double>("Fall_speed", 0.25);
    this->declare_parameter<double>("yaw_p", 1.0);   
    this->declare_parameter<double>("camera_time", 5.0);   
    this->declare_parameter<double>("over_time_s", 5.0);   
    this->declare_parameter<double>("max_vel_abs", 0.5);  
    this->declare_parameter<double>("norm_fly_height", 1.5);  
    this->declare_parameter<double>("Fall_yaw_p", 3.0);  
    this->declare_parameter<double>("Fall_yaw_angle", 0.0);
    this->declare_parameter<double>("tracking_radius", 0.10);
    this->declare_parameter<double>("tracking_angle", 10.0);
    this->declare_parameter<double>("big_mark_distance_y", -0.28413);
    this->declare_parameter<double>("big_mark_distance_z", -0.28413);
    this->declare_parameter<double>("small_mark_distance", 10.0);
    this->declare_parameter<double>("debug_mode", 0.0);
    this->declare_parameter<double>("landing_search_height", 0.0);
    this->declare_parameter<double>("tracking_mode", 0.0);
    this->declare_parameter<double>("uav_ugv_mode", 0.0);
    this->declare_parameter<double>("low_battery", 0.0);

    P = this->get_parameter("P").get_value<double>();
    I = this->get_parameter("I").get_value<double>();
    D = this->get_parameter("D").get_value<double>();
    Integral_sum = this->get_parameter("Integral_sum").get_value<double>();
    Fall_speed = this->get_parameter("Fall_speed").get_value<double>();
    yaw_p = this->get_parameter("yaw_p").get_value<double>();
    camera_time = this->get_parameter("camera_time").get_value<double>();
    over_time_s = this->get_parameter("over_time_s").get_value<double>();
    max_vel_abs = this->get_parameter("max_vel_abs").get_value<double>();
    norm_fly_height = this->get_parameter("norm_fly_height").get_value<double>();
    Fall_yaw_p = this->get_parameter("Fall_yaw_p").get_value<double>();
    Fall_yaw_angle = this->get_parameter("Fall_yaw_angle").get_value<double>();
    tracking_radius = this->get_parameter("tracking_radius").get_value<double>();
    tracking_angle = this->get_parameter("tracking_angle").get_value<double>();
    big_mark_distance_y = this->get_parameter("big_mark_distance_y").get_value<double>();
    big_mark_distance_z = this->get_parameter("big_mark_distance_z").get_value<double>();
    small_mark_distance = this->get_parameter("small_mark_distance").get_value<double>();
    debug_mode = this->get_parameter("debug_mode").get_value<double>();
    landing_search_height = this->get_parameter("landing_search_height").get_value<double>();
    tracking_mode = this->get_parameter("tracking_mode").get_value<double>();
    uav_ugv_mode = this->get_parameter("uav_ugv_mode").get_value<double>();
   // low_battery = this->get_parameter("low_battery").get_value<double>();
    
    RCLCPP_INFO_STREAM(this->get_logger(), 
    "PID Param P: " << P << " I: " << I << " D: " << D 
    << " Integral_sum: " << Integral_sum 
    << " Fall_speed: " << Fall_speed 
    << " yaw_p: " << yaw_p 
    << " camera_time: " << camera_time 
    << " over_time_s: " << over_time_s 
    << " max_vel_abs: " << max_vel_abs 
    << " norm_fly_height: " << norm_fly_height
    << " Fall_yaw_p: " << Fall_yaw_p 
    << " Fall_yaw_angle: " << Fall_yaw_angle
    << " tracking_radius: " << tracking_radius
    << " tracking_angle: " << tracking_angle
    << " big_mark_distance_y: " << big_mark_distance_y
    << " big_mark_distance_z: " << big_mark_distance_z
    << " small_mark_distance: " << small_mark_distance
    << " debug_mode: " << debug_mode
    << " landing_search_height: " << landing_search_height
    << " tracking_mode: " << tracking_mode
    << " uav_ugv_mode: " << uav_ugv_mode
//    << " low_battery: " << low_battery
    );
    // 初始化电量
    battery_percentage_ = 100.0;  // 初始化为100%
    force_low_battery_ = false;
    low_battery_mode_ = false;
    // 控制器句柄
    controller_handler_ =  std::thread(&tracking_node::controller_task, this);

}// 向qgc发送信息
void tracking_node::messages_send(uint8_t severity, const std::string& text)
{   
    mavros_msgs::msg::StatusText message_qgc;
    message_qgc.severity = severity; // severity 可以是 INFO, WARNING, ERROR 等
    message_qgc.text = text; // 自定义文本消息
    status_text_publisher_->publish(message_qgc);
}
// 电池回调函数
void tracking_node::battery_callback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
    battery_percentage_ = msg->percentage * 100.0;  // 将小数转换为百分比
    //RCLCPP_INFO(this->get_logger(), "Battery: %.2f%%", battery_percentage_);
}
// 向飞行器发送控制指令
void tracking_node::uav_speed_control(const double vx, const  double vy, const double vz, const double yaw_rate)
{
    mavros_msgs::msg::PositionTarget msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";           //参考坐标系为map
    msg.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;       //忽略位置、加速度信息 让PX4飞控自己处理
    msg.type_mask = mavros_msgs::msg::PositionTarget::IGNORE_PX +
                    mavros_msgs::msg::PositionTarget::IGNORE_PY +
                    mavros_msgs::msg::PositionTarget::IGNORE_PZ +
                    mavros_msgs::msg::PositionTarget::IGNORE_AFX +
                    mavros_msgs::msg::PositionTarget::IGNORE_AFY +
                    mavros_msgs::msg::PositionTarget::IGNORE_AFZ +
                    mavros_msgs::msg::PositionTarget::FORCE +                       //使用力控制
                    mavros_msgs::msg::PositionTarget::IGNORE_YAW;       
                    //mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;
    msg.velocity.x = vx;                //改变飞机的速度
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    msg.yaw_rate = yaw_rate;                      //改变飞机的偏航角
    uav_target_pub_->publish(msg);      //发布消息

}
// 向飞行器发送控制指令忽略Yaw
void tracking_node::uav_speed_control_without_yaw(const double vx, const  double vy, const double vz)
{
    mavros_msgs::msg::PositionTarget msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";    
    msg.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
    msg.type_mask = mavros_msgs::msg::PositionTarget::IGNORE_PX +
                    mavros_msgs::msg::PositionTarget::IGNORE_PY +
                    mavros_msgs::msg::PositionTarget::IGNORE_PZ +
                    mavros_msgs::msg::PositionTarget::IGNORE_AFX +
                    mavros_msgs::msg::PositionTarget::IGNORE_AFY +
                    mavros_msgs::msg::PositionTarget::IGNORE_AFZ +
                    mavros_msgs::msg::PositionTarget::FORCE +
                    mavros_msgs::msg::PositionTarget::IGNORE_YAW +
                    mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;

    msg.velocity.x = vx;
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    uav_target_pub_->publish(msg);
}

void tracking_node::arming()
{
    auto request_arming = std::make_shared<mavros_msgs::srv::CommandBool::Request>();   // 解锁电机的信息
    request_arming->value=true;            //解锁
    auto result_feture = arming_client_->async_send_request(request_arming,
        [this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future){
            auto response =future.get();
            if(response->success){
                RCLCPP_INFO_STREAM(this->get_logger(), "Armed successful, motors start!" );
                take_off_state=true;
                messages_send(mavros_msgs::msg::StatusText::INFO,"Armed!");
                arm_lock=false;
            }
            else{
                RCLCPP_INFO_STREAM(this->get_logger(), "Armed failed!" );
            }
        }
    );             
}
// 析构函数
tracking_node::~tracking_node()
{
    wait_for_all_tasks_finished();
}
// 等待线程结束
void tracking_node::wait_for_all_tasks_finished(void)
{
     // 线程停止
    stop_requested_ = true;
    // 等待线程结束
    if (controller_handler_.joinable())
    {
        controller_handler_.join();
    }
}
// 速度限制
double tracking_node::limit_vel(double x)
{
    if ( x > std::abs(MAX_VEL_ABS) ){
        x = std::abs(MAX_VEL_ABS);
    }
    if ( x < -1.0 * std::abs(MAX_VEL_ABS) ){
        x = -1.0 * std::abs(MAX_VEL_ABS);
    }
    return x;
}
// 判断二维码信息是否收到了
bool tracking_node::recv_new_qrcode_info(void)
{
    static unsigned int curr_cnt = 0;
    // 尚未启动二维码
    if ( !qrcode_cnt_start_ ){
        curr_cnt = 0;
    }
    // 二维码启动了
    bool res = ( qrcode_cnt_ != curr_cnt );
    if ( res ){
        curr_cnt = qrcode_cnt_;
    }
    return res;
}

// 判断是否有新的二维码数据
int tracking_node::recv_qrcode_overtime(void)
{
    double loop_rate_hz = 10;
    double loop_rete_ts = 1.0 / loop_rate_hz;
    static double over_cnt = 0;
    // 三种情况:1.有新的数据 2.没有新的数据但是未超时 3.没有新的数据但是已经超时了
    if ( !recv_new_qrcode_info() ){
        // 尚未接收到新的二维码信息
        over_cnt ++;    
        double curr_over_time_s = over_cnt * loop_rete_ts;
        if ( curr_over_time_s >= OVER_TIME_S ){
            // 已经超时了
            return 2;
        }else{
            return 1;
        }
    }else{
        // 收到了新的数据
        over_cnt = 0;
        return 0;
    }
}
void tracking_node::state_callback(std::shared_ptr<mavros_msgs::msg::State> msg)
{
    const std::string &mode = msg->mode;
    static int last_fly_mode=fly_model_;
    static bool last_offboard_state=offboard_state;
    if (mode == "ALTCTL") {
        offboard_state=false;
        if(last_offboard_state== true)      //从板外切换到了板内
        {
            last_fly_mode=fly_model_;       //记录下切换出来时的模式
        }
    fly_model_ = MODEL_UNLOCK;
    } else if (mode == "POSCTL") {
        offboard_state=false;
        if(last_offboard_state== true)      //从板外切换到了板内
        {
            last_fly_mode=fly_model_;       //记录下切换出来时的模式
        }
    fly_model_ = MODEL_UNLOCK;
    } else if (mode == "OFFBOARD") {
        offboard_state=true;
        if(last_offboard_state == false)        //从非板外切换到了板外
        {
            fly_model_=last_fly_mode;
        }
    } else {
    RCLCPP_INFO(this->get_logger(), "Current mode: %s (Unhandled mode)", mode.c_str());
    // offboard_state=false;
    // fly_model_ = MODEL_UNLOCK;
    }
    last_offboard_state=offboard_state;
}

// 遥控器通道消息回调函数
void tracking_node::rc_callback(const mavros_msgs::msg::RCIn::SharedPtr msg)
{
    // 获取channels数据
    const std::vector<uint16_t>& channels = msg->channels;
    uint16_t A_key = channels[9 - 1];                       // C键（强制低电量）
    uint16_t E_key = channels[5 - 1];                       // 左上角拨杆
    uint16_t unlock_key = channels[7 - 1];                  // A键
    uint16_t G_key = channels[10 - 1];                      //标记飞行点的按键 D键
    uint16_t C_key = channels[12 - 1];                      //标记拍照点的按键 右侧拨轮
    uint16_t P_key = channels[11 - 1];                      //控制舵机PWM的 左侧拨轮
    // 增加四个遥控器通道 内八打杆解锁
    // uint16_t R_horizontal  = channels[1 - 1];               //右 向内 - 1050
    // uint16_t R_vertical = channels[2 - 1];                  //右 向下 + 1950
    // uint16_t L_vertical = channels[3 - 1];                  //左 向下 - 1050
    // uint16_t L_horizontal  = channels[4 - 1];               //左 向内 + 1950
    static uint16_t E_key_state = 0;                        //置零 当切换为板外模式后可以产生跳变沿 切换模式用
    static uint16_t G_key_state = G_key;                    //防止启动的时候就采集一个点 因为一开始我也不晓得这个键的值是多少 
    static uint16_t P_key_state = P_key; 
    static uint16_t unlock_key_state = unlock_key; 
    auto message = std_msgs::msg::Float32();                //控制pwm和io的话题
    static uint16_t A_key_last=A_key;
    if(A_key!=A_key_last)
    {
        A_key_last=A_key;
        // 发送请求并使用 lambda 回调处理响应
        auto request_camera = std::make_shared<camera::srv::SaveImage::Request>();  
        auto future = camera_client_->async_send_request(request_camera,
            [this](rclcpp::Client<camera::srv::SaveImage>::SharedFuture future) {
                auto response = future.get();
                if (response->success) {
                    RCLCPP_INFO_STREAM(this->get_logger(), "Image captured successfully.");
                } else {
                    RCLCPP_ERROR_STREAM(this->get_logger(), "Image capture failed: " + response->message);
                }
            });
        messages_send(mavros_msgs::msg::StatusText::INFO, "Taking photos !");
    }

    if(offboard_state== false)           // 非板外模式 
    {
        if(G_key_state!=G_key)              // 按采点键    
        {
            static bool start_file_flag=false;
            static int point_count=0;       // 记录采集了多少个点
            if(C_key>=1250)                 // 被标记为特殊点 则拍照等动作 1750对应着拨杆向右拨 并且留有一定的余量 满量程1950
            {
                if(!start_file_flag)
                {
                    start_file_flag=true;
                    //删除路径点文件
                    std::filesystem::remove(waypoint_file_name);
                    std::filesystem::remove("/home/khadas/roaf3d_ws_loop/waypoints.yaml");
                    RCLCPP_INFO_STREAM(this->get_logger(), "remove old waypoint!" );
                    messages_send(mavros_msgs::msg::StatusText::INFO, "remove old waypoint!");
                }
                if(C_key>=1750)
                {
                    save_waypoints(waypoint_file_name,mav_p,mav_yaw,true);    //点存入文件
                    save_waypoints("/home/khadas/roaf3d_ws_loop/waypoints.yaml",mav_p,mav_yaw,true);
                    RCLCPP_INFO_STREAM(this->get_logger(), "Get a camera point!  " << "position: " << mav_p.x() << "," << mav_p.y() << "," << mav_p.z() << "," << "yaw: " <<mav_yaw << ", camera: " << 1 << " " << target_point_queue.size());
                    point_count++;
                    messages_send(mavros_msgs::msg::StatusText::INFO, "get a camera point! " + std::to_string(point_count));
                }
                else
                {
                    save_waypoints(waypoint_file_name,mav_p,mav_yaw,false);
                    save_waypoints("/home/khadas/roaf3d_ws_loop/waypoints.yaml",mav_p,mav_yaw,false);
                    RCLCPP_INFO_STREAM(this->get_logger(), "Get a point!  " << "position: " << mav_p.x() << "," << mav_p.y() << "," << mav_p.z() << "," << "yaw: " <<mav_yaw << ", camera: " << 0 << " " << target_point_queue.size());
                    point_count++;
                    messages_send(mavros_msgs::msg::StatusText::INFO, "get a point! " + std::to_string(point_count));
                }

            }
            else                            // 不采点 发送自身信息
            {
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "flaymode: "+std::to_string(fly_model_));
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "take_off_state: "+std::to_string(take_off_state));
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "cam_down_run: "+std::to_string(usb_cam_running));
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "position: "+std::to_string(mav_p.x())+","+std::to_string(mav_p.y())+","+std::to_string(mav_p.z()));
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "aruco_find? "+std::to_string(qrcode_cnt_start_));
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "Land: "+std::to_string(land_position.x())+","+std::to_string(land_position.y())+","+std::to_string(land_position.z()));
                messages_send(mavros_msgs::msg::StatusText::DEBUG, "ugv_p: "+std::to_string(ugv_p.x())+","+std::to_string(ugv_p.y())+","+std::to_string(ugv_p.z()));
            }
            G_key_state=G_key;
        }
        if(C_key>=1750)                 // 开启前灯
        {
            message.data=1;
            servo_pwm_publisher_->publish(message);
        }
        else if(C_key<=1250)            // 关闭前灯
        {
            message.data=0;
            servo_pwm_publisher_->publish(message);
        }

    }
    else    //板外模式
    {
        if(G_key_state!=G_key) //已解锁的情况下按下采点键 发送自身状态
        {
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "flaymode: "+std::to_string(fly_model_));
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "take_off_state: "+std::to_string(take_off_state));
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "cam_down_run: "+std::to_string(usb_cam_running));
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "position: "+std::to_string(mav_p.x())+","+std::to_string(mav_p.y())+","+std::to_string(mav_p.z()));
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "aruco_find? "+std::to_string(qrcode_cnt_start_));
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "Land: "+std::to_string(land_position.x())+","+std::to_string(land_position.y())+","+std::to_string(land_position.z()));
            messages_send(mavros_msgs::msg::StatusText::DEBUG, "ugv_p: "+std::to_string(ugv_p.x())+","+std::to_string(ugv_p.y())+","+std::to_string(ugv_p.z()));
            G_key_state=G_key;
            if(C_key>=1750)                 // 开启前灯
            {
                message.data=1;
                servo_pwm_publisher_->publish(message);
            }
            else if(C_key<=1250)            // 关闭前灯
            {
                message.data=0;
                servo_pwm_publisher_->publish(message);
            }
        }
        // 解锁起飞
        if(unlock_key == 1950 && unlock_key_state != 1950 ) //A向上的跳边沿
        {
            messages_send(mavros_msgs::msg::StatusText::INFO, "Arming!");
            arm_lock=true;
            take_off_state=false;
            fly_model_=MODEL_TAKE_OFF;
        }
        unlock_key_state=unlock_key;
     
        // if ( E_key == 1050 && E_key_state!=E_key ){         //两个条件 1. 键值 2. 跳变沿
        //     fly_model_ = MODEL_TRACKING;
        //     RCLCPP_INFO_STREAM(this->get_logger(), "rc_mode to Tracking!" );
        //     messages_send(mavros_msgs::msg::StatusText::INFO, "mode to Tracking!");
        // }else if ( E_key == 1950 && E_key_state!=E_key){
        //     fly_model_ = MODEL_LANDING;
        //     RCLCPP_INFO_STREAM(this->get_logger(), "rc_mode to Landing!" );
        //     messages_send(mavros_msgs::msg::StatusText::INFO, "mode to Landing!");
        // }else if ( E_key == 1500 && E_key_state!=E_key){
        //     RCLCPP_INFO_STREAM(this->get_logger(), "rc_mode to Take_off!" );
        //     messages_send(mavros_msgs::msg::StatusText::INFO, "mode to Take_off!");
        //     fly_model_ = MODEL_TAKE_OFF;
        // }
        // E_key_state=E_key;
        
    }
    if( P_key_state!=P_key )
    {
        if(P_key>1800)
        {
            message.data=8;
            P_key=1500;
        }
        else if(P_key<1200)
        {
            message.data=7;
            P_key=1500;
        }
        else
        {
            message.data=7.5;
        }
        P_key_state=P_key;
        servo_pwm_publisher_->publish(message);
        RCLCPP_INFO(this->get_logger(), "Publishing: '%f'", message.data);
    }
    // 判断第7个按键状态
    //RCLCPP_INFO_STREAM(this->get_logger(), " Channel [10]" << channels[9]);
}
// 二维码位姿回调函数
#define Big_Marker_ID (123)
#define Small_Marker_ID (136)
// 二维码消息回调函数
void tracking_node::tagpose_callback(const aruco_msgs::msg::ArucoPose::SharedPtr msg)
{
    if ( !gotodom_flag ){
        RCLCPP_WARN_STREAM(this->get_logger(), " UAV Odom Not Got ... ");
        return ;
    }
    if(fly_model_ != MODEL_LANDING )
    {
        return;
    }
    // 二维码在相机坐标系中的位姿值
    double x = msg->px;
    double y = msg->py;
    double z = msg->pz;
    double ox = msg->ox;
    double oy = msg->oy;
    double oz = msg->oz;
    double ow = msg->ow;
    size_t mark_id = msg->mark_id;

    if( (z > 0.3 && mark_id == Big_Marker_ID) || (z <= 0.8 && mark_id == Small_Marker_ID) )               //高度大于0.6 以大码为准 高度小于0.6 以小码为准
    {
        if(ugv_land_flag)       //接收到地面允许降落的指令后才把识别到的码用于降落🛬 不然会导致追踪过程中断断续续的看到码 导致往历史识别到的位置降落
        {
            // 接收到了新的二维码数据 
            qrcode_cnt_start_ = true;
            qrcode_cnt_ ++;
        }
        // 二维码在相机坐标系中的位置
        tag_position_u.setValue(-y,-x,-z); 
        // 相机坐标系到机身坐标系的外参数
        tf2::Vector3 T_cam2mav(0.10595, 0, 0.05632);
        // 二维码在世界坐标系中位姿
        // mav_q 是无人机坐标系相对于map坐标系的值
        tf2::Matrix3x3 R(mav_q.normalized());
        tag_position_w = mav_p + R * (tag_position_u+T_cam2mav);
        // tag_position_w= mav_p + R * (tag_position_u);
        // 降落点在世界坐标系的位置
        //tf2::Vector3 T_tag2pos(0, -0.28413, -0.151112); // 默认值 大二维码的降落点        车上的大机巢
        //tf2::Vector3 T_tag2pos(0, -0.18744, -0.0034772); // 默认值 大二维码的降落点          室内的小机巢
        tf2::Vector3 T_tag2pos(0, big_mark_distance_y, big_mark_distance_z);
        if (mark_id == Big_Marker_ID) {
            //T_tag2pos.setValue(0, -0.28413, -0.151112); // 更新为大二维码的降落点         车上的大机巢
            //T_tag2pos.setValue(0, -0.18744, -0.0034772); // 更新为大二维码的降落点          室内的小机巢
            tf2::Vector3 T_tag2pos(0, big_mark_distance_y, big_mark_distance_z);
        } else if (mark_id == Small_Marker_ID) {
            T_tag2pos.setValue(0, small_mark_distance, -0.02); // 小二维码的降落点保持不变
        }
        tf2::Quaternion q_land(ox, oy, oz, ow);
        tf2::Matrix3x3 R_land(q_land);
        tf2::Vector3 T_(x,y,z);
        tf2::Vector3 T_res=R_land*T_tag2pos+T_;
        tf2::Vector3 T_tag(-T_res.getY(),-T_res.getX(),-T_res.getZ());
        land_position=mav_p + R * (T_tag +T_cam2mav);
        // 二维码在相机中的朝向
        tf2::Quaternion q(ox, oy, oz, ow);
        // 四元数 机身和相机姿态旋转
        tf2::Quaternion q_camera_to_uav(1, 0, 0, 0); 
        // 二维码在map坐标系中的四元数
        tf2::Quaternion mav_q_tf2(mav_q.x(), mav_q.y(), mav_q.z(), mav_q.w());
        tf2::Quaternion q_map = mav_q_tf2 * q_camera_to_uav * q;
        // 将四元数转换为旋转矩阵
        tf2::Matrix3x3 tf2_rotation(q_map);
        // 将旋转矩阵转换回欧拉角
        double global_roll, global_pitch, global_yaw;
        tf2_rotation.getRPY(global_roll, global_pitch, global_yaw);
        // 更新目标角度
        target_yaw = global_yaw;
        RCLCPP_INFO_STREAM(this->get_logger(), "mark_id :" << mark_id << " pos: "<< x << " " << y << " " << z << ", roll: " <<mav_roll << ", pitch: " << mav_pitch);
    }
}
// MAV里程计消息接收回调函数
void tracking_node::mavpose_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double z = msg->pose.pose.position.z;
    double ox = msg->pose.pose.orientation.x;
    double oy = msg->pose.pose.orientation.y;
    double oz = msg->pose.pose.orientation.z;
    double ow = msg->pose.pose.orientation.w;
    // 位置
    mav_p.setValue(x, y, z);
    // 四元数
    mav_q.setValue(ox, oy, oz, ow);  
    //偏航角
    mav_yaw = atan2(2.0 * (ow * oz + ox * oy), 1.0 - 2.0 * (oy * oy + oz * oz));
    // 俯仰角 (Pitch)
    mav_pitch = asin(2.0 * (ow * oy - oz * ox));
    // 滚转角 (Roll)
    mav_roll = atan2(2.0 * (ow * ox + oy * oz), 1.0 - 2.0 * (ox * ox + oy * oy));
    gotodom_flag = true;
}
// ugv里程计消息接收回调函数
void tracking_node::ugvpose_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double z = msg->pose.pose.position.z;
    double ox = msg->pose.pose.orientation.x;
    double oy = msg->pose.pose.orientation.y;
    double oz = msg->pose.pose.orientation.z;
    double ow = msg->pose.pose.orientation.w;
    // 位置
    ugv_p.setValue(x, y, z);
    // RCLCPP_INFO_STREAM(this->get_logger(), "ugv_pose Odom : << " << x << ',' << y << ',' << z);
    ugv_q.setValue(ox, oy, oz, ow); 
    // 定义机巢追踪点在 "车坐标系" 下的位置 (X轴负方向 40cm)
    tf2::Vector3 track_local(-0.40, 0.0, 0.0); 
    // 构建车的位姿变换 (旋转 + 平移)
    tf2::Transform car_transform(ugv_q, ugv_p);
    // 将局部坐标转换到世界坐标系
    track_ugv_p = car_transform * track_local;
    //偏航角
    ugv_yaw = atan2(2.0 * (ow * oz + ox * oy), 1.0 - 2.0 * (oy * oy + oz * oz));
}
void tracking_node::uav_control_callback(const std_msgs::msg::Int8MultiArray msg)
{
    if (msg.data.size() < 2) {
        RCLCPP_WARN(this->get_logger(), "Received uav_control message too short!");
        return;
    }
    if (msg.data[0] == 1) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                            "Received takeoff command");
        ugv_takeoff_flag=true;
        // 执行起飞逻辑
    }
    if (msg.data[1] == 1) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                            "Received landing command");
        ugv_land_flag=true;
        // 执行降落逻辑
    } 
}
void tracking_node::publish_uav_flying_status() {
    auto msg = std_msgs::msg::Int8MultiArray();
    msg.data = {1, 0, 0, 0, 0, 0, 0, 0}; // 起飞完成
    uav_status_pub_->publish(msg);
}
void tracking_node::publish_uav_landed_status() {
    auto msg = std_msgs::msg::Int8MultiArray();
    msg.data = {0, 1, 0, 0, 0, 0, 0, 0}; // 完成降落
    uav_status_pub_->publish(msg);
}
