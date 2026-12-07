#include "tracking_node.h"

// 控制器线程
void tracking_node::controller_task(void)
{
    double loop_rate_hz = 10;
    double loop_rete_ts = 1.0 / loop_rate_hz;
    auto request_camera = std::make_shared<camera::srv::SaveImage::Request>();          // 控制前置相机拍照的信息
    double elapsed_time = 0.0;                                                          // 累加时间，单位为秒
    auto message = std_msgs::msg::Float32();                                            // 控制pwm和io的话题
    take_off_position.setX(mav_p.x());
    take_off_position.setY(mav_p.y());
    take_off_position.setZ( NORM_FLY_HEIHT + mav_p.z()); 
    rclcpp::Rate rate(10.0); // 10 Hz
    rclcpp::Rate rate_1hz(1.0); // 1 Hz
    if(uav_ugv_mode==0.0)           //选择空地模式
    {
        ugv_land_flag=true;
        ugv_takeoff_flag = true;
        RCLCPP_INFO(this->get_logger(), "uav_mode");
    }
    else
    {
        ugv_land_flag=false;
        ugv_takeoff_flag = false;
        RCLCPP_INFO(this->get_logger(), "uav_ugv_mode");
    }
    // 检查ODOM是否收到 
    RCLCPP_INFO(this->get_logger(), "Waiting for ODOM ...");
    while( rclcpp::ok() && !stop_requested_ && !gotodom_flag ){
        rate.sleep();
    }
    //等待arming服务器
    RCLCPP_INFO(this->get_logger(),"Waiting for arming service ...");
    while(!arming_client_->wait_for_service(std::chrono::seconds(1))){
    }
    // 等待服务可用
    // RCLCPP_INFO(this->get_logger(), "Waiting for the camera service to be available...");
    // while (!camera_client_->wait_for_service(std::chrono::seconds(1))) {
    //     messages_send(mavros_msgs::msg::StatusText::WARNING,"Waiting for camera...");
    // }
    // 控制循环
    while( rclcpp::ok() && !stop_requested_ ){
        // 判断ODOM数据是否有 [ 后续再实现吧 ]
        // ...
        // 未解锁状态
        if ( fly_model_ == MODEL_UNLOCK ){
            RCLCPP_INFO_STREAM(this->get_logger(), "MODEL_UNLOCK " );
            uav_speed_control_without_yaw(0, 0, 0);
            rate_1hz.sleep();
            continue;
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        if ( fly_model_ == MODEL_TAKE_OFF ){            //起飞模式
            if(take_off_state==false && arm_lock)
            {
                if(ugv_takeoff_flag)    //起飞要等待地面无人车指令
                {
                    arming();                                               //解锁电机
                    take_off_position.setX(mav_p.x());
                    take_off_position.setY(mav_p.y());
                    take_off_position.setZ( NORM_FLY_HEIHT + mav_p.z());    //mav_p是当前位置 使得起飞点为相对当前位置高度为 NORM_FLY_HEIHT 的高度
                }
                else
                {
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                    "Waiting for ugv takeoff flag!");
                    messages_send(mavros_msgs::msg::StatusText::INFO, "Waiting for ugv takeoff flag!");
                }
            }
            if(runWaypoint(take_off_position,mav_yaw,false,MODEL_TAKE_OFF)<=0.1)
            {
                fly_model_=MODEL_TRACKING;
                publish_uav_flying_status();
                RCLCPP_INFO_STREAM(this->get_logger(), "Takeoff finished! turn to Tracking mode " );
            }
            rate.sleep();
            continue;
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        if( fly_model_ == MODEL_LANDING )               //降落模式
        {
            auto node_names = this->get_node_graph_interface()->get_node_names();
            usb_cam_running = false;
            // 检查 usb_cam 是否在运行
            for (const auto & name : node_names) {
                if (name == "/usb_cam") {  // 指定根命名空间的 usb_cam 
                    usb_cam_running = true;
                    RCLCPP_INFO(this->get_logger(), "usb_cam is running.");
                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                    "usb_cam is running.");
                    break;
                }
            }
            if (!usb_cam_running) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                "usb_cam is not running.");
            }
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        status_info_rev=recv_qrcode_overtime();                         //判断二维码接受状态
        if ( (fly_model_ == MODEL_LANDING && !qrcode_cnt_start_)    //降落模式 无二维码 追踪车辆的位置  
            || (fly_model_ == MODEL_LANDING && !ugv_land_flag)){    //降落模式 没获取降落指令   
            // 从来没有接受到过二维码数据 就追踪小车的位置
            // 如果小车坐标有效 则追踪小车的位置
   	        if( track_ugv_p.length2() != 0.0 )
            {   
                if(tracking_mode == 0.0)
                {
                    runWaypoint(track_ugv_p,ugv_yaw,false,MODEL_LANDING);                                         //不开避障追车 track_ugv_其实是机巢的位置
                    tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                    runWaypointWithEgo(stop_point);
                    RCLCPP_INFO_STREAM(this->get_logger(), "send_666");
                }
                else
                {
                    if(!ugv_land_flag)  //降落模式 但车还没跑完 原地不动
                    {
                        runWaypointWithEgo(target_position);
                        RCLCPP_INFO_STREAM(this->get_logger(), "landing wait ugv stop! stop pos: " << target_position.x() << target_position.y() << target_position.z() );
                    }
                    else        //车发来允许降落的指令才追车 防止目标点变化导致ego卡顿
                    {
                        tf2::Vector3 search_target(track_ugv_p.x(), track_ugv_p.y(), ugv_p.z()+landing_search_height);      //开避障追车
                        target_yaw=ugv_yaw;     
                        runWaypointWithEgo(search_target);
                        RCLCPP_INFO_STREAM(this->get_logger(), "send_ugv_target: " << track_ugv_p.x() << track_ugv_p.y() << ugv_p.z() );
                    }
                }
            }
            else if(low_battery_mode_)
            {
                runWaypoint(land_position, 0, false, MODEL_LANDING);
                tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                runWaypointWithEgo(stop_point);
                //RCLCPP_INFO_STREAM(this->get_logger(), "send_666");
                RCLCPP_INFO_STREAM(this->get_logger(), "low_battery_mode_");  
            }
            else    // 如果小车坐标为未更新 则原地悬停
            {
                uav_speed_control_without_yaw(0, 0, 0);
                // tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                // runWaypointWithEgo(stop_point);
                RCLCPP_INFO_THROTTLE(this->get_logger(),*this->get_clock(),100,
                    "send_666_no_aruco_no_car"
                );
            }
            static int count_1s=0;
            if(count_1s<30)
            {
                count_1s++;
            }
            else
            {
                messages_send(mavros_msgs::msg::StatusText::INFO, "track_ugv_p: "+std::to_string(track_ugv_p.x())+","+std::to_string(track_ugv_p.y())+","+std::to_string(track_ugv_p.z()));
                count_1s=0;
            }
            rate.sleep();
            continue;
        }
        else
        {
          RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                "state114514 qrcode_cnt_start_:%d asd ugv_land_flag:%d",qrcode_cnt_start_,ugv_land_flag);
        }
        if ( fly_model_ == MODEL_LANDING && qrcode_cnt_start_){        //降落模式 有二维码 追踪二维码的位置
            if(ugv_land_flag)       //降落需要等待地面车发来信号才执行
            {
                if( status_info_rev==0 || status_info_rev==1 )              //有二维码以及没有超时
                {
                    runWaypoint(land_position,target_yaw,false,MODEL_LANDING);
                    tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                    runWaypointWithEgo(stop_point);
                    RCLCPP_INFO_STREAM(this->get_logger(), "send_666_aruco");
                }  
                else                                                        //二维码超时 切换到追车模式
                {
                    qrcode_cnt_start_=false;                                //切换为追车模式
                    RCLCPP_INFO_STREAM(this->get_logger(), "Waring! Aruco over time! Turn to tracking_car mode. "<< over_time_s);
                    messages_send(mavros_msgs::msg::StatusText::WARNING, "Waring! Aruco over time! Turn to tracking_car mode.");
                    uav_speed_control_without_yaw(0, 0, 0);
                }
                static int count_1s=0;
                if(count_1s<30)
                    count_1s++;
                else
                {
                    messages_send(mavros_msgs::msg::StatusText::INFO, "Land: "+std::to_string(land_position.x())+","+std::to_string(land_position.y())+","+std::to_string(land_position.z()));
                    count_1s=0;
                }
                rate.sleep();
                continue;
            }  
            else
            {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 100, 
                "Get aruco! Waiting for ugv land flag!");
                messages_send(mavros_msgs::msg::StatusText::INFO, "Get aruco! Waiting for ugv land flag!");
            }
        }
        else
        {
          RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                "state1919810 qrcode_cnt_start_:%d asd ugv_land_flag:%d",qrcode_cnt_start_,ugv_land_flag);
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        // 追踪部分
        if ( fly_model_ == MODEL_TRACKING ){
            // 获取点坐标
            // 判断是否到达 
            // 未到达 接着跑 
            // 已到达 判断是否为尾
            // 是 结束
            // 不是 切换到下个点
            // 计算速度      
            if( !tracking_state )           //还没开始跑点
            { 
                //load_waypoints("/home/khadas/roaf3d_ws_loop/waypoints.yaml");                   //从文件加载要跑的点
                load_waypoints(waypoint_file_name);
                printAllWaypoints(target_point_queue);                                          //输出要跑的所有点
                if( getNextWaypoint(target_point_queue,target_position,target_yaw,camera))      //获取第一个目标点            way_point
                {
                    tracking_state=true;    // 成功获取 则切换跑点状态
                    RCLCPP_INFO(this->get_logger(), "Start Tracking!");   
                    messages_send(mavros_msgs::msg::StatusText::INFO, "Trac: Load success start tracking!");
                }
                else
                {
                    RCLCPP_INFO(this->get_logger(), "Tracking no waypoint!"); 
                    messages_send(mavros_msgs::msg::StatusText::WARNING, "Trac: Tracking no waypoint!");
                    uav_speed_control_without_yaw(0, 0, 0);
                    tracking_state=false;
                    fly_model_ = MODEL_LANDING;     //飞完巡点 切换为降落模式
                    auto message = std_msgs::msg::Float32();                //控制pwm和io的话题
                    message.data=9;
                    servo_pwm_publisher_->publish(message);                 //让前置摄像头向下 补光用
                    message.data=1;
                    servo_pwm_publisher_->publish(message);                 //开灯
                    qrcode_cnt_start_=false;  
                    RCLCPP_INFO_STREAM(this->get_logger(), "Tracking no waypoint! turn to Landing mode" );
                    tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                    runWaypointWithEgo(stop_point);
                    RCLCPP_INFO(this->get_logger(), "Tracking finished! send 666");
                    messages_send(mavros_msgs::msg::StatusText::INFO, "Trac: Turn to landmode!");
                    rate.sleep();
                    continue;               // 没有要跑的点 结束
                }
            }
            double distance = mav_p.distance(target_position);      // 计算当前点与目标点的距离
            if (distance <= tracking_radius) {                      // 距离小于设定则切换点
                static bool take_photo=false;
                // 判断是否为拍照点 是则悬停5s 否则切换下一个点
                if( camera && elapsed_time <= camera_time)
                {
                    message.data=1;                 //开灯
                    servo_pwm_publisher_->publish(message);
                    if(!take_photo&& elapsed_time>= camera_time*0.8)
                    {
                        RCLCPP_INFO(this->get_logger(), "Arrived at target camera point, waiting!"); 
                        messages_send(mavros_msgs::msg::StatusText::INFO, "Trac: taking photo!");
                        // 发送请求并使用 lambda 回调处理响应
                        auto future = camera_client_->async_send_request(request_camera,
                        [this](rclcpp::Client<camera::srv::SaveImage>::SharedFuture future) {
                            auto response = future.get();
                            if (response->success) {
                                RCLCPP_INFO_STREAM(this->get_logger(), "Image captured successfully.");
                            } else {
                                RCLCPP_ERROR_STREAM(this->get_logger(), "Image capture failed: " + response->message);
                            }
                        });
                        take_photo=true;
                        messages_send(mavros_msgs::msg::StatusText::INFO, "Taking photos !");
                    }
                    elapsed_time+=loop_rete_ts;     //时间累加
                    RCLCPP_INFO(this->get_logger(), "Taking photo, please wait......");        //到达了目标点
                }
                else       //不是拍照点 获取下一个点坐标
                {
                    RCLCPP_INFO(this->get_logger(), "Arrived at target point. -----------------------------------------------------------");     //到达了目标点
                    take_photo=false;
                    elapsed_time=0;                 //时间累加变量置零
                    message.data=0;
                    servo_pwm_publisher_->publish(message);
                    //切换点
                    if( getNextWaypoint(target_point_queue,target_position,target_yaw,camera))   //获取成功         way_point
                    {
                        distance = mav_p.distance(target_position);     //更新距离
                        messages_send(mavros_msgs::msg::StatusText::INFO, "Arrived at target point !");
                    }
                    else        //队列为空 
                    {
                        tracking_state=false;
                        fly_model_ = MODEL_LANDING;     //飞完巡点 切换为降落模式
                        auto message = std_msgs::msg::Float32();                //控制pwm和io的话题
                        message.data=9;
                        servo_pwm_publisher_->publish(message);                 //让前置摄像头向下 补光用
                        message.data=1;
                        servo_pwm_publisher_->publish(message);                 //开灯
                        qrcode_cnt_start_=false;  
                        RCLCPP_INFO_STREAM(this->get_logger(), "Tracking finished! turn to Landing mode " );
                        //RCLCPP_INFO_STREAM(this->get_logger(), "Tracking finished! waiting for battery " );
                        tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                        runWaypointWithEgo(stop_point);
                        RCLCPP_INFO(this->get_logger(), "Tracking finished! send 666");
                        RCLCPP_INFO(this->get_logger(), "Tracking finished! -----------------------------------------------------------"); 
                        messages_send(mavros_msgs::msg::StatusText::INFO, "Tracking finished!");
                    }
                }
            } else {                                                // 距离大于设定则接着跑
                RCLCPP_INFO_STREAM(this->get_logger(), "Distance to target: " << distance);
            }
            if(tracking_mode == 0.0)
            {
                runWaypoint(target_position,target_yaw,camera,MODEL_TRACKING);
                tf2::Vector3 stop_point(666.0, 666.0, 666.0);
                runWaypointWithEgo(stop_point);
                RCLCPP_INFO_STREAM(this->get_logger(), "send_666");
            }
            else
            {
                runWaypointWithEgo(target_position);
                RCLCPP_INFO_STREAM(this->get_logger(), "send_target: "<<target_position.x() << "," <<target_position.y() << "," <<target_position.z());
                RCLCPP_INFO_STREAM(this->get_logger(), "mav_p : " << mav_p.x() << "," << mav_p.y() << "," << mav_p.z());  
                RCLCPP_INFO_STREAM(this->get_logger(), "mav_y : " <<mav_yaw);  
            }        
        }
        rate.sleep();
    }
    // 在这里执行线程退出时候的操作
    uav_speed_control_without_yaw(0,  0, 0 );
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<tracking_node>("tracking_node");
    rclcpp::spin(node);
    rclcpp::shutdown();
    // 等待线程结束
    node->wait_for_all_tasks_finished();
    return 0;
}
