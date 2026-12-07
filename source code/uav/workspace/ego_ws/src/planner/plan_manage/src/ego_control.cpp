/*****************************************************************************************
 * 自定义控制器跟踪egoplanner轨迹
 * 本代码采用的mavros的速度控制进行跟踪
 ******************************************************************************************/
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/RCIn.h>
#include "quadrotor_msgs/PositionCommand.h"
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "bspline_opt/uniform_bspline.h"
#include "traj_utils/Bspline.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "std_msgs/Empty.h"
#include "visualization_msgs/Marker.h"
#include <tf/tf.h>

#include <Eigen/Dense>   
#include <Eigen/Core>    
#include <Eigen/Geometry> 

using ego_planner::UniformBspline;

#define YELLOW "\033[1;33m"
#define RED "\033[1;31m"
#define GREEN "\033[1;32m"
#define RESET "\033[0m"

// #define MAX_VEL_ABS 1.0 // 设置最大速度 get-param获取
#define MAX_YAW_RATE_ABS 1.0  //设置最大角速度
// #define VELOCITY2D_CONTROL 0b101111000111 //设置好对应的掩码，从右往左依次对应PX/PY/PZ/VX/VY/VZ/AX/AY/AZ/FORCE/YAW/YAW-RATE
// 设置掩码时注意要用的就加上去，用的就不加，这里是用二进制表示，我需要用到VX/VY/VZ/YAW，所以这四个我给0，其他都是1.
#define VELOCITY2D_CONTROL 0b011111000111
#define PI 3.142
bool allow_yaw = true;//如果不想要机头转动，则把这个设置为false，专门适配于雷达用的

class Ctrl
{
    public:

        Ctrl();

        void bspline_cb(traj_utils::BsplineConstPtr msg);  //回调函数-B样条·订阅器
        void state_cb(const mavros_msgs::State::ConstPtr &msg);  //回调函数-mavros-state·订阅器
        void position_cb(const nav_msgs::Odometry::ConstPtr &msg);  //回调函数-里程计·订阅器
        void target_cb(const geometry_msgs::PoseStamped::ConstPtr& msg);  //回调函数-目标点·订阅器

        void control(const ros::TimerEvent&);  //回调函数-控制主函数·定时器
        void cmd_cb(const ros::TimerEvent&);   //回调函数-轨迹实时采点de-boor求解·定时器
        
        double limit_vel(double x);  //简单3轴限速
        double limit_yaw_rate(double y);  //角速度限幅
	   
        ros::NodeHandle nh;

        // visualization_msgs::Marker trackpoint;
        // quadrotor_msgs::PositionCommand ego;
        // tf::StampedTransform ts;//用来发布无人机当前位置的坐标系坐标轴
        // tf::TransformBroadcaster tfBroadcasterPointer;	//广播坐标轴
        // mavros_msgs::PositionTarget current_goal;

        unsigned short velocity_mask = VELOCITY2D_CONTROL;
        
        nav_msgs::Odometry ego_control_cmd_;  //速度控制发布变量
        mavros_msgs::RCIn rc;
        mavros_msgs::State current_state;  //mavros-state
        double now_x, now_y, now_yaw;  //起飞悬停在 now_x now_y now_yaw 状态下

        //EGO planner information has position velocity acceleration yaw yaw_dot
        double ego_pos_x, ego_pos_y, ego_pos_z;
        double ego_vel_x, ego_vel_y, ego_vel_z;
        double ego_a_x, ego_a_y, ego_a_z;
        double ego_yaw, ego_yaw_rate; 
        Eigen::Vector3d pos, vel, acc;
        
        double velocity_magnitude, scaling_factor;  //用于速度等比缩放

        bool receive_target_;  //是否发目标点 如果没发目标点 先悬停
        bool get_now_pos; //起飞保持1m高度-获取起始点 x y yaw

        bool have_odom = false;  //是否接收到里程计标志位
        bool receive_traj_;   //是否订阅到B样条数据

        bool hold_cmd_power; //谁拿到控制权

        bool adjust_yaw;  //先转向，再规划

        ros::Subscriber state_sub;  //mavros-state·订阅器 后续可以订阅该状态自主返航
        ros::Subscriber target_sub;   //目标点·订阅器
        ros::Subscriber position_sub;  //里程计·订阅器
        ros::Subscriber bspline_sub;  //B样条·订阅器
        // ros::Subscriber twist_sub;  //采用虚拟位置时刻的信息：弃用

        ros::Publisher local_pos_pub; //速度控制·发布者
        ros::Publisher pubMarker;  //rviz可视化：待添加
        ros::Publisher goal_pub_;  //给plan发布目标点


        ros::Timer timer;  //控制主函数·定时器
        ros::Timer cmd_timer;  //回调函数-轨迹实时采点de-boor求解·定时器

        // 均匀B样条数据
        vector<UniformBspline> traj_;
        double traj_duration_;
        ros::Time start_time_;
        int traj_id_;

        nav_msgs::Odometry position_msg;
        Eigen::Vector3d cur_pos;  //无人机当前时刻里程计位置
        double current_yaw; //无人机当前时刻偏航角
        geometry_msgs::PoseStamped target_pos_;
        Eigen::Vector3d target_pos;  //目标点
        Eigen::Vector3d check_666;  //检查666

        double MAX_VEL_ABS; //最大速度

        double target_yaw;  //目标偏航角：配合拍照点一起使用
        double last_yaw_inc;  //上一时刻偏航角

        int pub_count;
};
Ctrl::Ctrl()
{
    //读取最大速度
    if (nh.getParam("control/max_vel", MAX_VEL_ABS)) {
        ROS_INFO("Got parameter control/max_vel: %f", MAX_VEL_ABS);
    } else {
        ROS_WARN("Failed to get parameter mcontrol/max_vel!!! use 1.0");
        MAX_VEL_ABS = 1.0;
    }

    get_now_pos = false;
    receive_target_ = false;
    receive_traj_ = false;
    hold_cmd_power = false;
    adjust_yaw = false;

    cur_pos = Eigen::Vector3d::Zero();
    pos = Eigen::Vector3d::Zero();
    vel = Eigen::Vector3d::Zero();
    acc = Eigen::Vector3d::Zero();
    target_pos = Eigen::Vector3d::Zero();
    check_666 = Eigen::Vector3d::Zero();

    pub_count = 0;

    timer = nh.createTimer(ros::Duration(0.01), &Ctrl::control, this);
    cmd_timer = nh.createTimer(ros::Duration(0.01), &Ctrl::cmd_cb, this);

    bspline_sub = nh.subscribe("/drone_0_planning/bspline", 10, &Ctrl::bspline_cb, this);
    state_sub = nh.subscribe("/mavros/state", 10, &Ctrl::state_cb, this);
    position_sub=nh.subscribe("/mavros/odometry/out", 10, &Ctrl::position_cb, this);
    target_sub = nh.subscribe("/move_base_simple/goal", 10, &Ctrl::target_cb, this);
    // twist_sub = nh.subscribe("/position_cmd", 10, &Ctrl::twist_cb, this);  //采用虚拟位置时刻的信息：弃用

    // local_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 1);  //mavros/setpoint_raw/local话题ros-bridge需要自定义；下面采用其他数据格式转发
    local_pos_pub = nh.advertise<nav_msgs::Odometry>("/ego_control_cmd", 1);
    pubMarker = nh.advertise<visualization_msgs::Marker>("/track_drone_point", 5);
    goal_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal_new", 10);
}

void Ctrl::state_cb(const mavros_msgs::State::ConstPtr& msg)
{
	current_state = *msg;
}

double Ctrl::limit_vel(double x)
{
    if (x > MAX_VEL_ABS) {
        return MAX_VEL_ABS;
    }
    if (x < -MAX_VEL_ABS) {
        return -MAX_VEL_ABS;
    }
    return x;
}

double Ctrl::limit_yaw_rate(double y)
{
    if (y > MAX_YAW_RATE_ABS) {
        return MAX_YAW_RATE_ABS;
    }
    if (y < -MAX_YAW_RATE_ABS) {
        return -MAX_YAW_RATE_ABS;
    }
    return y;
}

void Ctrl::bspline_cb(traj_utils::BsplineConstPtr msg)
{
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
    
    start_time_ = msg->start_time;
    traj_id_ = msg->traj_id;

    traj_.clear();
    traj_.push_back(pos_traj);
    traj_.push_back(traj_[0].getDerivative());
    traj_.push_back(traj_[1].getDerivative());

    traj_duration_ = traj_[0].getTimeSum();
    

    // static Eigen::Vector3d check_last_target = target_pos;
    // static bool first_target = true;
    // if (((target_pos-check_last_target).norm() > 0.01 || first_target) && (!adjust_yaw))
    // if (!adjust_yaw)
    // {
    //   check_last_target = target_pos;
    //   first_target = false;
      receive_traj_ = true;
    // }
}

void Ctrl::cmd_cb(const ros::TimerEvent &e)
{
    if(receive_traj_ == true)
    {
        double t_inc;

        for(t_inc=0.1; t_inc<traj_duration_; t_inc+=0.05)
        {
            if((traj_[0].evaluateDeBoorT(0)-traj_[0].evaluateDeBoorT(traj_duration_)).norm() < 1e-3)
            {
                ego_pos_x = cur_pos(0);
                ego_pos_y = cur_pos(1);
                ego_pos_z = cur_pos(2);
                ego_vel_x = 0;
                ego_vel_y = 0;
                ego_vel_z = 0;
                // ego_yaw = last_yaw_inc;  //这可能存在bug 后续优化

                break;
            }

            // if((traj_[0].evaluateDeBoorT(t_inc) - cur_pos).dot(target_pos - cur_pos) < 0)
            // {
            //     continue;
            // }

            Eigen::Vector3d vel_filter = traj_[1].evaluateDeBoorT(t_inc);
            if(((traj_[0].evaluateDeBoorT(t_inc) - cur_pos).dot(target_pos - cur_pos) < 0) || ((traj_[0].evaluateDeBoorT(t_inc) - cur_pos).dot(vel_filter) < 0))
            {
                continue;
            }

            // if((traj_[0].evaluateDeBoorT(0)-traj_[0].evaluateDeBoorT(traj_duration_)).norm() < 1e-4)
            // {
            //     ego_pos_x = cur_pos(0);
            //     ego_pos_y = cur_pos(1);
            //     ego_pos_z = cur_pos(2);
            //     ego_vel_x = 0;
            //     ego_vel_y = 0;
            //     ego_vel_z = 0;
            //     // ego_yaw = last_yaw_inc;  //这可能存在bug 后续优化

            //     break;
            // }

            // if(((traj_[0].evaluateDeBoorT(t_inc)-cur_pos).norm() >= 0.01) && ((traj_[0].evaluateDeBoorT(t_inc)-cur_pos).norm() < 0.5)) //更加保守，防止里程计跳变
            if((traj_[0].evaluateDeBoorT(t_inc)-cur_pos).norm() >= 0.1) 
            {
                pos = traj_[0].evaluateDeBoorT(t_inc);
                vel = traj_[1].evaluateDeBoorT(t_inc);
                acc = traj_[2].evaluateDeBoorT(t_inc);

                // 计算当前时刻机器人目标位置与当前位置的方向向量
                Eigen::Vector3d dir_inc = t_inc + 1 <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_inc + 1) - traj_[0].evaluateDeBoorT(t_inc) : traj_[0].evaluateDeBoorT(traj_duration_) - traj_[0].evaluateDeBoorT(t_inc);
                double yaw_inc = dir_inc.norm() > 0.1 ? atan2(dir_inc(1), dir_inc(0)) : last_yaw_inc;
                last_yaw_inc = yaw_inc;

                ego_pos_x = pos(0);
                ego_pos_y = pos(1);
                ego_pos_z = pos(2);
                ego_vel_x = vel(0);
                ego_vel_y = vel(1);
                ego_vel_z = vel(2);
                ego_yaw = yaw_inc;

                static double last_debug_time_0 = ros::Time::now().toSec() - 0.11;
                if (ros::Time::now().toSec() - last_debug_time_0 > 0.1)
                {
                    ROS_INFO("check de-boor");
                    ROS_INFO("check de-boor t_inc=%.3f",t_inc);
                    ROS_INFO("check de-boor EGO规划速度：vel = %.2f,%.2f,%.2f，ego_yaw = %.2f\n",ego_vel_x, ego_vel_y, ego_vel_z, ego_yaw );
                    ROS_INFO("check de-boor EGO规划位置：pos = %.2f,%.2f,%.2f\n",ego_pos_x, ego_pos_y, ego_pos_z );
                    last_debug_time_0 = ros::Time::now().toSec();
                } 
                
                if(MAX_VEL_ABS < 1.5)
                {
                    break;
                }
                else
                {
                
                    if((cur_pos-target_pos).norm() <= (MAX_VEL_ABS * 1.0))
                    {
                    double velocity_magnitude_temp, scaling_factor_temp, max_vel_temp;
                    max_vel_temp = (cur_pos-target_pos).norm() / (MAX_VEL_ABS * 1.0) * MAX_VEL_ABS;
                    velocity_magnitude_temp = sqrt(ego_vel_x * ego_vel_x + ego_vel_y * ego_vel_y  + ego_vel_z * ego_vel_z);
                    if (velocity_magnitude_temp > max_vel_temp) 
                    {     
                        scaling_factor_temp = max_vel_temp / (velocity_magnitude_temp + 1e-3);          
                        ego_vel_x *= scaling_factor_temp;
                        ego_vel_y *= scaling_factor_temp;
                        ego_vel_z *= scaling_factor_temp;
                    }
                    }

                    break;
                }

            }

            //保守措施-暂时弃用
            // if((traj_[0].evaluateDeBoorT(t_inc)-cur_pos).norm() >= 0.6)
            // {
                // ego_pos_x = cur_pos(0);
                // ego_pos_y = cur_pos(1);
                // ego_pos_z = cur_pos(2);
                // ego_vel_x = 0;
                // ego_vel_y = 0;
                // ego_vel_z = 0;
            //     ego_yaw = last_yaw_inc; 

            //     continue;
            // }

        }
    }
    else{
        ego_pos_x = cur_pos(0);
        ego_pos_y = cur_pos(1);
        ego_pos_z = cur_pos(2);
        ego_vel_x = 0;
        ego_vel_y = 0;
        ego_vel_z = 0;
        ego_yaw = current_yaw;
    }

    if((cur_pos-target_pos).norm() <= 0.35)
    {
        ego_pos_x = target_pos(0);
        ego_pos_y = target_pos(1);
        ego_pos_z = target_pos(2);
        ego_vel_x = 0;
        ego_vel_y = 0;
        ego_vel_z = 0;
        ego_yaw = target_yaw;  //改为需要拍照的yaw
        // ego_yaw = last_yaw_inc;
    }
}

//read vehicle odometry
void Ctrl::position_cb(const nav_msgs::Odometry::ConstPtr&msg)
{
    position_msg=*msg;
	tf2::Quaternion quat;
	tf2::convert(msg->pose.pose.orientation, quat); //把mavros/local_position/pose里的四元数转给tf2::Quaternion quat
	double roll, pitch, yaw;
	tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    // ts.stamp_ = msg->header.stamp;
    // ts.frame_id_ = "world";
    // ts.child_frame_id_ = "base_link";
    // ts.setRotation(tf::Quaternion(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z, msg->pose.pose.orientation.w));
    // ts.setOrigin(tf::Vector3(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z));
    // tfBroadcasterPointer.sendTransform(ts);
	if (!get_now_pos) 
	{
		now_x = position_msg.pose.pose.position.x;
		now_y = position_msg.pose.pose.position.y;
		now_yaw = yaw;
		get_now_pos = true;
	}

    cur_pos(0) = position_msg.pose.pose.position.x;
    cur_pos(1) = position_msg.pose.pose.position.y;
    cur_pos(2) = position_msg.pose.pose.position.z;
	current_yaw = yaw;

    static double last_debug_time_1 = ros::Time::now().toSec() - 0.11;
    if (ros::Time::now().toSec() - last_debug_time_1 > 0.1)
    {
        cout << YELLOW << "当前位置：" << cur_pos(0) << "," << cur_pos(1) << "," << cur_pos(2) << RESET << endl;
        last_debug_time_1 = ros::Time::now().toSec();
    } 

    have_odom = true;
}

void Ctrl::target_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)//读取rviz的航点
{
    // hold_cmd_power = true;
    // receive_target_ = true;
    target_pos_ = *msg;

    check_666(0) = target_pos_.pose.position.x;
    check_666(1) = target_pos_.pose.position.y;
    check_666(2) = target_pos_.pose.position.z;
    // target_yaw = target_pos_.pose.orientation.w;  //读取目标点偏航角的值

    // static double last_debug_time_2 = ros::Time::now().toSec() - 1.1;
    // if (ros::Time::now().toSec() - last_debug_time_2 > 1.0)
    // {
    cout << RED << "control接收目标点：" << check_666(0) << "," << check_666(1) << "," << check_666(2) << RESET << endl;
    //     last_debug_time_2 = ros::Time::now().toSec();
    // } 


    //接收到666-丢掉mavros速度控制权
    if(abs(check_666(0)-666)<=1e-3 && abs(check_666(1)-666)<=1e-3 && abs(check_666(2)-666)<=1e-3)
    {
        hold_cmd_power = false;
        receive_target_ = false; 
        cout << RED << "------------------接收到666 , ego丢掉mavros控制权-------------------" << endl;
        return;
    }
    
    hold_cmd_power = true;
    receive_target_ = true;

    target_pos(0) = target_pos_.pose.position.x;
    target_pos(1) = target_pos_.pose.position.y;
    target_pos(2) = target_pos_.pose.position.z;
    target_yaw = target_pos_.pose.orientation.w;  //读取目标点偏航角的值

    static Eigen::Vector3d last_target_pos = target_pos;
    static bool first_nav_goal = true;
    if ((target_pos-last_target_pos).norm() > 0.01 || first_nav_goal)
    {
      last_target_pos = target_pos;
      adjust_yaw = true;
      first_nav_goal = false;
      receive_traj_ =false;  //重置接收到B样条标志位
    }
}


//虚拟位置：已弃用-读取ego里的位置速度加速度yaw和yaw-dot信息，其实只需要ego的位置速度和yaw就可以了
// void Ctrl::twist_cb(const quadrotor_msgs::PositionCommand::ConstPtr& msg)//ego的回调函数
// {
// 	ego = *msg;
//  ego_pos_x = ego.position.x;
// 	ego_pos_y = ego.position.y;
// 	ego_pos_z = ego.position.z;
// 	ego_vel_x = ego.velocity.x;
// 	ego_vel_y = ego.velocity.y;
// 	ego_vel_z = ego.velocity.z;
// 	ego_yaw = ego.yaw;
// 	ego_yaw_rate = ego.yaw_dot;
// }


void Ctrl::control(const ros::TimerEvent&)
{
    if(!have_odom)
    {
        std::cout<<"---------------no odom!!-------------"<<std::endl;
        return;
    }

    if(!receive_traj_)
    {
        std::cout<<"---------------no traj!!-------------"<<std::endl;
        // return;
    }

    //起飞
    if(!receive_target_) //如果没有在rviz上打点，则offboard模式下会保持在1m的高度
    {   
        //***ros bridge can not transform /mavros/setpoint_raw/local***
        // current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
        // current_goal.header.stamp = ros::Time::now();
        // current_goal.type_mask = velocity_mask;
        // current_goal.velocity.x = limit_vel((now_x - cur_pos(0))*1);
        // current_goal.velocity.y = limit_vel((now_y - cur_pos(1))*1);
        // current_goal.velocity.z = limit_vel((1 - cur_pos(2))*1);
        // current_goal.yaw = now_yaw;

        ego_control_cmd_.header.stamp = ros::Time::now();
        // ego_control_cmd_.twist.twist.linear.x = (now_x - cur_pos(0))*1;
        // ego_control_cmd_.twist.twist.linear.y = (now_y - cur_pos(1))*1;
        // ego_control_cmd_.twist.twist.linear.z = (1 - cur_pos(2))*1;

        if(abs(check_666(0)-666)<=1e-3 && abs(check_666(1)-666)<=1e-3 && abs(check_666(2)-666)<=1e-3)
        {
            ego_control_cmd_.twist.twist.linear.x = 0;
            ego_control_cmd_.twist.twist.linear.y = 0;
            ego_control_cmd_.twist.twist.linear.z = 0;
            ego_control_cmd_.twist.twist.angular.z = 0;
            ROS_INFO("check_666满足...控制部分全部置零\n");
        }
        else{
            // ego_control_cmd_.twist.twist.linear.x = (now_x - cur_pos(0))*1;
            // ego_control_cmd_.twist.twist.linear.y = (now_y - cur_pos(1))*1;
            ego_control_cmd_.twist.twist.linear.x = 0;
            ego_control_cmd_.twist.twist.linear.y = 0;
            ego_control_cmd_.twist.twist.linear.z = (1.2 - cur_pos(2))*1;
            ROS_INFO("起飞...请等待\n");
        }
        
        //等比缩放限速
        velocity_magnitude = sqrt(ego_control_cmd_.twist.twist.linear.x * ego_control_cmd_.twist.twist.linear.x 
                                    + ego_control_cmd_.twist.twist.linear.y * ego_control_cmd_.twist.twist.linear.y 
                                    + ego_control_cmd_.twist.twist.linear.z * ego_control_cmd_.twist.twist.linear.z);
        if (velocity_magnitude > MAX_VEL_ABS) 
        {     
            scaling_factor = MAX_VEL_ABS / velocity_magnitude;          
            ego_control_cmd_.twist.twist.linear.x *= scaling_factor;
            ego_control_cmd_.twist.twist.linear.y *= scaling_factor;
            ego_control_cmd_.twist.twist.linear.z *= scaling_factor;
        }

        //悬停保持当前yaw:没必要
        // ego_control_cmd_.twist.twist.angular.z = now_yaw;  //发送yaw
        // ego_yaw_rate = (now_yaw - current_yaw)*1;
        // if (ego_yaw_rate > PI) 
        // {
        //     ego_yaw_rate -= 2 * PI;
        // }
        // if (ego_yaw_rate < -PI) 
        // {
        //     ego_yaw_rate += 2 * PI;
        // }
        // ego_control_cmd_.twist.twist.angular.z = limit_yaw_rate(ego_yaw_rate);  //发送yaw_rate

        // ROS_INFO("起飞...请等待\n");
    }

    if(receive_target_ && !adjust_yaw )//触发后进行轨迹跟踪  if receive plan in rviz, the EGO plan information can input mavros and vehicle can auto navigation
    {

        //***ros bridge can not transform /mavros/setpoint_raw/local***
        // current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;//选择local系，一定要local系
        // current_goal.header.stamp = ros::Time::now();
        // current_goal.type_mask = velocity_mask;//这个就算对应的掩码设置，可以看mavros_msgs::PositionTarget消息格式
        // current_goal.velocity.x =  limit_vel(0.8 * ego_vel_x + (ego_pos_x - cur_pos(0))*1);
        // current_goal.velocity.y =  limit_vel(0.8 * ego_vel_y + (ego_pos_y - cur_pos(1))*1);
        // current_goal.velocity.z =  limit_vel((ego_pos_z - cur_pos(2))*1);
        // if(allow_yaw)
        //     current_goal.yaw = ego_yaw;
        // else
        //     current_goal.yaw = now_yaw;

        ego_control_cmd_.header.stamp = ros::Time::now();
        ego_control_cmd_.twist.twist.linear.x = 1.0 * ego_vel_x + (ego_pos_x - cur_pos(0))*1.0;
        ego_control_cmd_.twist.twist.linear.y = 1.0 * ego_vel_y + (ego_pos_y - cur_pos(1))*1.0;
        ego_control_cmd_.twist.twist.linear.z = 1.0 * ego_vel_z + (ego_pos_z - cur_pos(2))*1.0; 
        
        //等比缩放限速
        velocity_magnitude = sqrt(ego_control_cmd_.twist.twist.linear.x * ego_control_cmd_.twist.twist.linear.x 
                                    + ego_control_cmd_.twist.twist.linear.y * ego_control_cmd_.twist.twist.linear.y 
                                    + ego_control_cmd_.twist.twist.linear.z * ego_control_cmd_.twist.twist.linear.z);
        if (velocity_magnitude > MAX_VEL_ABS) 
        {     
            scaling_factor = MAX_VEL_ABS / velocity_magnitude;          
            ego_control_cmd_.twist.twist.linear.x *= scaling_factor;
            ego_control_cmd_.twist.twist.linear.y *= scaling_factor;
            ego_control_cmd_.twist.twist.linear.z *= scaling_factor;
        }
        
        //根据距离主动减速
        if((cur_pos-target_pos).norm() <= 0.35)
        {
         double scaling_factor_temp, max_vel_temp;
         max_vel_temp = 0.2;
         if (velocity_magnitude > max_vel_temp) 
         {     
             scaling_factor_temp = max_vel_temp / (velocity_magnitude + 1e-3);          
             ego_control_cmd_.twist.twist.linear.x *= scaling_factor_temp;
             ego_control_cmd_.twist.twist.linear.y *= scaling_factor_temp;
             ego_control_cmd_.twist.twist.linear.z *= scaling_factor_temp;
         }
        }

        if(allow_yaw)
        {
            ego_yaw_rate = (ego_yaw - current_yaw)*1;
            if (ego_yaw_rate > PI) 
            {
                ego_yaw_rate -= 2 * PI;
            }
            if (ego_yaw_rate < -PI) 
            {
                ego_yaw_rate += 2 * PI;
            }
            // ego_control_cmd_.twist.twist.angular.z = ego_yaw; //发送yaw
            ego_control_cmd_.twist.twist.angular.z = limit_yaw_rate(ego_yaw_rate); //发送yaw_rate

            //偏航角大于一定值-原地转向
            // if (std::abs(ego_yaw_rate) > PI / 3)
            // {
            //     ego_control_cmd_.twist.twist.linear.x = 0;
            //     ego_control_cmd_.twist.twist.linear.y = 0;
            //     ego_control_cmd_.twist.twist.linear.z = 0;
            // }
        }
        else
        {
            // ego_control_cmd_.twist.twist.angular.z = now_yaw; //发送yaw 
            // ego_control_cmd_.twist.twist.angular.z = 0;  //发送yaw_rate
        }
        
        static double last_debug_time_3 = ros::Time::now().toSec() - 0.11;
        if (ros::Time::now().toSec() - last_debug_time_3 > 0.1)
        {
            ROS_INFO("已触发控制器，当前EGO发给mavros规划速度：vel = %.2f,%.2f,%.2f，yaw_rate = %.2f\n", ego_control_cmd_.twist.twist.linear.x, ego_control_cmd_.twist.twist.linear.y, ego_control_cmd_.twist.twist.linear.z, ego_control_cmd_.twist.twist.angular.z );
            last_debug_time_3 = ros::Time::now().toSec();
        } 

        if(hold_cmd_power)
        {
            local_pos_pub.publish(ego_control_cmd_);
            
            static double last_debug_time_4_ = ros::Time::now().toSec() - 1.1;
            if (ros::Time::now().toSec() - last_debug_time_4_ > 1.0)
            {
                cout << GREEN << "ego拿到mavros控制权 现处于追踪阶段" << RESET << endl;
                last_debug_time_4_ = ros::Time::now().toSec();
            } 
        }
    }
 
    if(receive_target_ && adjust_yaw )
    {
        Eigen::Vector3d ad_yaw_fir = target_pos - cur_pos; 
        double ad_yaw = atan2(ad_yaw_fir(1), ad_yaw_fir(0));
        double ad_yaw_rate = (ad_yaw - current_yaw)*1;
        if (ad_yaw_rate > PI) 
        {
            ad_yaw_rate -= 2 * PI;
        }
        if (ad_yaw_rate < -PI) 
        {
            ad_yaw_rate += 2 * PI;
        }
        ego_control_cmd_.twist.twist.angular.z = limit_yaw_rate(ad_yaw_rate); //发送yaw_rate
        if (std::abs(ad_yaw_rate) > PI / 6)
        {
            ego_control_cmd_.twist.twist.linear.x = 0;
            ego_control_cmd_.twist.twist.linear.y = 0;
            ego_control_cmd_.twist.twist.linear.z = 0;
        }
        else 
        {   

            ego_control_cmd_.twist.twist.linear.x = 0;
            ego_control_cmd_.twist.twist.linear.y = 0;
            ego_control_cmd_.twist.twist.linear.z = 0;

            geometry_msgs::PoseStamped goal_msg;
            goal_msg.header.stamp = ros::Time::now();
            goal_msg.header.frame_id = "map";  // 确认一下tf变换

            goal_msg.pose.position.x = target_pos(0);
            goal_msg.pose.position.y = target_pos(1);
            goal_msg.pose.position.z = target_pos(2);

            // // 设置朝向（四元数）——可选，如果你不需要指定 orientation 可以跳过或用默认
            // tf2::Quaternion q;
            // q.setRPY(0, 0, current_yaw);  // 或 ad_yaw
            // goal_msg.pose.orientation = tf2::toMsg(q);

            for(int i=0;i<=5;i++)
            {
                goal_pub_.publish(goal_msg);
            }
            
            pub_count ++;   
            
            if(pub_count == 5)
            {
                adjust_yaw = false;
                pub_count = 0;
            }
        }

        if(hold_cmd_power)
        {
            local_pos_pub.publish(ego_control_cmd_);
            
            // static double last_debug_time_4 = ros::Time::now().toSec() - 1.1;
            // if (ros::Time::now().toSec() - last_debug_time_4 > 1.0)
            // {
                cout << GREEN << "ego拿到mavros控制权 现处于转向阶段" << RESET << endl;
            //     last_debug_time_4 = ros::Time::now().toSec();
            // } 
        }
    }

    // if(hold_cmd_power)
    // {
    //     local_pos_pub.publish(ego_control_cmd_);

    //     // 重置控制量，防止延续旧的值
    //     // ego_control_cmd_.twist.twist.linear.x = 0;
    //     // ego_control_cmd_.twist.twist.linear.y = 0;
    //     // ego_control_cmd_.twist.twist.linear.z = 0;
        
    //     static double last_debug_time_4 = ros::Time::now().toSec() - 1.1;
    //     if (ros::Time::now().toSec() - last_debug_time_4 > 1.0)
    //     {
    //         cout << GREEN << "ego拿到mavros控制权" << RESET << endl;
    //         last_debug_time_4 = ros::Time::now().toSec();
    //     } 
    // }
}

int main(int argc, char **argv)
{
	ros::init(argc, argv, "hzx_egoctrl_v1");
	setlocale(LC_ALL,"");
    Ctrl ctrl;
    ros::spin();
	return 0;
}
