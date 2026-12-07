#ifndef LOOP_CLOSURE_NODE_H_
#define LOOP_CLOSURE_NODE_H_

#define PCL_NO_PRECOMPILE
#include <iostream>
#include <queue>
#include <thread>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl_conversions/pcl_conversions.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/ISAM2.h>

#include "srv_package/srv/save_map.hpp"
#include "loop_detector.h"

using namespace loop_closure;
class GPSTransformer;

namespace loop_closure{

// 根据接收的点云的实际的点格式修改，如果是标准pcl点云点，修改成pcl::PointXYZI
// using PointType = loop_closure::oboba_point_type;
using PointType = pcl::PointXYZI;;
using PointCloud = pcl::PointCloud<PointType>;

class loopClosureNode : public rclcpp::Node {
    public:
        loopClosureNode();
        ~loopClosureNode();
        void run();
        void loopClosureThread();

    private:
        void loadParams();
        void initSubs();
        void loadBag();
        void initPubs();
        void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
        void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

        rclcpp::CallbackGroup::SharedPtr cloudGroup_;
        rclcpp::CallbackGroup::SharedPtr odomGroup_;
        rclcpp::CallbackGroup::SharedPtr gpsGroup_;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subBodyCloud_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subOdom_;
        // subscribe gps
        rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subGPS_;

        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftOpt_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPathAftOpt_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubVisualizeLoop_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCloud_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubFilteredCloud_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubGPSOdom_;

        std::string cloudTopic_;
        std::string odomTopic_;
        std::string gpsTopic_;

        bool syncData();
        bool isKeyFrame();
        void handleGPSData();
        void addOdomFactor();
        void addGpsFactor();
        void addLoopFactor();
        void isamUpdate();
        void updatePoses();
        void publishOdom();
        void publishCloud();
        bool isFindLoop_ = false;
        nav_msgs::msg::Path pathAftOpt_;

        Eigen::Matrix3f ex_il_R_ = Eigen::Matrix3f::Identity();
        Eigen::Vector3f ex_il_T_ = Eigen::Vector3f::Zero();

        // 回调函数缓存消息队列
        std::mutex cloud_buf_mtx_;
        std::mutex odom_buf_mtx_;
        std::mutex gps_buf_mtx_;
        std::queue<sensor_msgs::msg::PointCloud2::SharedPtr> cloud_buffer_;
        std::queue<nav_msgs::msg::Odometry::SharedPtr> odom_buffer_;
        std::queue<sensor_msgs::msg::NavSatFix::SharedPtr> gps_buffer_;
        std::string poseFrameID_ = "";
        
        // 处理GPS数据
        std::shared_ptr<GPSTransformer> gpsTransformer_;
        Eigen::Quaterniond GPSToOdom_ = Eigen::Quaterniond::Identity();
        bool useGpsAltitude_ = true;
        bool isGPSInit_ = false;
        std::vector<std::vector<double>> gpsCandidates_;

        // 关键帧筛选条件
        double keyFrameMeterGap_;
        double keyFrameRadGap_;
        double translation_accumulated_ = 0.0;
        double rotation_accumulated_ = 0.0;
        int  keyFrameSkipNum_;
        bool isKeyFrame_ = false;

        double curr_cloud_time_;
        double curr_odom_time_;
        PointCloud::Ptr currCloud_;
        int pointSkipNum_ = 1;
        
        Pose6D pose_prev_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        Pose6D pose_curr_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        Eigen::Vector3f getEulers(Eigen::Quaternionf q);
        Pose6D getPose6D(nav_msgs::msg::Odometry::SharedPtr odom);
        Pose6D diffTransformation(const Pose6D& prev, const Pose6D& curr);
        PointCloud::Ptr transform2Global(PointCloud::Ptr local_cloud, Pose6D &pose);

        std::shared_ptr<std::vector<PointCloud::Ptr>> keyFrameClouds_;
        std::shared_ptr<std::vector<Pose6D>> keyFramePoses_;
        std::shared_ptr<std::vector<Pose6D>> keyFramePosesUpdated_;
        std::vector<builtin_interfaces::msg::Time> keyFrameTimes_;
        std::vector<double> keyFrameGps_;
        std::shared_ptr<std::mutex> runtime_mtx_;

        // 历史帧搜索条件
        double historyKeyFrameSearchRadius_;
        double historyKeyFrameSearchTimeDiff_;
        int historyKeyFrameSearchNum_;

        // 相关的运行频率
        double loopClosureFrequency_ = 1.0;

        // gtsam构建位姿图线程
        void initIsam2Params();
        gtsam::Pose3 toGtsamPose(const Pose6D& pose);
        std::shared_ptr<gtsam::ISAM2> isam2_;
        gtsam::NonlinearFactorGraph gtsamGraph_;
        gtsam::Values initialEstimate_;
        gtsam::Values isamCurrentEstimate_;
        std::mutex poseGraph_mtx_;

        gtsam::noiseModel::Diagonal::shared_ptr priorNoise_;
        gtsam::noiseModel::Diagonal::shared_ptr odomNoise_;
        gtsam::noiseModel::Base::shared_ptr robustLoopNoise_;
        gtsam::noiseModel::Base::shared_ptr robustGpsNoise_;

        // gtsam优化结果采纳阈值
        double loopNoiseScore_;
        int graphUpdateTimes_;
        double loopFitnessScoreThreshold_;

        std::shared_ptr<std::thread> loopClosureThread_;
        std::shared_ptr<loopDetector> loopDetector_;
    
    // for save
    private:
        rclcpp::Service<srv_package::srv::SaveMap>::SharedPtr saveMapSrv_;
        void saveMapHandler(const srv_package::srv::SaveMap_Request::SharedPtr req, const srv_package::srv::SaveMap_Response::SharedPtr res);
        bool saveMap(PointCloud::Ptr points);
        bool savePose(std::vector<Pose6D> &poses);
        std::ofstream os_;
        bool isRecordMap_ = false;
        bool isRecordPose_ = false;
        std::string directoryPath_ = "/home/robot/loop_closure_ws/data/";
        std::string poseSavePath_;
        std::string mapSavePath_;
        int num = 0;

    // for offline running
    private:
        bool isRunOffline_ = true;
        std::string load_bag_path_;
        void pubAllWorldCloud();

}; // end of class

}; // end of namespace

#endif