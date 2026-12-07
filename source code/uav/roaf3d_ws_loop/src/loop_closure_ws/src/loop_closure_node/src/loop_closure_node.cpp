#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <rosbag2_cpp/reader.hpp>
#include <rclcpp/serialization.hpp>

#include "loop_closure_node.h"
#include "gps_transformer.h"

namespace loop_closure{

template<typename T>
std::shared_ptr<T> deserialize_msg(rosbag2_storage::SerializedBagMessageSharedPtr msg){
    rclcpp::Serialization<T> deserialization;
    std::shared_ptr<T> ros_msg(new T);
    rclcpp::SerializedMessage serialized_msg(*msg->serialized_data);
    deserialization.deserialize_message(&serialized_msg, ros_msg.get());
    return ros_msg;
}

loopClosureNode::loopClosureNode() : Node("loop_closure_node"){
    loadParams();
    if(isRunOffline_){ // 离线运行时从bag包中读取话题
        loadBag();
    }else{
        initSubs(); // 在线运行时订阅对应的话题
    }
    initPubs();
    initIsam2Params();

    keyFrameClouds_ = std::make_shared<std::vector<PointCloud::Ptr>>();
    keyFramePoses_ = std::make_shared<std::vector<Pose6D>>();
    keyFramePosesUpdated_ = std::make_shared<std::vector<Pose6D>>();
    currCloud_ = std::make_shared<PointCloud>();
    runtime_mtx_ = std::make_shared<std::mutex>();

    gpsTransformer_ = std::make_shared<GPSTransformer>(); // 用于将GPS经纬高数据变换到东北天坐标系

    loopDetector_ = std::make_shared<loopDetector>(std::shared_ptr<rclcpp::Node>(this), ex_il_R_, ex_il_T_);
    loopDetector_->init(); // loopDetector初始化，加载参数
    loopDetector_->getKeyFrameClouds(keyFrameClouds_); // 获取关键帧点云指针
    loopDetector_->getKeyFramePoses(keyFramePoses_, keyFramePosesUpdated_); // 获取关键帧位姿指针
    loopDetector_->getMutex(runtime_mtx_);

    // 检测回环的单独线程
    loopClosureThread_ = std::make_shared<std::thread>([this](){
        RCLCPP_INFO_STREAM(get_logger(), "\033[32m" << "loop detection thread is running at " << std::this_thread::get_id() << "\033[0m");
        loopDetector_->loopClosureThread();
    });
}
loopClosureNode::~loopClosureNode(){
    loopClosureThread_->join();
}

void loopClosureNode::loadParams(){
    isRunOffline_ = this->declare_parameter("common.isRunOffline", true);
    load_bag_path_ = this->declare_parameter("common.load_bag_path", std::string(""));
    cloudTopic_ = this->declare_parameter("common.sub_cloud_topic", std::string("/out/cld/body"));
    odomTopic_ = this->declare_parameter("common.sub_odom_topic", std::string("/out/odom"));
    gpsTopic_ = this->declare_parameter("common.sub_gps_topic", std::string("/gps/fix"));

    pointSkipNum_ = this->declare_parameter("pointSkipNum", 4);

    keyFrameMeterGap_ = this->declare_parameter("keyFrameMeterGap", 2.0);
    double degree = this->declare_parameter("keyFrameDegGap", 10.0);
    keyFrameRadGap_ = deg2rad(degree);
    
    loopNoiseScore_ = this->declare_parameter("loopNoiseScore", 0.1);
    graphUpdateTimes_ = this->declare_parameter("graphUpdateTimes", 3);

    std::vector<double> R, T;
    R = this->declare_parameter("extrinsic_R", std::vector<double>());
    T = this->declare_parameter("extrinsic_T", std::vector<double>());
    ex_il_R_ << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8];
    ex_il_T_ << T[0], T[1], T[2];
    
    std::vector<double> q(4);
    q = this->declare_parameter("GPS_To_Odom", std::vector<double>{1.0, 0.0, 0.0, 0.0});
    GPSToOdom_ = Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
    useGpsAltitude_ = this->declare_parameter("useGpsAltitude", true);
}

void loopClosureNode::loadBag(){
    loop_closure::TicToc t(0);
    rosbag2_cpp::Reader reader;
    try{
        reader.open(load_bag_path_);
    }
    catch(const std::exception& e)
    {   
        RCLCPP_ERROR_STREAM(get_logger(), "\033[31m" << "bag包打开失败，请检查该包是否存在！\033[0m");
        reader.close();
        rclcpp::shutdown(); // 主动关闭节点
    }
    while(reader.has_next()){
        rosbag2_storage::SerializedBagMessageSharedPtr msg = reader.read_next();
        if(msg->topic_name == cloudTopic_){ // 点云
            auto cloud_msg = deserialize_msg<sensor_msgs::msg::PointCloud2>(msg); // 反序列化
            std::lock_guard<std::mutex> lock(cloud_buf_mtx_);
            cloud_buffer_.push(cloud_msg);
        }else if(msg->topic_name == odomTopic_){ // 里程计
            auto odom_msg = deserialize_msg<nav_msgs::msg::Odometry>(msg);
            std::lock_guard<std::mutex> lock(odom_buf_mtx_);
            odom_buffer_.push(odom_msg);
        }else if(msg->topic_name == gpsTopic_){ //GPS
            auto gps_msg = deserialize_msg<sensor_msgs::msg::NavSatFix>(msg);
            std::lock_guard<std::mutex> lock(gps_buf_mtx_);
            gps_buffer_.push(gps_msg);
        }
    }
    reader.close();
    if(cloud_buffer_.empty() || odom_buffer_.empty()){
        RCLCPP_ERROR_STREAM(get_logger(), "\033[31m" << "bag包读取失败，无有效数据\033[0m");
        rclcpp::shutdown();
    }
    poseFrameID_ = odom_buffer_.front()->header.frame_id;
    RCLCPP_INFO_STREAM(get_logger(), "\033[32mtime consumption of load bag is " << t.toc() << " s\033[0m");
}

void loopClosureNode::initSubs(){
    cloudGroup_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    odomGroup_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    gpsGroup_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions cloudOptions, odomOptions, gpsOptions;
    cloudOptions.callback_group = cloudGroup_;
    odomOptions.callback_group = odomGroup_;
    gpsOptions.callback_group = gpsGroup_;

    subBodyCloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(cloudTopic_, 10, [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg){
    //subBodyCloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(cloudTopic_, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg){
        this->cloudCallback(msg);
    }, cloudOptions);
    subOdom_ = this->create_subscription<nav_msgs::msg::Odometry>(odomTopic_, rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry::SharedPtr msg){
        this->odomCallback(msg);
    }, odomOptions);
    subGPS_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(gpsTopic_, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg){
        this->gpsCallback(msg);
    }, gpsOptions);
}

void loopClosureNode::initPubs(){
    std::string pub_odom_name = "/odom_aft_loop";
    std::string pub_cloud_name = "/global_cloud";
    if(isRunOffline_){
        //pub_odom_name = "/out/odom";
        pub_odom_name = "/mavros/odometry/out";  //edit
        pub_cloud_name = "/out/cld/world";
    }
    //pubOdomAftOpt_ = this->create_publisher<nav_msgs::msg::Odometry>(pub_odom_name, 10);
    pubOdomAftOpt_ = this->create_publisher<nav_msgs::msg::Odometry>(pub_odom_name, 10/*rclcpp::SensorDataQoS()*/);
    pubCloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(pub_cloud_name, 10);
    //pubCloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(pub_cloud_name, rclcpp::SensorDataQoS());
    pubFilteredCloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("voxel_sampled_cloud", 10);

    pubPathAftOpt_ = this->create_publisher<nav_msgs::msg::Path>("path_aft_loop", 10);
    pubVisualizeLoop_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("loop_rviz", 10);

    pubGPSOdom_ = this->create_publisher<nav_msgs::msg::Odometry>("gps_position", 10);

    saveMapSrv_ = this->create_service<srv_package::srv::SaveMap>("srv_record_map", 
      [this](const srv_package::srv::SaveMap_Request::SharedPtr req, const srv_package::srv::SaveMap_Response::SharedPtr res){
        this->saveMapHandler(req, res);
    });
}

void loopClosureNode::cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
    cloud_buf_mtx_.lock();
    cloud_buffer_.push(msg);
    cloud_buf_mtx_.unlock();
}

void loopClosureNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg){
    odom_buf_mtx_.lock();
    if(poseFrameID_.empty()){
        poseFrameID_ = msg->header.frame_id;
    }
    odom_buffer_.push(msg);
    odom_buf_mtx_.unlock();
}

void loopClosureNode::gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg){
    gps_buf_mtx_.lock();
    gps_buffer_.push(msg);
    gps_buf_mtx_.unlock();
}

void loopClosureNode::initIsam2Params(){
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = 0.1;
    params.relinearizeSkip = 1;
    isam2_ = std::make_shared<gtsam::ISAM2>(params);
    gtsam::Vector priorNoiseVector(6);
    priorNoiseVector << 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12;
    priorNoise_ = gtsam::noiseModel::Diagonal::Variances(priorNoiseVector);

    gtsam::Vector odomNoiseVector(6);
    odomNoiseVector << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4;
    odomNoise_ = gtsam::noiseModel::Diagonal::Variances(odomNoiseVector);

    gtsam::Vector robustLoopNoiseVector(6);
    robustLoopNoiseVector << loopNoiseScore_, loopNoiseScore_, loopNoiseScore_, loopNoiseScore_, loopNoiseScore_, loopNoiseScore_;
    robustLoopNoise_ = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1.0),
                                                         gtsam::noiseModel::Diagonal::Variances(robustLoopNoiseVector));
    double bigNoiseTolerentToXY = 1000000000.0; // 1e9
    double gpsAltitudeNoiseScore = 250.0; // if height is misaligned after loop clsosing, use this value bigger
    gtsam::Vector robustNoiseVector3(3); // gps factor has 3 elements (xyz)
    robustNoiseVector3 << bigNoiseTolerentToXY, bigNoiseTolerentToXY, gpsAltitudeNoiseScore; // means only caring altitude here. (because LOAM-like-methods tends to be asymptotically flyging)
    robustGpsNoise_ = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1), // optional: replacing Cauchy by DCS or GemanMcClure is okay but Cauchy is empirically good.
                                                        gtsam::noiseModel::Diagonal::Variances(robustNoiseVector3) );
}

Eigen::Vector3f loopClosureNode::getEulers(Eigen::Quaternionf q){

    Eigen::Vector3f angles;
    // roll (x-axis rotation)
    double sinr_cosp = 2 * (q.w() * q.x() + q.y() * q.z());
    double cosr_cosp = 1 - 2 * (q.x() * q.x() + q.y() * q.y());
    angles(0) = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = 2 * (q.w() * q.y() - q.z() * q.x());
    if (std::abs(sinp) >= 1)
        angles(1) = std::copysign(M_PI / 2, sinp); // use 90 degrees if out of range
    else angles(1) = std::asin(sinp);

    // yaw (z-axis rotation)
    double siny_cosp = 2 * (q.w() * q.z() + q.x() * q.y());
    double cosy_cosp = 1 - 2 * (q.y() * q.y() + q.z() * q.z());
    angles(2) = std::atan2(siny_cosp, cosy_cosp);

    return angles;
}

Pose6D loopClosureNode::getPose6D(nav_msgs::msg::Odometry::SharedPtr odom){
    double tx = odom->pose.pose.position.x;
    double ty = odom->pose.pose.position.y;
    double tz = odom->pose.pose.position.z;

    Eigen::Quaternionf q(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
    Eigen::Vector3f eulers = getEulers(q);

    double time = fromMsgTime(odom->header.stamp);
    return Pose6D{tx, ty, tz, eulers(0), eulers(1), eulers(2), time}; 
}

PointCloud::Ptr loopClosureNode::transform2Global(PointCloud::Ptr local_cloud, Pose6D &pose){
    
    PointCloud::Ptr global_cloud = std::make_shared<PointCloud>();

    int cloud_size = local_cloud->size();
    global_cloud->resize(cloud_size);

    Eigen::Affine3f transform = pcl::getTransformation(pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw);

    int numberOfCores = std::thread::hardware_concurrency()+1;
    #pragma omp parallel for num_threads(numberOfCores)
    for(int i=0; i<cloud_size; i++){
        global_cloud->points[i] = local_cloud->points[i];
        Eigen::Vector3f from(local_cloud->points[i].x, local_cloud->points[i].y, local_cloud->points[i].z);
        Eigen::Vector3f to = transform * (ex_il_R_ * from + ex_il_T_);
        global_cloud->points[i].x = to[0];
        global_cloud->points[i].y = to[1];
        global_cloud->points[i].z = to[2];
    }
    return global_cloud;
}

Pose6D loopClosureNode::diffTransformation(const Pose6D& prev, const Pose6D& curr){
    Eigen::Affine3f p = pcl::getTransformation(prev.x, prev.y, prev.z, prev.roll, prev.pitch, prev.yaw);
    Eigen::Affine3f c = pcl::getTransformation(curr.x, curr.y, curr.z, curr.roll, curr.pitch, curr.yaw);
    auto delta = p.matrix().inverse() * c.matrix();
    
    Eigen::Affine3f diff;
    diff.matrix() = delta;

    float dx, dy, dz, droll, dpitch, dyaw;
    pcl::getTranslationAndEulerAngles(diff, dx, dy, dz, droll, dpitch, dyaw);
    
    return Pose6D{double(dx), double(dy), double(dz), double(droll), double(dpitch), double(dyaw)};
}

gtsam::Pose3 loopClosureNode::toGtsamPose(const Pose6D& pose){
    return gtsam::Pose3(gtsam::Rot3::RzRyRx(pose.roll, pose.pitch, pose.yaw), gtsam::Point3(pose.x, pose.y, pose.z));
}
void loopClosureNode::pubAllWorldCloud(){
    static bool isPublished = false;
    if((cloud_buffer_.empty() || odom_buffer_.empty()) && !isPublished){
        PointCloud allCloud;
        std::vector<PointCloud::Ptr> allWorldClouds;
        allWorldClouds.resize(keyFrameClouds_->size());
        int numsCores = std::thread::hardware_concurrency()+1;
        // #pragma omp parallel for num_threads(numsCores) // 并行加速
        for(int i=0; i<keyFramePosesUpdated_->size(); i++){
            // allWorldClouds[i] = transform2Global(keyFrameClouds_->at(i), keyFramePosesUpdated_.at(i));
            PointCloud::Ptr final_global_cloud = transform2Global(keyFrameClouds_->at(i), keyFramePosesUpdated_->at(i));
            sensor_msgs::msg::PointCloud2 msg;
            pcl::toROSMsg(*final_global_cloud, msg);
            msg.header.frame_id = poseFrameID_;
            msg.header.stamp = keyFrameTimes_.back();
            pubCloud_->publish(msg);

            nav_msgs::msg::Odometry odomAftOpt;
            Pose6D &updatedPose = keyFramePosesUpdated_->at(i);
            odomAftOpt.header.frame_id = poseFrameID_;
            odomAftOpt.header.stamp = keyFrameTimes_[i];
            odomAftOpt.pose.pose.position.x = updatedPose.x;
            odomAftOpt.pose.pose.position.y = updatedPose.y;
            odomAftOpt.pose.pose.position.z = updatedPose.z;
            
            Eigen::AngleAxisd aroll(updatedPose.roll, Eigen::Vector3d::UnitX());
            Eigen::AngleAxisd apitch(updatedPose.pitch, Eigen::Vector3d::UnitY());
            Eigen::AngleAxisd ayaw(updatedPose.yaw, Eigen::Vector3d::UnitZ());
            Eigen::Quaterniond q = ayaw * apitch * aroll;
            
            odomAftOpt.pose.pose.orientation.w = q.w();
            odomAftOpt.pose.pose.orientation.x = q.x();
            odomAftOpt.pose.pose.orientation.y = q.y();
            odomAftOpt.pose.pose.orientation.z = q.z();
            pubOdomAftOpt_->publish(odomAftOpt);
            rclcpp::sleep_for(std::chrono::nanoseconds(50000000));
        }
        isPublished = true;
    }
}

void loopClosureNode::run(){
    loop_closure::TicToc t;

    if(isRunOffline_){
        pubAllWorldCloud(); // 如果离线运行，只有在点云全部处理完成后发布一次所有点云
    }
    
    if(!syncData()) return; // 同步点云和位姿
    
    if(!isKeyFrame()) return; // 关键帧筛选

    handleGPSData(); // 筛选当前帧里程计附近的GPS数据并变换到里程计坐标系下

    addOdomFactor(); // 添加里程计因子
    
    addGpsFactor(); // 添加GPS因子
    
    addLoopFactor(); // 添加回环因子
    
    //std::cout << "1111" <<std::endl;
    
    isamUpdate(); // 执行isam2因子图优化
    
    //std::cout << "2222" <<std::endl;
    
    updatePoses(); // 更新位姿
    
    //std::cout << "3333" <<std::endl;
    
    publishOdom(); // 发布里程计和path
    
    //std::cout << "4444" <<std::endl;
    
    publishCloud(); // 发布点云
    
    //std::cout << "5555" <<std::endl;

    // RCLCPP_INFO_STREAM(get_logger(), "time consumption of one loop is " << t.toc() << " ms" );
}

bool loopClosureNode::syncData(){
    if(cloud_buffer_.empty() || odom_buffer_.empty()){
        static double lastAlertTime = -1;
        double currTime = this->get_clock()->now().seconds();
        if(currTime - lastAlertTime > 1.0){
            // RCLCPP_WARN(get_logger(), "buffer is empty, please wait for a moment");
            lastAlertTime = currTime;
        }
        return false;
    }
    double cloud_time = fromMsgTime(cloud_buffer_.front()->header.stamp);
    double odom_time = fromMsgTime(odom_buffer_.front()->header.stamp);
    if(cloud_time < odom_time){
        while(cloud_time < odom_time && !cloud_buffer_.empty()){
            cloud_buffer_.pop();
            if(!cloud_buffer_.empty()){
                cloud_time = fromMsgTime(cloud_buffer_.front()->header.stamp);
            }
        }
    }else if(odom_time < cloud_time){
        while(odom_time < cloud_time && !odom_buffer_.empty()){
            odom_buffer_.pop();
            if(!odom_buffer_.empty()){
                odom_time = fromMsgTime(odom_buffer_.front()->header.stamp);
            }
        }
    }else{
        return true;
    }
    if(cloud_time != odom_time){
        return false;
    }
    return true;
}

bool loopClosureNode::isKeyFrame(){
    static int odomNum = 0;
    bool is_key_frame = false;
    //if(odomNum % 2 == 0){
    if(odomNum % 1 == 0){  //edit
        is_key_frame = true;
    }
    odomNum++;
    /* static double last_odom_time = -1.0;
    bool is_key_frame = false;
    if(keyFramePoses_->empty()){
        last_odom_time = fromMsgTime(odom_buffer_.front()->header.stamp);
        is_key_frame = true;
    }else{
        double curr_odom_time = fromMsgTime(odom_buffer_.front()->header.stamp);
        if(curr_odom_time - last_odom_time > 0.15){
            last_odom_time = curr_odom_time;
            is_key_frame = true;
        }else{
            is_key_frame = false;
        }
    } */
    if(is_key_frame){
        auto curr_cloud_msg = cloud_buffer_.front();
        auto curr_odom_msg = odom_buffer_.front();
        PointCloud::Ptr downSampledCloud = std::make_shared<PointCloud>();
        pcl::fromROSMsg(*curr_cloud_msg, *currCloud_);

        // 降采样, 结果用于后续ICP匹配，非降采样的则只用于发布
        // pcl::VoxelGrid<PointType> downsample;
        // downsample.setLeafSize(0.5, 0.5, 0.5);
        // downsample.setInputCloud(currCloud_);
        // downsample.filter(*downSampledCloud);
        pcl::copyPointCloud(*currCloud_, *downSampledCloud); // 目前roaf3d发布的点云是降采样后的，所以这里不用降采样了

        sensor_msgs::msg::PointCloud2 voxelSampledCloud;
        pcl::toROSMsg(*downSampledCloud, voxelSampledCloud);
        voxelSampledCloud.header.frame_id = "odom";
        voxelSampledCloud.header.stamp = curr_odom_msg->header.stamp;
        pubFilteredCloud_->publish(voxelSampledCloud);

        // std::cout << "downSampledCloud.size = " << downSampledCloud->size() << std::endl;
        
        runtime_mtx_->lock();
        keyFrameClouds_->push_back(downSampledCloud);
        Pose6D currPose = getPose6D(curr_odom_msg);
        keyFramePoses_->push_back(currPose);
        keyFramePosesUpdated_->push_back(currPose);
        keyFrameTimes_.push_back(curr_odom_msg->header.stamp);
        runtime_mtx_->unlock();

        cloud_buffer_.pop();
        odom_buffer_.pop();

        // 将单帧局部点云送入loopDetector，构建描述子
        if(loopDetector_->useDescriptor){
            loopDetector_->createDescriptor(downSampledCloud, currPose);
        }
        return true;
    }
    cloud_buffer_.pop();
    odom_buffer_.pop();
    return false;
}

void loopClosureNode::handleGPSData(){
    static int gpsNum = 0;
    if(gps_buffer_.empty()) return;
    // 筛选关键帧附近的GPS
    gps_buf_mtx_.lock();
    while(!gps_buffer_.empty()){
        auto gpsMsg = gps_buffer_.front();
        double gpsTime = fromMsgTime(gpsMsg->header.stamp);
        double odomTime = keyFramePoses_->back().time;
        if(std::fabs(odomTime - gpsTime) <= 0.1){
            // std::cout << std::fixed << "odomTime = " << odomTime << "\t" << "gpsTime = " << gpsTime <<std::endl;
            gpsNum++;
            // std::cout << "gpsNum = " << gpsNum << std::endl;
            nav_msgs::msg::Odometry gpsOdom;
            gpsOdom.header.stamp = keyFrameTimes_.back();
            gpsOdom.header.frame_id = poseFrameID_;
            static Pose6D odomForGpsInit = keyFramePoses_->back();
            if(!isGPSInit_){
                gpsTransformer_->setENUOrigin(gpsMsg->longitude, gpsMsg->latitude, gpsMsg->altitude);
                odomForGpsInit = keyFramePoses_->back();
                // 如果刚开始时gps的精度并不高时，考虑将协方差增大一点，这样priorFactor就可以足够约束GPS带来的误差了，或者再降低priorFactor的协方差
                std::vector<double> gpsOrigin = {odomForGpsInit.x, odomForGpsInit.y, odomForGpsInit.z, 0.1, 0.1, 0.1};
                gpsCandidates_.push_back(gpsOrigin);
                gpsOdom.pose.pose.position.x = gpsOrigin[0];
                gpsOdom.pose.pose.position.y = gpsOrigin[1];
                gpsOdom.pose.pose.position.z = gpsOrigin[2];
                pubGPSOdom_->publish(gpsOdom);
                isGPSInit_ = true;
            }else{
                if(gpsNum % 50 == 0){
                    gpsTransformer_->setLLA(gpsMsg->longitude, gpsMsg->latitude, gpsMsg->altitude);
                    const std::vector<double>& enuGpsData = gpsTransformer_->returnENUcoordinates();
                    Eigen::Vector3d gpsData(enuGpsData[0] + odomForGpsInit.x, enuGpsData[1] + odomForGpsInit.y, enuGpsData[2] + odomForGpsInit.z);
                    gpsData = GPSToOdom_.inverse().normalized() * gpsData;
                    std::vector<double> gpsDataWithCov = {gpsData[0], gpsData[1],  gpsData[2]};
                    gpsDataWithCov.push_back(gpsMsg->position_covariance[0]);
                    gpsDataWithCov.push_back(gpsMsg->position_covariance[4]);
                    gpsDataWithCov.push_back(gpsMsg->position_covariance[8]);
                    gpsCandidates_.push_back(gpsDataWithCov);

                    gpsOdom.pose.pose.position.x = gpsDataWithCov[0];
                    gpsOdom.pose.pose.position.y = gpsDataWithCov[1];
                    gpsOdom.pose.pose.position.z = gpsDataWithCov[2];
                    pubGPSOdom_->publish(gpsOdom);
                }
            }
            gps_buffer_.pop();
            break;
        }else if(gpsTime < odomTime - 0.1){
            // std::cout << "not find gps data" << std::endl;
            gps_buffer_.pop();
        }else{
            // std::cout << "not find gps data" << std::endl;
            break;
        }
    }
    gps_buf_mtx_.unlock();
}

void loopClosureNode::addOdomFactor(){
    if(keyFramePoses_->size() == 1){
        gtsamGraph_.add(gtsam::PriorFactor<gtsam::Pose3>(0, toGtsamPose(keyFramePoses_->at(0)), priorNoise_));
        initialEstimate_.insert(0, toGtsamPose(keyFramePoses_->at(0)));
        std::cout << "node graph has been made!" << std::endl;
    }else{
        gtsam::Pose3 poseFrom = toGtsamPose(keyFramePoses_->at(keyFramePoses_->size()-2));
        gtsam::Pose3 poseTo = toGtsamPose(keyFramePoses_->at(keyFramePoses_->size()-1));

        gtsamGraph_.add(gtsam::BetweenFactor<gtsam::Pose3>(keyFramePoses_->size()-2, keyFramePoses_->size()-1, poseFrom.between(poseTo), odomNoise_));

        initialEstimate_.insert(keyFramePoses_->size()-1, poseTo);
        if(keyFramePoses_->size() % 50 == 0){
            std::cout << keyFramePoses_->size() << " nodes has been added to gtsamGraph" << std::endl;
        }
    }
}

// TODO
void loopClosureNode::addGpsFactor(){
    if(gpsCandidates_.empty()) return;
    std::cout << "\033[35m" << "prepare to add GPS factor" << "\033[0m" << std::endl;
    auto gpsData = gpsCandidates_.back();
    gtsam::Point3 gpsPosition(gpsData[0], gpsData[1], gpsData[2]);
    gtsam::Vector gpsNoiseVec(3);
    // gpsNoiseVec << gpsData[3], gpsData[4], gpsData[5]; 
    gpsNoiseVec << 0.1, 0.1, 0.1;  // 关键参数，需要根据GPS的世界情况调整，值越小，认为GPS的精度越高

    if(!useGpsAltitude_){
        gpsPosition[2] = keyFramePosesUpdated_->back().z;
        gpsNoiseVec[2] = 50.0; // 不使用GPS的高度信息的时候，默认使用里程计的高度信息，此时协方差不宜太小，应大于回环的误差
                              // 太小的话意味着高度信息足够可靠，回环就无法进行纠正了, 也可以手动估计出优化后的位姿高度的协方差
    }
    robustGpsNoise_ = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1),
                                                        gtsam::noiseModel::Diagonal::Variances(gpsNoiseVec));
    // gtsam::noiseModel::Diagonal::shared_ptr gpsNoiseModel = gtsam::noiseModel::Diagonal::Variances(gpsNoiseVec);
    gtsamGraph_.add(gtsam::GPSFactor(keyFramePoses_->size()-1, gpsPosition, robustGpsNoise_));
    gpsCandidates_.clear();
}

void loopClosureNode::addLoopFactor(){

    auto detectedKeys = loopDetector_->returnDetectedKeys();
    if(detectedKeys.empty()) return;
    auto relativePoses = loopDetector_->returnRelativePoses();

    std::cout << "\033[34m" << "prepare to add loop factor" << "\033[0m" << std::endl;
    for(int i=0; i<detectedKeys.size(); i++){
        int curr_index = detectedKeys[i].first;
        int loop_index = detectedKeys[i].second;
        gtsam::Pose3 relative_pose = relativePoses[i];
        gtsamGraph_.add(gtsam::BetweenFactor<gtsam::Pose3>(curr_index, loop_index, relative_pose, robustLoopNoise_));
    }
    isFindLoop_ = true;
}

void loopClosureNode::isamUpdate(){
    loop_closure::TicToc t;
    isam2_->update(gtsamGraph_, initialEstimate_);
    isam2_->update();

    if(isFindLoop_){
        for(int i=0; i<graphUpdateTimes_; i++){
            isam2_->update();
        }
    }
    // std::cout << "\033[34m" << "time consumption of performing isam update is " << t.toc() << " ms\033[0m" <<std::endl;
    gtsamGraph_.resize(0);
    initialEstimate_.clear();

    isamCurrentEstimate_ = isam2_->calculateEstimate();
}

void loopClosureNode::updatePoses(){
    for(int i=0; i<isamCurrentEstimate_.size(); i++){
        Pose6D &pose = keyFramePosesUpdated_->at(i);
        pose.x = isamCurrentEstimate_.at<gtsam::Pose3>(i).translation().x();
        pose.y = isamCurrentEstimate_.at<gtsam::Pose3>(i).translation().y();
        pose.z = isamCurrentEstimate_.at<gtsam::Pose3>(i).translation().z();
        pose.roll = isamCurrentEstimate_.at<gtsam::Pose3>(i).rotation().roll();
        pose.pitch = isamCurrentEstimate_.at<gtsam::Pose3>(i).rotation().pitch();
        pose.yaw = isamCurrentEstimate_.at<gtsam::Pose3>(i).rotation().yaw();
    }
}

void loopClosureNode::publishOdom(){
    nav_msgs::msg::Odometry odomAftOpt;
    Pose6D &updatedPose = keyFramePosesUpdated_->back();
    odomAftOpt.header.frame_id = poseFrameID_;
    odomAftOpt.header.stamp = keyFrameTimes_.back();
    odomAftOpt.pose.pose.position.x = updatedPose.x;
    odomAftOpt.pose.pose.position.y = updatedPose.y;
    odomAftOpt.pose.pose.position.z = updatedPose.z;
    
    Eigen::AngleAxisd aroll(updatedPose.roll, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd apitch(updatedPose.pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd ayaw(updatedPose.yaw, Eigen::Vector3d::UnitZ());
    Eigen::Quaterniond q = ayaw * apitch * aroll;
    
    odomAftOpt.pose.pose.orientation.w = q.w();
    odomAftOpt.pose.pose.orientation.x = q.x();
    odomAftOpt.pose.pose.orientation.y = q.y();
    odomAftOpt.pose.pose.orientation.z = q.z();
    //pubOdomAftOpt_->publish(odomAftOpt);

    pathAftOpt_.header = odomAftOpt.header;

    geometry_msgs::msg::PoseStamped path_pose;
    path_pose.header = odomAftOpt.header;
    path_pose.pose = odomAftOpt.pose.pose;

    pathAftOpt_.poses.push_back(path_pose);
    // 更新路径
    for(int i=0; i<keyFramePosesUpdated_->size(); i++){
        auto &p = pathAftOpt_.poses[i];
        Eigen::AngleAxisd aroll(keyFramePosesUpdated_->at(i).roll, Eigen::Vector3d::UnitX());
        Eigen::AngleAxisd apitch(keyFramePosesUpdated_->at(i).pitch, Eigen::Vector3d::UnitY());
        Eigen::AngleAxisd ayaw(keyFramePosesUpdated_->at(i).yaw, Eigen::Vector3d::UnitZ());
        Eigen::Quaterniond q = ayaw * apitch * aroll;
        p.pose.orientation.w = q.w();
        p.pose.orientation.x = q.x();
        p.pose.orientation.y = q.y();
        p.pose.orientation.z = q.z();

        p.pose.position.x = keyFramePosesUpdated_->at(i).x;
        p.pose.position.y = keyFramePosesUpdated_->at(i).y;
        p.pose.position.z = keyFramePosesUpdated_->at(i).z;
    }
    pubPathAftOpt_->publish(pathAftOpt_);
}

void loopClosureNode::publishCloud(){
    if(!isRunOffline_){
        PointCloud::Ptr global_cloud;
        global_cloud = transform2Global(currCloud_, keyFramePosesUpdated_->back());
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*global_cloud, cloud_msg);
        cloud_msg.header.frame_id = poseFrameID_;
        cloud_msg.header.stamp = keyFrameTimes_.back();
        pubCloud_->publish(cloud_msg);

        // save
        if(isRecordMap_){
            saveMap(currCloud_);
        }
    }
}

void loopClosureNode::saveMapHandler(const srv_package::srv::SaveMap_Request::SharedPtr req, const srv_package::srv::SaveMap_Response::SharedPtr res){
    isRecordMap_ = req->is_record_map;
    isRecordPose_ = req->is_record_pose;
    if(isRecordMap_){
        mapSavePath_ = directoryPath_ + req->str_map_name + "_points.map";
        std::ofstream os;
        os.open(mapSavePath_, std::ios::out);
        os.close();
    }
    if(isRecordPose_){
        poseSavePath_ = directoryPath_ + req->str_map_name + "_Pose6D.map";
        std::ofstream os;
        os.open(poseSavePath_, std::ios::out);
        os.close();
        savePose(*keyFramePosesUpdated_);
    }
    if(isRecordMap_ && !isRecordPose_){
        res->feedback = "prepare to save key frame points!";
    }else if(!isRecordMap_ && isRecordPose_){
        res->feedback = "prepare to save key frame poses!";
    }else{
        res->feedback = "\033[33m!!!map or pose will not be saved!!!\033[0m";
    }
}

bool loopClosureNode::saveMap(PointCloud::Ptr cloud){
    os_.open(mapSavePath_, std::ios::out | std::ios::app | std::ios::binary);
    if(!os_.is_open()) return false;
    int cloudSize = cloud->size();
    os_.write((char*)&cloudSize, sizeof(int));
    for(int i=0; i<cloudSize; i++){
        pcl::PointXYZI p;
        p.x = cloud->points[i].x;
        p.y = cloud->points[i].y;
        p.z = cloud->points[i].z;
        p.intensity = cloud->points[i].intensity;
        os_.write((char*)&p, sizeof(pcl::PointXYZI));
    }
    os_.close();
    return true;
}

bool loopClosureNode::savePose(std::vector<Pose6D> &poses){
    os_.open(poseSavePath_, std::ios::out);
    os_.close();
    os_.open(poseSavePath_, std::ios::out | std::ios::app | std::ios::binary);
    if(!os_.is_open()) return false;
    for(int i=0; i<poses.size(); i++){
        Pose6D pose = poses[i];
        os_.write((char*)&pose, sizeof(Pose6D));
    }
    os_.close();
    return true;
}
};
