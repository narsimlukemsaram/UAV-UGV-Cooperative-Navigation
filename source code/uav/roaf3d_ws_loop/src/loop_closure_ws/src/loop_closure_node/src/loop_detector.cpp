#include "loop_detector.h"

loopDetector::loopDetector(std::shared_ptr<rclcpp::Node> node, Eigen::Matrix3f &R, Eigen::Vector3f &T){
    loopNode_ = node;
    ex_il_R_ = R;
    ex_il_T_ = T;
    kdTreeSearch_ = std::make_shared<pcl::KdTreeFLANN<PointType>>();
    pubSTDline_ = loopNode_->create_publisher<visualization_msgs::msg::MarkerArray>("std_descriptor_line", 10);
    pubSTDtime_ = loopNode_->create_publisher<std_msgs::msg::Header>("std_run_time", 10);
    pubCornerPoints_ =  loopNode_->create_publisher<sensor_msgs::msg::PointCloud2>("std_corner_points", 10);
    pubKeyClouds_ =  loopNode_->create_publisher<sensor_msgs::msg::PointCloud2>("std_key_clouds", 10);
}

loopDetector::~loopDetector(){

}

void loopDetector::init(){
    // 是否适用描述子
    useDescriptor = loopNode_->declare_parameter("useDescriptor", false);

    // 初始化scancontext
    useScanContext_ = loopNode_->declare_parameter("scancontext.useScanContext", false);
    scanContextConfig &scfg = params_.sc_cfg;
    scfg.scDisThresh = loopNode_->declare_parameter("scancontext.scDisThresh", 0.3);
    scfg.scMaximumRadius = loopNode_->declare_parameter("scancontext.scMaximumRadius", 80.0);
    scanContextManager_ = std::make_shared<SCManager>();
    scanContextManager_->setSCdistThres(scfg.scDisThresh);
    scanContextManager_->setMaximumRadius(scfg.scMaximumRadius);

    // 初始化普通参数
    params_.currFrameNumForICP = loopNode_->declare_parameter("currFrameNumForICP", 1);
    params_.loopDetectionHz = loopNode_->declare_parameter("loopClosureFrequency", 1.0);
    params_.loopFitnessScoreThresshold = loopNode_->declare_parameter("loopFitnessScoreThresshold", 0.2);
    params_.directoryPath = loopNode_->declare_parameter("directoryPath", std::string(""));
    params_.historyKeyFrameSearchNum = loopNode_->declare_parameter("historyKeyFrameSearchNum", 25);
    params_.historyKeyFrameSearchRadius = loopNode_->declare_parameter("historyKeyFrameSearchRadius", 2.0);
    params_.historyKeyFrameSearchTimeDiff = loopNode_->declare_parameter("historyKeyFrameSearchTimeDiff", 30.0);
}

void loopDetector::loopClosureThread(){

    rclcpp::WallRate rate(params_.loopDetectionHz);

    while(rclcpp::ok()){

        performLoopClosure();
        // visualizeLoopNode();
        rate.sleep();
    }
}

void loopDetector::getKeyFramePoses(const std::shared_ptr<std::vector<Pose6D>> keyPoses, const std::shared_ptr<std::vector<Pose6D>> updatedKeyPoses){
    keyFramePoses_ = keyPoses;
    updatedKeyFramePoses_ = updatedKeyPoses;
}

void loopDetector::getKeyFrameClouds(const std::shared_ptr<std::vector<PointCloud::Ptr>> keyClouds){
    keyFrameClouds_ = keyClouds;
}

void loopDetector::createDescriptor(const PointCloud::Ptr cloud, const Pose6D &pose){
    if(useDescriptor && useScanContext_){
        scanContextManager_->makeAndSaveScancontextAndKeys(*cloud);
    }
}

void loopDetector::getMutex(const std::shared_ptr<std::mutex> mtx){
    sharedMtx_ = mtx;
}

std::vector<gtsam::Pose3> loopDetector::returnRelativePoses(){
    mtx_.lock();
    auto result = relativePoses_;
    relativePoses_.clear();
    mtx_.unlock();
    return result;
}

std::vector<std::pair<int, int>> loopDetector::returnDetectedKeys(){
    mtx_.lock();
    auto result = lc_detected_pairs_;
    lc_detected_pairs_.clear();
    mtx_.unlock();
    return result;
}

void loopDetector::performLoopClosure(){

    if(keyFramePoses_ == nullptr || keyFrameClouds_ == nullptr) return;
    // if(useIris_){
    //     if(keyFramePoses_->size() != irisFeatures_.size()) return;
    // }

    int currKeyFrameIndex = -1;
    int loopKeyFrameIndex = -1;

    if(useScanContext_){
        if(keyFramePoses_->size() < scanContextManager_->NUM_EXCLUDE_RECENT){
            return;
        }
        currKeyFrameIndex = keyFramePoses_->size() - 1;
        double s = getClock();
        auto detectResult = scanContextManager_->detectLoopClosureID(); // first: index, second: yaw diff 
        double e = getClock();
        std::cout << "\033[32m" << "scancontext time = " << e-s << "\033[0m" << std::endl;

        loopKeyFrameIndex = detectResult.first;
        if(loopKeyFrameIndex == -1){
            return;
        }
        std::cout << "\033[32m" << "SC LOOP DETECTED between " << loopKeyFrameIndex << " and " << currKeyFrameIndex << "\033[0m" << std::endl;

    }else{
        if(keyFramePoses_->empty() || updatedKeyFramePoses_->empty()) return;

        currKeyFrameIndex = updatedKeyFramePoses_->size()-1;

        loopKeyFrameIndex = getLoopKeyFrameIndex(currKeyFrameIndex);    

        if(loopKeyFrameIndex == -1 || loopKeyFrameIndex == currKeyFrameIndex){
            return;
        }
        std::cout << "\033[32m" << "RS LOOP DETECTED between " << loopKeyFrameIndex << " and " << currKeyFrameIndex << "\033[0m" << std::endl;
    }
    if(loopKeyFrameIndex == latestLoopIndex_){
        // return; // 将上一次找到的回环帧的ID记录下来，如果下一次还是认为该帧是当前帧的回环帧，则机器人可能在此处停驻，不再检测回环，检测也可以
    }

    performIcp(currKeyFrameIndex, loopKeyFrameIndex); // 执行icp匹配，添加回环因子

    latestLoopIndex_ = loopKeyFrameIndex;
}

int loopDetector::getLoopKeyFrameIndex(const int currIndex){

    if(loopIndexMap_.find(currIndex) != loopIndexMap_.end()){
        return -1;
    }
    sharedMtx_->lock();
    PointCloud::Ptr cloud_of_pose = std::make_shared<PointCloud>();
    for(int i=0; i<=currIndex; i++){
        auto &pose = updatedKeyFramePoses_->at(i);
        PointType p;
        p.x = pose.x;
        p.y = pose.y;
        p.z = pose.z;
        cloud_of_pose->push_back(p);
    }
    sharedMtx_->unlock();

    std::vector<int> index_of_searched;
    std::vector<float> dis_of_searched;

    kdTreeSearch_->setInputCloud(cloud_of_pose);
    kdTreeSearch_->radiusSearch(cloud_of_pose->back(), params_.historyKeyFrameSearchRadius, index_of_searched, dis_of_searched, 0);

    // 找到时间上相隔最远的一帧作为回环帧
    double preTimeDiff = 0.0;
    int loopIndex = -1;
    for(int i=0; i<index_of_searched.size(); i++){
        int id = index_of_searched[i];
        double timeDiff = std::fabs(keyFramePoses_->at(currIndex).time - keyFramePoses_->at(id).time);
        if(timeDiff < params_.historyKeyFrameSearchTimeDiff){
            continue;
        }
        if(timeDiff > preTimeDiff){
            loopIndex = id;
        }
        preTimeDiff = timeDiff;
    }
    return loopIndex;
}

void loopDetector::performIcp(int curr_index, int loop_index){

    if(keyFrameClouds_->size() != keyFramePoses_->size()) return;

    PointCloud::Ptr curr_cloud = std::make_shared<PointCloud>();

    if(useScanContext_){
        if(params_.currFrameNumForICP == 0){
            *curr_cloud += *transform2Global(keyFrameClouds_->at(curr_index), keyFramePoses_->at(loop_index));
        }else{
            for(int i = -params_.currFrameNumForICP; i <= params_.currFrameNumForICP; i++){
                int keyNear = curr_index + i;
                if(keyNear < 0 || keyNear > keyFrameClouds_->size()-1){
                    continue;
                }
                *curr_cloud += *transform2Global(keyFrameClouds_->at(keyNear), keyFramePoses_->at(keyNear));
            }
        }
    }else{
        // 可以选择做局部地图与局部地图之间的icp匹配还是单帧点云和局部地图之间的匹配
        for(int i = -params_.currFrameNumForICP; i <= params_.currFrameNumForICP; i++){
            int keyNear = curr_index + i;
            if(keyNear < 0 || keyNear > keyFrameClouds_->size()-1){
                continue;
            }
            *curr_cloud += *transform2Global(keyFrameClouds_->at(keyNear), keyFramePoses_->at(keyNear));
        }
        // *curr_cloud = *transform2Global(keyFrameClouds_.at(curr_index), keyFramePoseVec.at(loop_index));
    }

    PointCloud::Ptr loop_clouds = std::make_shared<PointCloud>();
    for(int i = -params_.historyKeyFrameSearchNum; i <= params_.historyKeyFrameSearchNum; i++){
        int keyNear = loop_index + i;
        if(keyNear < 0 || keyNear > keyFrameClouds_->size()-1){
            continue;
        }
        *loop_clouds += *transform2Global(keyFrameClouds_->at(keyNear), keyFramePoses_->at(keyNear));
    }

    if(loop_clouds->empty()){
        std::cout << "can not find history loop clouds" << std::endl;
        return;
    }
    // 降采样
    PointCloud::Ptr downSampledLoopCloud = std::make_shared<PointCloud>();
    pcl::VoxelGrid<PointType> downSample;
    downSample.setLeafSize(0.5, 0.5, 0.5);
    downSample.setInputCloud(loop_clouds);
    downSample.filter(*downSampledLoopCloud);

    PointCloud::Ptr downSampledCurrCloud = curr_cloud;
    if(params_.currFrameNumForICP != 0){
        downSampledCurrCloud = std::make_shared<PointCloud>();
        downSample.setInputCloud(curr_cloud);
        downSample.filter(*downSampledCurrCloud);
    }

    Eigen::Matrix4f register_result;
    Eigen::Affine3f error;
    float x, y, z, roll, pitch, yaw;
    gtsam::Pose3 poseFrom = gtsam::Pose3::Identity();
    gtsam::Pose3 poseTo = gtsam::Pose3::Identity();

    pcl::IterativeClosestPoint<PointType, PointType> icp;
    icp.setMaxCorrespondenceDistance(100); // 设置参与icp匹配的最远距离
    icp.setMaximumIterations(100); // 最大迭代次数，根据cpu的运算能力调整
    icp.setTransformationEpsilon(1e-6); // 前后两次迭代得到的变换矩阵之间的误差，用于判断是否收敛
    icp.setEuclideanFitnessEpsilon(1e-6); // 用前后两次迭代得到的变换矩阵对对应点变换后，点对之间的差，用于判断首否收敛
    icp.setRANSACIterations(0);
    icp.setInputSource(downSampledCurrCloud);
    icp.setInputTarget(downSampledLoopCloud);
    
    double s1 = getClock();
    PointCloud::Ptr unused_result = std::make_shared<PointCloud>();
    icp.align(*unused_result);
    double s2 = getClock();
    std::cout << "time of icp = " << s2 - s1 << std::endl;
    
    double score = icp.getFitnessScore();
    if( !icp.hasConverged() || score > params_.loopFitnessScoreThresshold){
        std::cout << "\033[33m" << "icp match is failed, Score is " << score << "\033[0m" << std::endl;
        return;
    }else{
        std::cout << "\033[32m" << "icp is successful, Score is " << score << "\033[0m" << std::endl;
    }
    register_result = icp.getFinalTransformation();
    error.matrix() = register_result;
    /* gtsam::Vector Vector6(6);
        float noiseScore = icp.getFitnessScore();
        Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore, noiseScore;
        gtsam::noiseModel::Diagonal::shared_ptr constraintNoise = gtsam::noiseModel::Diagonal::Variances(Vector6);
        loopNoises_.push_back(constraintNoise);
        poseGraph_mtx_.unlock(); */

    std::cout << register_result << std::endl;
    // pcl::io::savePCDFile(params_.directoryPath + "map/currMap_" + std::to_string(num) + ".pcd", *downSampledCurrCloud);
    // pcl::io::savePCDFile(params_.directoryPath + "map/localmap_" + std::to_string(num) + ".pcd", *downSampledLoopCloud);
    // num++;
    if(params_.currFrameNumForICP == 0){
        pcl::getTranslationAndEulerAngles(error, x, y, z, roll, pitch, yaw);
        poseFrom = gtsam::Pose3(gtsam::Rot3::RzRyRx(roll, pitch, yaw), gtsam::Point3(x, y, z));
        poseTo = gtsam::Pose3(gtsam::Rot3::RzRyRx(0, 0, 0), gtsam::Point3(0, 0, 0));
    }else{
        Pose6D pose = keyFramePoses_->at(curr_index);
        Eigen::Affine3f pose_before = pcl::getTransformation(pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw);
        Eigen::Affine3f pose_after = error * pose_before;

        pcl::getTranslationAndEulerAngles(pose_after, x, y, z, roll, pitch, yaw);
        auto &loop_pose = keyFramePoses_->at(loop_index);
        poseFrom = gtsam::Pose3(gtsam::Rot3::RzRyRx(roll, pitch, yaw), gtsam::Point3(x, y, z));
        poseTo = gtsam::Pose3(gtsam::Rot3::RzRyRx(loop_pose.roll, loop_pose.pitch, loop_pose.yaw), 
                              gtsam::Point3(loop_pose.x, loop_pose.y, loop_pose.z));
    }
    mtx_.lock();
    loopIndexMap_[curr_index] = loop_index;
    lc_detected_pairs_.push_back(std::make_pair(curr_index, loop_index));
    relativePoses_.push_back(poseFrom.between(poseTo));
    mtx_.unlock();
}

/* void loopDetector::visualizeLoopNode(){

    if(loopIndexMap_.empty()) return;

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker markerNode;
    markerNode.header.frame_id = "odom";
    markerNode.header.stamp = loopNode_->get_clock()->now();
    markerNode.action = visualization_msgs::msg::Marker::ADD;
    markerNode.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    markerNode.ns = "loop nodes";
    markerNode.id = 0;
    markerNode.scale.x = 0.3; markerNode.scale.y = 0.3; markerNode.scale.z = 0.3; 
    markerNode.color.r = 0; markerNode.color.g = 0.8; markerNode.color.b = 1;
    markerNode.color.a = 1;

    visualization_msgs::msg::Marker markerEdge;
    markerEdge.header.frame_id = "odom";
    markerEdge.header.stamp = loopNode_->get_clock()->now();
    markerEdge.action = visualization_msgs::msg::Marker::ADD;
    markerEdge.type = visualization_msgs::msg::Marker::LINE_LIST;
    markerEdge.ns = "loop edges";
    markerEdge.id = 1;
    markerEdge.pose.orientation.w = 1;
    markerEdge.scale.x = 0.1;
    markerEdge.color.r = 0.9; markerEdge.color.g = 0.9; markerEdge.color.b = 0;
    markerEdge.color.a = 1;

    for(auto it = loopIndexMap_.begin(); it != loopIndexMap_.end(); it++){
        int curr_key = it->first;
        int loop_key = it->second;
        geometry_msgs::msg::Point p;
        p.x = keyFramePoses_->at(curr_key).x;
        p.y = keyFramePoses_->at(curr_key).y;
        p.z = keyFramePoses_->at(curr_key).z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
        p.x = keyFramePoses_->at(loop_key).x;
        p.y = keyFramePoses_->at(loop_key).y;
        p.z = keyFramePoses_->at(loop_key).z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
    }
    markers.markers.push_back(markerNode);
    markers.markers.push_back(markerEdge);
    pubVisualizeLoop_->publish(markers);
} */

PointCloud::Ptr loopDetector::transform2Global(const PointCloud::Ptr local_cloud, const Pose6D &pose){
    
    PointCloud::Ptr global_cloud = std::make_shared<PointCloud>();

    int cloud_size = local_cloud->size();
    global_cloud->resize(cloud_size);

    Eigen::Affine3f transform = pcl::getTransformation(pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw);

    int numberOfCores = std::thread::hardware_concurrency() + 1;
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