
#include <map>
#include <vector>
#include <pcl/kdtree/kdtree_flann.h>
#include <gtsam/geometry/Pose3.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/icp.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <mutex>
#include <Eigen/Eigen>

#include "utils.hpp"

#include "Scancontext.h"

using PointType = pcl::PointXYZI;
using PointCloud = pcl::PointCloud<PointType>;
using namespace loop_closure;

class loopDetector{
    public:
        loopDetector() = default;
        loopDetector(std::shared_ptr<rclcpp::Node> node, Eigen::Matrix3f &R, Eigen::Vector3f &T);
        ~loopDetector();
        void loopClosureThread();
        void init();
        void getKeyFramePoses(const std::shared_ptr<std::vector<Pose6D>> keyPoses, const std::shared_ptr<std::vector<Pose6D>> updatedKeyPoses);
        void getKeyFrameClouds(const std::shared_ptr<std::vector<PointCloud::Ptr>> keyClouds);
        void createDescriptor(const PointCloud::Ptr cloud, const Pose6D &pose);
        void getMutex(std::shared_ptr<std::mutex> mtx);
        std::vector<gtsam::Pose3> returnRelativePoses();
        std::vector<std::pair<int, int>> returnDetectedKeys();
        bool useDescriptor = false;
    private:
        Eigen::Matrix3f ex_il_R_ = Eigen::Matrix3f::Identity();
        Eigen::Vector3f ex_il_T_ = Eigen::Vector3f::Zero();

        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubSTDline_;
        rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pubSTDtime_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCornerPoints_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubKeyClouds_;

        loopConfig params_;
        std::shared_ptr<rclcpp::Node> loopNode_;
        std::shared_ptr<std::vector<Pose6D>> keyFramePoses_ = nullptr;
        std::shared_ptr<std::vector<Pose6D>> updatedKeyFramePoses_ = nullptr;
        std::shared_ptr<std::vector<PointCloud::Ptr>> keyFrameClouds_ = nullptr;
        std::shared_ptr<std::mutex> sharedMtx_;
        std::mutex mtx_;

        bool useScanContext_ = false;
        std::shared_ptr<SCManager> scanContextManager_ = nullptr;

        void performLoopClosure();
        void visualizeLoopNode();
        int getLoopKeyFrameIndex(const int currIndex);
        void performIcp(const int curr_index, const int loop_index);
        PointCloud::Ptr transform2Global(const PointCloud::Ptr local_cloud, const Pose6D &pose);
        std::map<int, int> loopIndexMap_;
        std::vector<std::pair<int, int>> lc_detected_pairs_;
        std::vector<gtsam::Pose3> relativePoses_;
        int latestLoopIndex_ = -1;

        pcl::KdTreeFLANN<PointType>::Ptr kdTreeSearch_;
        loop_closure::TicToc t_;

        int num = 0;
};