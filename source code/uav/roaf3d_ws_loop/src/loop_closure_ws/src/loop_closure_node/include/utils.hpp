#pragma once

#include <cmath>
#include <chrono>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace loop_closure{

struct Pose6D{
    double x;
    double y;
    double z;
    double roll;
    double pitch;
    double yaw;
    double time;
};

struct scanContextConfig{
    double scDisThresh;
    double scMaximumRadius;
};

struct loopConfig{
    scanContextConfig sc_cfg;
    std::vector<double> R;
    std::vector<double> T;
    int loopDetectionHz;
    double loopFitnessScoreThresshold;
    double historyKeyFrameSearchTimeDiff;
    double historyKeyFrameSearchRadius;
    int historyKeyFrameSearchNum;
    int currFrameNumForICP;
    std::string directoryPath;
};

inline double deg2rad(double deg){
    return deg * M_PI / 180.0;
}
inline double rad2deg(double rad){
    return rad * 180.0 / M_PI;
}
inline double fromMsgTime(builtin_interfaces::msg::Time t){
    return rclcpp::Time(t).seconds();
}
inline double getClock(){
    return rclcpp::Clock().now().seconds() * 1000;
}

class TicToc{
    public:
        TicToc(int mode = 1){ // mode == 0 seconds, mode == 1 millseconds
            timeMode_ = mode;
            startTime_ = rclcpp::Clock().now().seconds();
        }
        double toc(){
            endTime_ = rclcpp::Clock().now().seconds();
            if(timeMode_ == 0){
                return (endTime_ - startTime_);
            }else if(timeMode_ == 1){
                return (endTime_ - startTime_) * 1000;
            }else{
                return (endTime_ - startTime_);
            }
        }
    private:
        double startTime_;
        double endTime_;
        int timeMode_;
};

};