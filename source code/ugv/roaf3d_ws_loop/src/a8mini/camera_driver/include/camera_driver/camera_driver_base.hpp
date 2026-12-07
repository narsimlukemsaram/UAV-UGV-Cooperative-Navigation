#ifndef CAMERA_DRIVER_BASE_HPP
#define CAMERA_DRIVER_BASE_HPP

#include <string>
#include <memory>
#include "camera_interfaces/msg/steering_command.hpp"

namespace camera_driver {

class CameraDriverBase {
public:
    virtual ~CameraDriverBase() = default;

    // 初始化，参数 config_file 为可选配置文件路径
    virtual bool init(const std::string& config_file = "") = 0;

    // 转向控制
    virtual bool steer(const camera_interfaces::msg::SteeringCommand::SharedPtr cmd,
                       std::string& error_msg) = 0;

    // 拍照
    virtual bool photo(std::string& error_msg) = 0;

    // 开始录像
    virtual bool record_start(std::string& error_msg) = 0;

    // 停止录像
    virtual bool record_stop(std::string& error_msg) = 0;

    // 变焦
    virtual bool zoom(float factor, std::string& error_msg) = 0;

    // 获取当前角度
    virtual bool get_current_angles(float& yaw, float& pitch, float& roll,
                                    std::string& error_msg) = 0;

    virtual bool return_to_center(uint8_t center_pos, std::string& error_msg) = 0;
    virtual bool set_follow_mode(std::string& error_msg) = 0;                                    
};

} // namespace camera_driver

#endif