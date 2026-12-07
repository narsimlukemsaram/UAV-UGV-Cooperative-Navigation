#ifndef CAMERA_DRIVER_BASE_HPP
#define CAMERA_DRIVER_BASE_HPP

#include <string>
#include <memory>
#include "camera_interfaces/msg/steering_command.hpp"
#include <mutex>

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
    virtual bool set_lock_mode(std::string& error_msg) = 0;
    virtual bool set_fpv_mode(std::string& error_msg) = 0;

    virtual bool set_zoom_linkage(std::string& error_msg) {
    error_msg = "set_zoom_linkage not supported";
    return false;
}

virtual bool set_thermal_palette(uint8_t palette, std::string& error_msg) {
    (void)palette;
    error_msg = "set_thermal_palette not supported";
    return false;
}

virtual bool set_video_mode(uint8_t mode, std::string& error_msg) {
    (void)mode;
    error_msg = "set_video_mode not supported";
    return false;
}

virtual bool thermal_shutter_update(std::string& error_msg) {
    error_msg = "thermal_shutter_update not supported";
    return false;
}

virtual bool get_global_temperature(float& max_temp,
                                    float& min_temp,
                                    float& avg_temp,
                                    std::string& error_msg) {
    (void)max_temp;
    (void)min_temp;
    (void)avg_temp;
    error_msg = "get_global_temperature not supported";
    return false;
}

virtual bool get_point_temperature(uint16_t x,
                                   uint16_t y,
                                   float& point_temp,
                                   std::string& error_msg) {
    (void)x;
    (void)y;
    (void)point_temp;
    error_msg = "get_point_temperature not supported";
    return false;
}

virtual bool get_area_temperature(uint16_t x,
                                  uint16_t y,
                                  uint16_t width,
                                  uint16_t height,
                                  float& max_temp,
                                  float& min_temp,
                                  float& avg_temp,
                                  std::string& error_msg) {
    (void)x;
    (void)y;
    (void)width;
    (void)height;
    (void)max_temp;
    (void)min_temp;
    (void)avg_temp;
    error_msg = "get_area_temperature not supported";
    return false;
}
};
} // namespace camera_driver

#endif