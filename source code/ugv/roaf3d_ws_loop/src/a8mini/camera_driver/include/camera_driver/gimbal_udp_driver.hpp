#ifndef GIMBAL_UDP_DRIVER_HPP
#define GIMBAL_UDP_DRIVER_HPP

#include "camera_driver/camera_driver_base.hpp"
#include <arpa/inet.h>
#include <vector>

class GimbalUdpDriver : public camera_driver::CameraDriverBase {
public:
    GimbalUdpDriver();
    ~GimbalUdpDriver();


    bool init(const std::string& config_file) override;
    bool steer(const camera_interfaces::msg::SteeringCommand::SharedPtr cmd,
               std::string& error_msg) override;
    bool photo(std::string& error_msg) override;
    bool record_start(std::string& error_msg) override;
    bool record_stop(std::string& error_msg) override;
    bool zoom(float factor, std::string& error_msg) override;
    bool get_current_angles(float& yaw, float& pitch, float& roll,
                            std::string& error_msg) override;

private:
    std::string ip_;
    int port_;
    int recv_timeout_ms_;
    int retry_max_;
    int sockfd_{-1};
    sockaddr_in server_addr_{};

    bool send_command_with_retry(uint8_t cmd_id, const std::vector<uint8_t>& data,
                                 std::string& error_msg, int max_retries = 3,bool need_ack =false);
    bool set_gimbal_angle(float yaw_deg, float pitch_deg, std::string& error_msg);
    bool set_gimbal_speed(int8_t yaw, int8_t pitch, std::string& error_msg);
    int get_record_status(std::string& error_msg);
    bool return_to_center(uint8_t center_pos, std::string& error_msg);
    bool set_follow_mode(std::string& error_msg);    
};

#endif