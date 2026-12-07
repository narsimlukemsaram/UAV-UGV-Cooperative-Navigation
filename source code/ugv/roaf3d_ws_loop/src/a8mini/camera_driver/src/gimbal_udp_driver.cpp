#include "camera_driver/gimbal_udp_driver.hpp"
#include "camera_driver/camera_command.hpp"   // 包含原有的 send_gimbal_command, CRC 等
#include <chrono>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

GimbalUdpDriver::GimbalUdpDriver() = default;
GimbalUdpDriver::~GimbalUdpDriver() {
    if (sockfd_ >= 0) close(sockfd_);
}

bool GimbalUdpDriver::init(const std::string& config_file) {
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), 
                "=== Initializing GimbalUdpDriver ===");
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), 
                "Config file: %s", config_file.c_str());
    
    if (config_file.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), "Config file is empty");
        return false;
    }

    try {
        YAML::Node config = YAML::LoadFile(config_file);
        RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), "YAML loaded successfully");
        
        // 检查必需字段
        if (!config["ip"]) {
            RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), "Missing 'ip' in config");
            return false;
        }
        if (!config["port"]) {
            RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), "Missing 'port' in config");
            return false;
        }
        
        ip_ = config["ip"].as<std::string>();
        port_ = config["port"].as<int>();
        recv_timeout_ms_ = config["recv_timeout_ms"] ? config["recv_timeout_ms"].as<int>() : 2000;
        retry_max_ = config["retry_max"] ? config["retry_max"].as<int>() : 3;
        
        RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), 
                    "Config: IP=%s, Port=%d, Timeout=%d, Retries=%d", 
                    ip_.c_str(), port_, recv_timeout_ms_, retry_max_);
        
    } catch (const YAML::Exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), 
                    "YAML parse error: %s", e.what());
        return false;
    }

    // 创建 UDP socket
    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), 
                    "Failed to create socket: %s", strerror(errno));
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), "Socket created successfully (fd=%d)", sockfd_);

    // 设置接收超时
    struct timeval tv;
    tv.tv_sec = recv_timeout_ms_ / 1000;
    tv.tv_usec = (recv_timeout_ms_ % 1000) * 1000;
    if (setsockopt(sockfd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), 
                    "Failed to set socket timeout: %s", strerror(errno));
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), "Socket timeout set to %d ms", recv_timeout_ms_);

    // 绑定本地任意端口
    struct sockaddr_in local_addr = {0};
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = INADDR_ANY;
    local_addr.sin_port = 0;
    if (bind(sockfd_, (struct sockaddr*)&local_addr, sizeof(local_addr)) < 0) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), 
                    "Failed to bind socket: %s", strerror(errno));
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), "Socket bound to random local port");

    // 配置目标地址
    server_addr_.sin_family = AF_INET;
    server_addr_.sin_port = htons(port_);
    if (inet_pton(AF_INET, ip_.c_str(), &server_addr_.sin_addr) <= 0) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"), 
                    "Invalid IP address: %s", ip_.c_str());
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }
    
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), 
                "Target address configured: %s:%d", ip_.c_str(), port_);
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), 
                "=== Driver initialization successful ===");

    //对相机进行初始化配置            
    
    return true;
}

bool GimbalUdpDriver::send_command_with_retry(uint8_t cmd_id,
                                              const std::vector<uint8_t>& data,
                                              std::string& error_msg,
                                              int max_retries,
                                              bool need_ack) {
    for (int i = 0; i < max_retries; ++i) {
        GimbalResponse response;
        GimbalStatus status = send_gimbal_command(sockfd_, server_addr_, cmd_id,
                                                  data, response, need_ack);
        if (status == GIMBAL_OK) return true;
        error_msg = "Attempt " + std::to_string(i+1) + " failed: " + std::to_string(status);
        RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"), "%s", error_msg.c_str());
        if (i < max_retries - 1) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }
    return false;
}

bool GimbalUdpDriver::set_gimbal_speed(int8_t yaw, int8_t pitch, std::string& error_msg) {
    std::vector<uint8_t> yaw_speed_bytes = value_to_bytes<int8_t>(yaw);
    std::vector<uint8_t> pitch_speed_bytes = value_to_bytes<int8_t>(pitch);

    std::vector<uint8_t> data;
    data.insert(data.end(), yaw_speed_bytes.begin(), yaw_speed_bytes.end());
    data.insert(data.end(), pitch_speed_bytes.begin(), pitch_speed_bytes.end());

    GimbalResponse response;
    if(send_gimbal_command(sockfd_, server_addr_, 0x07, data, response, false) == GIMBAL_OK)
        return 1;
    else return 0;    
}

bool GimbalUdpDriver::set_gimbal_angle(float yaw_deg, float pitch_deg, std::string& error_msg) {
    // 将角度转换为协议需要的格式（int16_t，单位 0.1 度）
    int16_t yaw_raw = static_cast<int16_t>(yaw_deg * 100);
    int16_t pitch_raw = static_cast<int16_t>(pitch_deg * 100);
    auto yaw_bytes = value_to_bytes<int16_t>(yaw_raw);
    auto pitch_bytes = value_to_bytes<int16_t>(pitch_raw);
    std::vector<uint8_t> data;
    data.insert(data.end(), yaw_bytes.begin(), yaw_bytes.end());
    data.insert(data.end(), pitch_bytes.begin(), pitch_bytes.end());
    return send_command_with_retry(0x0E, data, error_msg,3, false);
}

bool GimbalUdpDriver::steer(const camera_interfaces::msg::SteeringCommand::SharedPtr cmd,
                            std::string& error_msg) {
    if (cmd->mode == cmd->MODE_SPEED) {
        return set_gimbal_speed(cmd->yaw_speed, cmd->pitch_speed, error_msg);
    } else {
        return set_gimbal_angle(cmd->yaw_angle, cmd->pitch_angle, error_msg);
    }
}

bool GimbalUdpDriver::photo(std::string& error_msg) {
    // 拍照命令：0x0C, func_type = 0
    std::vector<uint8_t> data = { 0x00 };  // func_type: 0 = 拍照
    return send_command_with_retry(0x0C, data, error_msg,3, true);
}

bool GimbalUdpDriver::record_start(std::string& error_msg) {
    int status = get_record_status(error_msg);
    if (status < 0) return false;
    if (status == 1) {
        error_msg = "Already recording";
        return true;
    }
    if (status == 2) {
        error_msg = "No TF card";
        return false;
    }
    std::vector<uint8_t> data = { 0x02 };
    return send_command_with_retry(0x0C, data, error_msg, retry_max_, true);
}

bool GimbalUdpDriver::record_stop(std::string& error_msg) {
    int status = get_record_status(error_msg);
    if (status < 0) return false;
    if (status == 0) {
        error_msg = "Already stopped";
        return true;
    }
    if (status == 2) {
        error_msg = "No TF card";
        return false;
    }
    std::vector<uint8_t> data = { 0x02 };
    return send_command_with_retry(0x0C, data, error_msg, retry_max_, true);
}
bool GimbalUdpDriver::zoom(float factor, std::string& error_msg) {
    // 变焦命令未实现
    error_msg = "Zoom command not implemented";
    return false;
}

bool GimbalUdpDriver::get_current_angles(float& yaw, float& pitch, float& roll,
                                         std::string& error_msg) {
    // 使用 0x0D 命令获取姿态数据
    std::vector<uint8_t> data;  // 无数据
    GimbalResponse response;
    GimbalStatus status = send_gimbal_command(sockfd_, server_addr_, 0x0D, data, response, true);
    if (status != GIMBAL_OK) {
        error_msg = "Failed to get angles: " + std::to_string(status);
        return false;
    }
    // 响应数据应为 12 字节（6 个 int16）
    if (response.data.size() < 12) {
        error_msg = "Invalid response size for angles";
        return false;
    }
    // 解析 int16 值，注意小端序
    int16_t yaw_raw = bytes_to_value<int16_t>({response.data[0], response.data[1]});
    int16_t pitch_raw = bytes_to_value<int16_t>({response.data[2], response.data[3]});
    int16_t roll_raw = bytes_to_value<int16_t>({response.data[4], response.data[5]});
    // 实际角度 = 原始值 / 10.0
    yaw = yaw_raw / 10.0f;
    pitch = pitch_raw / 10.0f;
    roll = roll_raw / 10.0f;
    return true;
}

//
int GimbalUdpDriver::get_record_status(std::string& error_msg) {
    std::vector<uint8_t> data;
    GimbalResponse response;
    GimbalStatus status = send_gimbal_command(sockfd_, server_addr_, 0x0A, data, response, true);
    if (status != GIMBAL_OK) {
        error_msg = "Failed to get config: " + std::to_string(status);
        return -1;
    }
    if (response.data.size() < 7) {
        error_msg = "Invalid response size: " + std::to_string(response.data.size());
        return -1;
    }
    uint8_t record_sta = response.data[3];  // 索引3对应 record_sta
    return record_sta;
}

/**
 * @brief 一键回中
   @param center_pos 回中位置：1-一键回中，2-居中朝下，3-居中，4-朝下
 */
bool GimbalUdpDriver::return_to_center(uint8_t center_pos, std::string& error_msg) {
    // 构造数据：center_pos 取值范围 1~4
    std::vector<uint8_t> data = { center_pos };
    GimbalResponse response;
    
    // 发送命令，需要 ACK 响应
    GimbalStatus status = send_gimbal_command(sockfd_, server_addr_, 0x08, data, response, true);
    if (status != GIMBAL_OK) {
        error_msg = "Failed to send return to center command: " + std::to_string(status);
        return false;
    }
    
    // 解析 ACK 响应
    if (response.data.empty()) {
        error_msg = "Empty ACK response";
        return false;
    }
    uint8_t ack_sta = response.data[0];
    if (ack_sta == 1) {
        RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), 
                    "Return to center succeeded (pos=%d)", center_pos);
        return true;
    } else {
        error_msg = "Return to center failed, ACK status: " + std::to_string(ack_sta);
        return false;
    }
}

bool GimbalUdpDriver::set_follow_mode(std::string& error_msg) {
    // 0x0C 命令，func_type = 4 表示跟随模式
    std::vector<uint8_t> data = { 0x04 };
    GimbalResponse response;
    
    // 发送命令，不需要 ACK（但后续会查询状态验证）
    GimbalStatus status = send_gimbal_command(sockfd_, server_addr_, 0x0C, data, response, false);
    if (status != GIMBAL_OK) {
        error_msg = "Failed to send follow mode command: " + std::to_string(status);
        return false;
    }
    
    // 等待云台处理
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    
    // 查询当前模式（通过 0x0A 命令获取状态）
    std::vector<uint8_t> query_data;
    GimbalResponse query_response;
    status = send_gimbal_command(sockfd_, server_addr_, 0x0A, query_data, query_response, true);
    if (status != GIMBAL_OK) {
        error_msg = "Failed to query gimbal status: " + std::to_string(status);
        return false;
    }
    if (query_response.data.size() < 7) {
        error_msg = "Invalid status response size: " + std::to_string(query_response.data.size());
        return false;
    }
    
    // 根据协议，索引4为 gimbal_motion_mode：0=锁定，1=跟随，2=FPV
    uint8_t motion_mode = query_response.data[4];
    if (motion_mode == 1) {
        RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"), "Follow mode set successfully");
        return true;
    } else {
        error_msg = "Follow mode not set, current mode: " + std::to_string(motion_mode);
        return false;
    }
}


// 插件注册
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(GimbalUdpDriver, camera_driver::CameraDriverBase)