#include "camera_driver/gimbal_udp_driver.hpp"
#include "camera_driver/camera_command.hpp"
#include "camera_driver/siyi_sdk_defs.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cctype>
#include <cstring>
#include <thread>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

// ============================
// Constructor / Destructor
// ============================

GimbalUdpDriver::GimbalUdpDriver() = default;

GimbalUdpDriver::~GimbalUdpDriver() {
    if (sockfd_ >= 0) {
        close(sockfd_);
        sockfd_ = -1;
    }
}

// ============================
// Init / Config / Socket
// ============================

bool GimbalUdpDriver::init(const std::string& config_file) {
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"),
                "=== Initializing GimbalUdpDriver ===");

    std::string error_msg;

    if (!load_config(config_file, error_msg)) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"),
                     "Failed to load config: %s", error_msg.c_str());
        return false;
    }

    if (!setup_udp_socket(error_msg)) {
        RCLCPP_ERROR(rclcpp::get_logger("gimbal_udp_driver"),
                     "Failed to setup UDP socket: %s", error_msg.c_str());
        return false;
    }

    if (!detect_model(error_msg)) {
        RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
                    "Model detection failed, fallback to config model='%s': %s",
                    configured_model_.c_str(),
                    error_msg.c_str());

        model_ = model_from_string(configured_model_);
        apply_model_capabilities();
    }

    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"),
                "Driver initialized: ip=%s port=%d configured_model=%s detected_model=%s thermal=%d video_split=%d optical_zoom=%d",
                ip_.c_str(),
                port_,
                configured_model_.c_str(),
                model_to_string(model_),
                capabilities_.thermal,
                capabilities_.video_split,
                capabilities_.optical_zoom);

    return true;
}

bool GimbalUdpDriver::load_config(const std::string& config_file,
                                  std::string& error_msg) {
    if (config_file.empty()) {
        error_msg = "config_file is empty";
        return false;
    }

    try {
        YAML::Node config = YAML::LoadFile(config_file);

        if (!config["ip"]) {
            error_msg = "missing 'ip' in config";
            return false;
        }

        if (!config["port"]) {
            error_msg = "missing 'port' in config";
            return false;
        }

        ip_ = config["ip"].as<std::string>();
        port_ = config["port"].as<int>();

        recv_timeout_ms_ = config["recv_timeout_ms"] ?
            config["recv_timeout_ms"].as<int>() : 2000;

        retry_max_ = config["retry_max"] ?
            config["retry_max"].as<int>() : 3;

        configured_model_ = config["model"] ?
            config["model"].as<std::string>() : "unknown";

        model_ = model_from_string(configured_model_);
        apply_model_capabilities();


        SiyiMediaClient::Config media_cfg;
        if (config["photo_save"]) {
            const auto ps = config["photo_save"];

            media_cfg.enable =
                ps["enable"] ? ps["enable"].as<bool>() : false;

            media_cfg.base_url =
                ps["base_url"] ? ps["base_url"].as<std::string>() :
                ("http://" + ip_ + ":82/cgi-bin/media.cgi");

            media_cfg.save_dir =
                ps["save_dir"] ? ps["save_dir"].as<std::string>() :
                "/home/khadas/siyi_photos";

            media_cfg.wait_after_photo_ms =
                ps["wait_after_photo_ms"] ? ps["wait_after_photo_ms"].as<int>() : 800;

            media_cfg.poll_timeout_ms =
                ps["poll_timeout_ms"] ? ps["poll_timeout_ms"].as<int>() : 5000;

            media_cfg.poll_interval_ms =
                ps["poll_interval_ms"] ? ps["poll_interval_ms"].as<int>() : 300;

            media_cfg.http_timeout_sec =
                ps["http_timeout_sec"] ? ps["http_timeout_sec"].as<int>() : 10;
        } else {
            media_cfg.enable = false;
            media_cfg.base_url = "http://" + ip_ + ":82/cgi-bin/media.cgi";
            media_cfg.save_dir = "/home/khadas/siyi_photos";
        }

        media_client_.configure(media_cfg);

        return true;
    } catch (const YAML::Exception& e) {
        error_msg = e.what();
        return false;
    }
}

bool GimbalUdpDriver::setup_udp_socket(std::string& error_msg) {
    if (sockfd_ >= 0) {
        close(sockfd_);
        sockfd_ = -1;
    }

    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) {
        error_msg = std::string("socket failed: ") + std::strerror(errno);
        return false;
    }

    struct timeval tv;
    tv.tv_sec = recv_timeout_ms_ / 1000;
    tv.tv_usec = (recv_timeout_ms_ % 1000) * 1000;

    if (setsockopt(sockfd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
        error_msg = std::string("setsockopt SO_RCVTIMEO failed: ") + std::strerror(errno);
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }

    sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = INADDR_ANY;
    local_addr.sin_port = 0;

    if (bind(sockfd_, reinterpret_cast<sockaddr*>(&local_addr), sizeof(local_addr)) < 0) {
        error_msg = std::string("bind failed: ") + std::strerror(errno);
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }

    server_addr_ = {};
    server_addr_.sin_family = AF_INET;
    server_addr_.sin_port = htons(port_);

    if (inet_pton(AF_INET, ip_.c_str(), &server_addr_.sin_addr) <= 0) {
        error_msg = "invalid IP address: " + ip_;
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }

    return true;
}

// ============================
// Protocol Layer
// ============================

GimbalStatus GimbalUdpDriver::send_packet(uint8_t cmd_id,
                                          const std::vector<uint8_t>& data,
                                          GimbalResponse& response,
                                          bool need_ack,
                                          std::string& error_msg) {
    std::lock_guard<std::mutex> lock(io_mutex_);

    response = GimbalResponse{};
    error_msg.clear();

    if (sockfd_ < 0) {
        error_msg = "socket is not initialized";
        return GIMBAL_SEND_ERROR;
    }

    const uint16_t seq = ++seq_;
    const uint8_t* payload_ptr = data.empty() ? nullptr : data.data();

    auto packet = build_packet(cmd_id,
                               payload_ptr,
                               static_cast<uint16_t>(data.size()),
                               seq,
                               need_ack);

    ssize_t sent = sendto(sockfd_,
                          packet.data(),
                          packet.size(),
                          0,
                          reinterpret_cast<sockaddr*>(&server_addr_),
                          sizeof(server_addr_));

    if (sent < 0) {
        error_msg = std::string("sendto failed: ") + std::strerror(errno);
        return GIMBAL_SEND_ERROR;
    }

    if (static_cast<size_t>(sent) != packet.size()) {
        error_msg = "sendto sent incomplete packet";
        return GIMBAL_SEND_ERROR;
    }

    if (!need_ack) {
        return GIMBAL_OK;
    }

    return recv_matching_ack(cmd_id, seq, response, error_msg);
}

GimbalStatus GimbalUdpDriver::recv_matching_ack(uint8_t expected_cmd_id,
                                                uint16_t expected_seq,
                                                GimbalResponse& response,
                                                std::string& error_msg) {
    constexpr int max_discard_packets = 10;

    for (int i = 0; i < max_discard_packets; ++i) {
        uint8_t recv_buf[BUFFER_SIZE];

        sockaddr_in recv_addr{};
        socklen_t addr_len = sizeof(recv_addr);

        ssize_t recv_len = recvfrom(sockfd_,
                                    recv_buf,
                                    sizeof(recv_buf),
                                    0,
                                    reinterpret_cast<sockaddr*>(&recv_addr),
                                    &addr_len);

        if (recv_len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                error_msg = "recvfrom timeout while waiting ACK";
                return GIMBAL_TIMEOUT;
            }

            error_msg = std::string("recvfrom failed: ") + std::strerror(errno);
            return GIMBAL_RECV_ERROR;
        }

        GimbalResponse candidate;
        std::string parse_error;

        if (!parse_packet(recv_buf,
                          static_cast<size_t>(recv_len),
                          candidate,
                          parse_error)) {
            RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
                        "Discard invalid packet: %s",
                        parse_error.c_str());
            continue;
        }

        if (!packet_is_ack(candidate.ctrl)) {
            RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
                        "Discard non-ACK packet: cmd=0x%02X seq=%u ctrl=0x%02X",
                        candidate.cmd_id,
                        candidate.seq,
                        candidate.ctrl);
            continue;
        }

        // if (candidate.cmd_id != expected_cmd_id) {
        //     RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
        //                 "Discard ACK with mismatched cmd: expected=0x%02X got=0x%02X seq=%u",
        //                 expected_cmd_id,
        //                 candidate.cmd_id,
        //                 candidate.seq);
        //     continue;
        // }

        // if (candidate.seq != expected_seq) {
        //     RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
        //                 "Discard ACK with mismatched seq: expected=%u got=%u cmd=0x%02X",
        //                 expected_seq,
        //                 candidate.seq,
        //                 candidate.cmd_id);
        //     continue;
        // }

        response = std::move(candidate);
        return GIMBAL_OK;
    }

    error_msg = "No matching ACK received";
    return GIMBAL_ACK_MISMATCH;
}

bool GimbalUdpDriver::send_command_with_retry(uint8_t cmd_id,
                                              const std::vector<uint8_t>& data,
                                              std::string& error_msg,
                                              int max_retries,
                                              bool need_ack) {
    for (int i = 0; i < max_retries; ++i) {
        GimbalResponse response;

        GimbalStatus status = send_packet(cmd_id,
                                          data,
                                          response,
                                          need_ack,
                                          error_msg);

        if (status == GIMBAL_OK) {
            return true;
        }

        RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
                    "Command 0x%02X attempt %d/%d failed: status=%d, error=%s",
                    cmd_id,
                    i + 1,
                    max_retries,
                    static_cast<int>(status),
                    error_msg.c_str());

        if (i < max_retries - 1) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }

    return false;
}

// ============================
// Device Detection / Capabilities
// ============================

GimbalUdpDriver::GimbalModel
GimbalUdpDriver::model_from_string(const std::string& model_name) {
    std::string m = model_name;
    std::transform(m.begin(), m.end(), m.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (m == "a8mini" || m == "a8_mini" || m == "a8 mini") {
        return GimbalModel::A8Mini;
    }

    if (m == "zt6") {
        return GimbalModel::ZT6;
    }

    if (m == "zr30") {
        return GimbalModel::ZR30;
    }

    if (m == "zt30") {
        return GimbalModel::ZT30;
    }

    return GimbalModel::Unknown;
}

const char* GimbalUdpDriver::model_to_string(GimbalModel model) {
    switch (model) {
        case GimbalModel::A8Mini:
            return "a8mini";
        case GimbalModel::ZT6:
            return "zt6";
        case GimbalModel::ZR30:
            return "zr30";
        case GimbalModel::ZT30:
            return "zt30";
        default:
            return "unknown";
    }
}

void GimbalUdpDriver::apply_model_capabilities() {
    capabilities_ = GimbalCapabilities{};

    switch (model_) {
        case GimbalModel::A8Mini:
            capabilities_.thermal = false;
            capabilities_.visible_camera = true;
            capabilities_.digital_zoom = true;
            capabilities_.optical_zoom = false;
            capabilities_.ai_tracking = false;
            capabilities_.temperature_measurement = false;
            capabilities_.video_split = false;
            break;

        case GimbalModel::ZT6:
            capabilities_.thermal = true;
            capabilities_.visible_camera = true;
            capabilities_.digital_zoom = true;
            capabilities_.optical_zoom = false;
            capabilities_.ai_tracking = false;
            capabilities_.temperature_measurement = true;
            capabilities_.video_split = true;
            break;

        case GimbalModel::ZR30:
            capabilities_.thermal = false;
            capabilities_.visible_camera = true;
            capabilities_.digital_zoom = true;
            capabilities_.optical_zoom = true;
            capabilities_.ai_tracking = false;
            capabilities_.temperature_measurement = false;
            capabilities_.video_split = false;
            break;

        case GimbalModel::ZT30:
            capabilities_.thermal = true;
            capabilities_.visible_camera = true;
            capabilities_.digital_zoom = true;
            capabilities_.optical_zoom = true;
            capabilities_.ai_tracking = true;
            capabilities_.temperature_measurement = true;
            capabilities_.video_split = true;
            break;

        default:
            capabilities_.thermal = false;
            capabilities_.visible_camera = true;
            capabilities_.digital_zoom = true;
            capabilities_.optical_zoom = false;
            capabilities_.ai_tracking = false;
            capabilities_.temperature_measurement = false;
            capabilities_.video_split = false;
            break;
    }
}
bool GimbalUdpDriver::require_visible_camera(std::string& error_msg) const {
    if (!capabilities_.visible_camera) {
        error_msg = "device does not support visible camera";
        return false;
    }

    return true;
}

bool GimbalUdpDriver::require_zoom(std::string& error_msg) const {
    if (!capabilities_.digital_zoom && !capabilities_.optical_zoom) {
        error_msg = "device does not support zoom";
        return false;
    }

    return true;
}

bool GimbalUdpDriver::require_temperature_measurement(std::string& error_msg) const {
    if (!capabilities_.temperature_measurement) {
        error_msg = "device does not support temperature measurement";
        return false;
    }

    return true;
}

bool GimbalUdpDriver::require_thermal(std::string& error_msg) const {
    if (!capabilities_.thermal) {
        error_msg = "device does not support thermal function";
        return false;
    }

    return true;
}

bool GimbalUdpDriver::require_video_split(std::string& error_msg) const {
    if (!capabilities_.video_split) {
        error_msg = "device does not support video split function";
        return false;
    }

    return true;
}

bool GimbalUdpDriver::detect_model(std::string& error_msg) {
    std::vector<uint8_t> data;
    GimbalResponse response;

    GimbalStatus status = send_packet(siyi::u8(siyi::CmdId::RequestHardwareId),
                                      data,
                                      response,
                                      true,
                                      error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "Failed to request hardware ID: " + error_msg;
        return false;
    }

    if (response.data.empty()) {
        error_msg = "Empty hardware ID response";
        return false;
    }

    std::ostringstream oss;
    oss << "Hardware ID raw response:";
    for (uint8_t b : response.data) {
        oss << " 0x" << std::hex << std::uppercase << static_cast<int>(b);
    }
    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"),
                "%s", oss.str().c_str());
                
    const uint8_t product_code = response.data[0];

    switch (product_code) {
        case static_cast<uint8_t>(siyi::ProductCode::A8Mini):
            model_ = GimbalModel::A8Mini;
            break;

        case static_cast<uint8_t>(siyi::ProductCode::ZT6):
            model_ = GimbalModel::ZT6;
            break;

        case static_cast<uint8_t>(siyi::ProductCode::ZR30):
            model_ = GimbalModel::ZR30;
            break;

        case static_cast<uint8_t>(siyi::ProductCode::ZT30):
            model_ = GimbalModel::ZT30;
            break;

        default:
            model_ = model_from_string(configured_model_);
            apply_model_capabilities();
            error_msg = "Unknown product code: " + std::to_string(product_code);
            return false;
    }

    apply_model_capabilities();

    RCLCPP_INFO(rclcpp::get_logger("gimbal_udp_driver"),
                "Detected gimbal model: product_code=0x%02X model=%s",
                product_code,
                model_to_string(model_));

    return true;
}



// ============================
// CameraDriverBase Interface / Common Gimbal Commands
// ============================

bool GimbalUdpDriver::steer(
    const camera_interfaces::msg::SteeringCommand::SharedPtr cmd,
    std::string& error_msg) {
    if (cmd->mode == cmd->MODE_SPEED) {
        return set_gimbal_speed(cmd->yaw_speed,
                                cmd->pitch_speed,
                                error_msg);
    }

    if (cmd->mode == cmd->MODE_ANGLE) {
        return set_gimbal_angle(cmd->yaw_angle,
                                cmd->pitch_angle,
                                error_msg);
    }

    error_msg = "unknown steering mode: " + std::to_string(cmd->mode);
    return false;
}

bool GimbalUdpDriver::set_gimbal_speed(int8_t yaw,
                                       int8_t pitch,
                                       std::string& error_msg) {
    std::vector<uint8_t> data;
    data.push_back(static_cast<uint8_t>(yaw));
    data.push_back(static_cast<uint8_t>(pitch));

    GimbalResponse response;
    GimbalStatus status = send_packet(siyi::u8(siyi::CmdId::GimbalRotate),
                                      data,
                                      response,
                                      false,
                                      error_msg);

    return status == GIMBAL_OK;
}

bool GimbalUdpDriver::set_gimbal_angle(float yaw_deg,
                                       float pitch_deg,
                                       std::string& error_msg) {
    const int16_t yaw_raw = static_cast<int16_t>(yaw_deg * 10.0f);
    const int16_t pitch_raw = static_cast<int16_t>(pitch_deg * 10.0f);

    auto yaw_bytes = value_to_bytes<int16_t>(yaw_raw);
    auto pitch_bytes = value_to_bytes<int16_t>(pitch_raw);

    std::vector<uint8_t> data;
    data.insert(data.end(), yaw_bytes.begin(), yaw_bytes.end());
    data.insert(data.end(), pitch_bytes.begin(), pitch_bytes.end());

    return send_command_with_retry(siyi::u8(siyi::CmdId::SetAttitude),
                                   data,
                                   error_msg,
                                   retry_max_,
                                   true);
}

bool GimbalUdpDriver::get_current_angles(float& yaw,
                                         float& pitch,
                                         float& roll,
                                         std::string& error_msg) {
    std::vector<uint8_t> data;
    GimbalResponse response;

    GimbalStatus status = send_packet(siyi::u8(siyi::CmdId::RequestAttitude),
                                      data,
                                      response,
                                      true,
                                      error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "Failed to get angles: " + error_msg;
        return false;
    }

    if (response.data.size() < 12) {
        error_msg = "Invalid response size for angles: " +
                    std::to_string(response.data.size());
        return false;
    }

    const int16_t yaw_raw = bytes_to_value<int16_t>({response.data[0], response.data[1]});
    const int16_t pitch_raw = bytes_to_value<int16_t>({response.data[2], response.data[3]});
    const int16_t roll_raw = bytes_to_value<int16_t>({response.data[4], response.data[5]});

    yaw = yaw_raw / 10.0f;
    pitch = pitch_raw / 10.0f;
    roll = roll_raw / 10.0f;

    return true;
}

bool GimbalUdpDriver::return_to_center(uint8_t center_pos,
                                       std::string& error_msg) {
    if (center_pos < 1 || center_pos > 4) {
        error_msg = "Invalid center_pos, expected 1~4";
        return false;
    }

    std::vector<uint8_t> data = {center_pos};
    GimbalResponse response;

    GimbalStatus status = send_packet(siyi::u8(siyi::CmdId::GimbalCenter),
                                      data,
                                      response,
                                      true,
                                      error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "Failed to return to center: " + error_msg;
        return false;
    }

    if (response.data.empty()) {
        error_msg = "Return to center ACK has empty data";
        return false;
    }

    if (response.data[0] != 1) {
        error_msg = "Return to center failed, ack sta=" +
                    std::to_string(response.data[0]);
        return false;
    }

    return true;
}

bool GimbalUdpDriver::set_follow_mode(std::string& error_msg) {
    if (!send_function_control(siyi::FunctionType::FollowMode, error_msg)) {
        error_msg = "failed to send follow mode command: " + error_msg;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    CameraSystemInfo info;
    if (!get_system_info(info, error_msg)) {
        error_msg = "failed to query system info after follow mode: " + error_msg;
        return false;
    }

    if (info.motion_mode != siyi::u8(siyi::MotionMode::Follow)) {
        error_msg = "follow mode not set, current mode=" +
                    std::to_string(info.motion_mode);
        return false;
    }

    return true;
}

bool GimbalUdpDriver::set_lock_mode(std::string& error_msg) {
    if (!send_function_control(siyi::FunctionType::LockMode, error_msg)) {
        error_msg = "failed to send lock mode command: " + error_msg;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    CameraSystemInfo info;
    if (!get_system_info(info, error_msg)) {
        error_msg = "failed to query system info after lock mode: " + error_msg;
        return false;
    }

    if (info.motion_mode != siyi::u8(siyi::MotionMode::Lock)) {
        error_msg = "lock mode not set, current mode=" + std::to_string(info.motion_mode);
        return false;
    }

    return true;
}

bool GimbalUdpDriver::set_fpv_mode(std::string& error_msg) {
    if (!send_function_control(siyi::FunctionType::FpvMode, error_msg)) {
        error_msg = "failed to send fpv mode command: " + error_msg;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    CameraSystemInfo info;
    if (!get_system_info(info, error_msg)) {
        error_msg = "failed to query system info after fpv mode: " + error_msg;
        return false;
    }

    if (info.motion_mode != siyi::u8(siyi::MotionMode::Fpv)) {
        error_msg = "fpv mode not set, current mode=" + std::to_string(info.motion_mode);
        return false;
    }

    return true;
}


// ============================
// Common Camera Commands
// ============================

bool GimbalUdpDriver::send_function_control(siyi::FunctionType func_type,
                                            std::string& error_msg) {
    std::vector<uint8_t> data = {
        siyi::u8(func_type)
    };

    GimbalResponse response;
    GimbalStatus status = send_packet(siyi::u8(siyi::CmdId::FunctionControl),
                                      data,
                                      response,
                                      false,
                                      error_msg);

    return status == GIMBAL_OK;
}

bool GimbalUdpDriver::get_system_info(CameraSystemInfo& info,
                                      std::string& error_msg) {
    std::vector<uint8_t> data;
    GimbalResponse response;

    GimbalStatus status = send_packet(
        siyi::u8(siyi::CmdId::RequestSystemInfo),
        data,
        response,
        true,
        error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "Failed to get system info: " + error_msg;
        return false;
    }

    if (response.data.size() < 8) {
        error_msg = "Invalid system info response size: " +
                    std::to_string(response.data.size());
        return false;
    }

    // 0x0A response:
    // data[1] = hdr_sta
    // data[3] = record_sta
    // data[4] = gimbal_motion_mode
    // data[5] = gimbal_mounting_dir
    // data[6] = video_hdmi_or_cvbs
    // data[7] = zoom_linkage
    info.hdr_status = response.data[1];
    info.record_status = response.data[3];
    info.motion_mode = response.data[4];
    info.mounting_direction = response.data[5];
    info.video_output_state = response.data[6];
    info.zoom_linkage = response.data[7] != 0;

    return true;
}

bool GimbalUdpDriver::photo(std::string& error_msg) {
    if (!require_visible_camera(error_msg)) {
        return false;
    }

    std::string before_url;

    if (media_client_.enabled()) {
        std::string before_error;
        if (!media_client_.get_latest_image_url(before_url, before_error)) {
            RCLCPP_WARN(rclcpp::get_logger("gimbal_udp_driver"),
                        "Failed to query latest image before photo: %s",
                        before_error.c_str());
            before_url.clear();
        }
    }

    std::vector<uint8_t> data = {
        siyi::u8(siyi::FunctionType::Photo)
    };

    GimbalResponse response;
    GimbalStatus status = send_packet(
        siyi::u8(siyi::CmdId::FunctionControl),
        data,
        response,
        true,
        error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "failed to take photo: " + error_msg;
        return false;
    }

    if (!media_client_.enabled()) {
        return true;
    }

    const auto& media_cfg = media_client_.config();

    std::this_thread::sleep_for(
        std::chrono::milliseconds(media_cfg.wait_after_photo_ms));

    std::string saved_path;
    if (!media_client_.save_latest_photo_after_capture(before_url,
                                                       saved_path,
                                                       error_msg)) {
        error_msg = "photo taken, but failed to save locally: " + error_msg;
        return false;
    }

    error_msg = "photo saved locally: " + saved_path;
    return true;
}

bool GimbalUdpDriver::record_start(std::string& error_msg) {
    if (!require_visible_camera(error_msg)) {
        return false;
    }

    const int status = get_record_status(error_msg);

    if (status < 0) {
        return false;
    }

    if (status == static_cast<int>(siyi::RecordStatus::Recording)) {
        error_msg = "Already recording";
        return true;
    }

    if (status == static_cast<int>(siyi::RecordStatus::NoTfCard)) {
        error_msg = "No TF card";
        return false;
    }

    if (!send_function_control(siyi::FunctionType::RecordToggle, error_msg)) {
        error_msg = "Failed to send record start command: " + error_msg;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const int new_status = get_record_status(error_msg);

    if (new_status == static_cast<int>(siyi::RecordStatus::Recording)) {
        return true;
    }

    error_msg = "Record start command sent, but record status is " +
                std::to_string(new_status);
    return false;
}

bool GimbalUdpDriver::record_stop(std::string& error_msg) {
    if (!require_visible_camera(error_msg)) {
        return false;
    }
    const int status = get_record_status(error_msg);

    if (status < 0) {
        return false;
    }

    if (status == static_cast<int>(siyi::RecordStatus::Stopped)) {
        error_msg = "Already stopped";
        return true;
    }

    if (status == static_cast<int>(siyi::RecordStatus::NoTfCard)) {
        error_msg = "No TF card";
        return false;
    }

    if (!send_function_control(siyi::FunctionType::RecordToggle, error_msg)) {
        error_msg = "Failed to send record stop command: " + error_msg;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    const int new_status = get_record_status(error_msg);

    if (new_status == static_cast<int>(siyi::RecordStatus::Stopped)) {
        return true;
    }

    error_msg = "Record stop command sent, but record status is " +
                std::to_string(new_status);
    return false;
}

int GimbalUdpDriver::get_record_status(std::string& error_msg) {
    CameraSystemInfo info;

    if (!get_system_info(info, error_msg)) {
        return -1;
    }

    return static_cast<int>(info.record_status);
}

bool GimbalUdpDriver::zoom(float factor, std::string& error_msg) {
    if (!require_zoom(error_msg)) {
        return false;
    }

    int8_t direction = 0;

    if (factor > 0.0f) {
        direction = 1;
    } else if (factor < 0.0f) {
        direction = -1;
    }

    std::vector<uint8_t> data = value_to_bytes<int8_t>(direction);

    return send_command_with_retry(siyi::u8(siyi::CmdId::ManualZoom),
                                   data,
                                   error_msg,
                                   retry_max_,
                                   true);
}

// ============================
// ZT6 Extension Layer
// ============================



bool GimbalUdpDriver::set_zoom_linkage(std::string& error_msg) {
    if (!require_video_split(error_msg)) {
        return false;
    }

    if (!send_function_control(siyi::FunctionType::ZoomLinkage, error_msg)) {
        error_msg = "failed to send zoom linkage command: " + error_msg;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    CameraSystemInfo info;
    if (!get_system_info(info, error_msg)) {
        error_msg = "failed to query system info after zoom linkage: " + error_msg;
        return false;
    }

    return true;
}

bool GimbalUdpDriver::set_thermal_palette(uint8_t palette,
                                          std::string& error_msg) {
    if (!require_thermal(error_msg)) {
        return false;
    }

    std::vector<uint8_t> data = {palette};

    return send_command_with_retry(
        siyi::u8(siyi::CmdId::SetThermalPalette),
        data,
        error_msg,
        retry_max_,
        true);
}

bool GimbalUdpDriver::set_video_mode(uint8_t mode,
                                     std::string& error_msg) {
    if (!require_video_split(error_msg)) {
        return false;
    }

    if (mode < 0 || mode > 8) {
        error_msg = "invalid video mode, expected 0~8";
        return false;
    }

    std::vector<uint8_t> data = {mode};

    GimbalResponse response;
    std::string send_error;

    // 0x11 先不强依赖 ACK，避免部分模式 ACK 行为不一致导致误判。
    GimbalStatus status = send_packet(
        siyi::u8(siyi::CmdId::SetVideoMode),
        data,
        response,
        false,
        send_error);

    if (status != GIMBAL_OK) {
        error_msg = "failed to send video mode command: " + send_error;
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    uint8_t current_mode = 0;
    if (!get_video_mode(current_mode, error_msg)) {
        error_msg = "video mode command sent, but failed to query current mode: " + error_msg;
        return false;
    }

    if (current_mode != mode) {
        error_msg = "video mode command sent, but current mode=" +
                    std::to_string(current_mode) +
                    ", expected=" +
                    std::to_string(mode);
        return false;
    }

    return true;
}

bool GimbalUdpDriver::get_video_mode(uint8_t& mode,
                                     std::string& error_msg) {
    std::vector<uint8_t> data;
    GimbalResponse response;

    GimbalStatus status = send_packet(
        siyi::u8(siyi::CmdId::RequestVideoMode),
        data,
        response,
        true,
        error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "failed to request video mode: " + error_msg;
        return false;
    }

    if (response.data.empty()) {
        error_msg = "empty video mode response";
        return false;
    }

    mode = response.data[0];
    return true;
}

bool GimbalUdpDriver::thermal_shutter_update(std::string& error_msg) {
    if (!require_thermal(error_msg)) {
        return false;
    }

    std::vector<uint8_t> data;

    return send_command_with_retry(
        siyi::u8(siyi::CmdId::ThermalShutterUpdate),
        data,
        error_msg,
        retry_max_,
        true);
}

bool GimbalUdpDriver::get_global_temperature(float& max_temp,
                                             float& min_temp,
                                             float& avg_temp,
                                             std::string& error_msg) {
    if (!require_temperature_measurement(error_msg)) {
        return false;
    }

    // 1 = 测量一次
    std::vector<uint8_t> data = {1};
    GimbalResponse response;

    GimbalStatus status = send_packet(
        siyi::u8(siyi::CmdId::ThermalGlobalTemp),
        data,
        response,
        true,
        error_msg);

    if (status != GIMBAL_OK) {
        error_msg = "failed to request global temperature: " + error_msg;
        return false;
    }

    if (response.data.size() < 12) {
        error_msg = "invalid global temperature response size: " +
                    std::to_string(response.data.size());
        return false;
    }

    const uint16_t temp_max_raw =
        bytes_to_value<uint16_t>({response.data[0], response.data[1]});
    const uint16_t temp_min_raw =
        bytes_to_value<uint16_t>({response.data[2], response.data[3]});

    max_temp = static_cast<float>(temp_max_raw) / 100.0f;
    min_temp = static_cast<float>(temp_min_raw) / 100.0f;
    avg_temp = 0.0f;  // 协议没有直接返回 avg，可先置 0 或计算近似值。

    return true;
}

// ============================
// Pluginlib Registration
// ============================

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(GimbalUdpDriver, camera_driver::CameraDriverBase)