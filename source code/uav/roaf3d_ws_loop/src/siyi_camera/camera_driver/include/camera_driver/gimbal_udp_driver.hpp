#ifndef GIMBAL_UDP_DRIVER_HPP
#define GIMBAL_UDP_DRIVER_HPP

#include "camera_driver/camera_driver_base.hpp"
#include "camera_driver/camera_command.hpp"
#include "camera_driver/siyi_sdk_defs.hpp"
#include "camera_driver/siyi_media_client.hpp"

#include <arpa/inet.h>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

class GimbalUdpDriver : public camera_driver::CameraDriverBase {
public:
    enum class GimbalModel {
        Unknown,
        A8Mini,
        ZT6,
        ZR30,
        ZT30
    };

    struct GimbalCapabilities {
        bool thermal = false;
        bool visible_camera = true;
        bool digital_zoom = true;
        bool optical_zoom = false;
        bool ai_tracking = false;
        bool temperature_measurement = false;
        bool video_split = false;
    };

    struct CameraSystemInfo {
    uint8_t hdr_status = 0;
    uint8_t record_status = 0;
    uint8_t motion_mode = 0;
    uint8_t mounting_direction = 0;
    uint8_t video_output_state = 0;
    bool zoom_linkage = false;
    };

    GimbalUdpDriver();
    ~GimbalUdpDriver() override;

    // ============================
    // CameraDriverBase interface
    // ============================
    bool init(const std::string& config_file) override;

    bool steer(const camera_interfaces::msg::SteeringCommand::SharedPtr cmd,
               std::string& error_msg) override;

    bool photo(std::string& error_msg) override;
    bool record_start(std::string& error_msg) override;
    bool record_stop(std::string& error_msg) override;
    bool zoom(float factor, std::string& error_msg) override;

    bool get_current_angles(float& yaw, float& pitch, float& roll,
                            std::string& error_msg) override;

    bool return_to_center(uint8_t center_pos, std::string& error_msg) override;
    bool set_follow_mode(std::string& error_msg) override;
    bool set_lock_mode(std::string& error_msg) override;
    bool set_fpv_mode(std::string& error_msg) override;

    // ============================
    // Device info / capabilities
    // ============================
    GimbalModel model() const { return model_; }
    const GimbalCapabilities& capabilities() const { return capabilities_; }
    const std::string& configured_model() const { return configured_model_; }

    bool supports_thermal() const { return capabilities_.thermal; }
    bool supports_temperature_measurement() const { return capabilities_.temperature_measurement; }
    bool supports_video_split() const { return capabilities_.video_split; }
    bool supports_optical_zoom() const { return capabilities_.optical_zoom; }

private:
    // ============================
    // Basic connection config
    // ============================
    std::string ip_;
    int port_{0};
    int recv_timeout_ms_{2000};
    int retry_max_{3};
    int sockfd_{-1};
    sockaddr_in server_addr_{};

    SiyiMediaClient media_client_;

    // ============================
    // Protocol state
    // ============================
    uint16_t seq_{0};
    std::mutex io_mutex_;

    // ============================
    // Device model / capabilities
    // ============================
    std::string configured_model_{"unknown"};
    GimbalModel model_{GimbalModel::Unknown};
    GimbalCapabilities capabilities_{};

private:
    // ============================
    // 1. Protocol Layer
    // ============================
    GimbalStatus send_packet(uint8_t cmd_id,
                             const std::vector<uint8_t>& data,
                             GimbalResponse& response,
                             bool need_ack,
                             std::string& error_msg);

    GimbalStatus recv_matching_ack(uint8_t expected_cmd_id,
                                   uint16_t expected_seq,
                                   GimbalResponse& response,
                                   std::string& error_msg);

    bool send_command_with_retry(uint8_t cmd_id,
                                 const std::vector<uint8_t>& data,
                                 std::string& error_msg,
                                 int max_retries = 3,
                                 bool need_ack = false);

private:
    // ============================
    // 2. Device Layer
    // ============================
    bool load_config(const std::string& config_file, std::string& error_msg);
    bool setup_udp_socket(std::string& error_msg);

    bool detect_model(std::string& error_msg);
    void apply_model_capabilities();

    static GimbalModel model_from_string(const std::string& model_name);
    static const char* model_to_string(GimbalModel model);

    bool require_thermal(std::string& error_msg) const;
    bool require_video_split(std::string& error_msg) const;
    bool require_visible_camera(std::string& error_msg) const;
    bool require_zoom(std::string& error_msg) const;
    bool require_temperature_measurement(std::string& error_msg) const; 

private:
    // ============================
    // 3. Common Command Layer
    // ============================
    bool set_gimbal_angle(float yaw_deg, float pitch_deg, std::string& error_msg);
    bool set_gimbal_speed(int8_t yaw, int8_t pitch, std::string& error_msg);

    int get_record_status(std::string& error_msg);

    bool send_function_control(siyi::FunctionType func_type,
                               std::string& error_msg);

    bool get_system_info(CameraSystemInfo& info, std::string& error_msg);

                          

private:
    // ============================
    // 4. ZT6 Extension Layer
    // ============================
    bool set_zoom_linkage(std::string& error_msg);
    bool set_thermal_palette(uint8_t palette,std::string& error_msg); 
    bool set_video_mode(uint8_t mode, std::string& error_msg);
    bool get_video_mode(uint8_t& mode, std::string& error_msg);
    bool thermal_shutter_update(std::string& error_msg);
    bool get_global_temperature(float& max_temp,
                                             float& min_temp,
                                             float& avg_temp,
                                             std::string& error_msg);
    };
#endif