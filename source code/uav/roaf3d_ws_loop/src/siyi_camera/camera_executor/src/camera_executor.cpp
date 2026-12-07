#include "rclcpp/rclcpp.hpp"
#include "camera_interfaces/msg/mission_command.hpp"
#include "camera_interfaces/msg/steering_command.hpp"
#include "camera_interfaces/srv/gimbal_control.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

class CameraExecutor : public rclcpp::Node {
public:
    struct DeviceConfig {
        int id = -1;
        std::string name;
        std::string model;
        bool enabled = true;

        bool thermal = false;
        bool visible_camera = true;
        bool digital_zoom = true;
        bool optical_zoom = false;
        bool temperature_measurement = false;
        bool video_split = false;
    };

    CameraExecutor() : Node("camera_executor") {
        this->declare_parameter(
            "devices_config_file",
            "/home/khadas/roaf3d_ws_loop/src/siyi_camera/camera_driver/config/devices.yaml");

        this->declare_parameter("selected_devices", "all");
        this->declare_parameter("service_wait_timeout_sec", 3);

        // 如果只选中了一个设备，而 MissionCommand 仍然发 device_id=0，
        // 可自动 remap 到唯一选中的设备。
        this->declare_parameter("remap_to_single_selected_device", true);
        this->declare_parameter("default_device_id", -1);

        // 云台速度控制保持输出。
        this->declare_parameter("steering_publish_rate_hz", 20.0);
        this->declare_parameter("steering_timeout_ms", 300);

        const std::string config_file =
            this->get_parameter("devices_config_file").as_string();

        selected_devices_ =
            this->get_parameter("selected_devices").as_string();

        service_wait_timeout_sec_ =
            static_cast<int>(this->get_parameter("service_wait_timeout_sec").as_int());

        remap_to_single_selected_device_ =
            this->get_parameter("remap_to_single_selected_device").as_bool();

        default_device_id_ =
            static_cast<int>(this->get_parameter("default_device_id").as_int());

        steering_publish_rate_hz_ =
            this->get_parameter("steering_publish_rate_hz").as_double();

        steering_timeout_ms_ =
            static_cast<int>(this->get_parameter("steering_timeout_ms").as_int());

        if (config_file.empty()) {
            RCLCPP_ERROR(get_logger(), "devices_config_file not provided");
            rclcpp::shutdown();
            return;
        }

        if (!load_devices_config(config_file)) {
            rclcpp::shutdown();
            return;
        }

        setup_device_io();

        mission_sub_ =
            this->create_subscription<camera_interfaces::msg::MissionCommand>(
                "/mission/command",
                10,
                std::bind(&CameraExecutor::mission_callback,
                          this,
                          std::placeholders::_1));

        const int period_ms = static_cast<int>(
            1000.0 / std::max(1.0, steering_publish_rate_hz_));

        steering_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(period_ms),
            std::bind(&CameraExecutor::publish_steering_timer, this));

        RCLCPP_INFO(get_logger(),
                    "CameraExecutor started: configured_devices=%zu, steering_publishers=%zu, control_clients=%zu, selected_devices=%s, steering_rate=%.1fHz, timeout=%dms",
                    devices_.size(),
                    steering_pubs_.size(),
                    gimbal_clients_.size(),
                    selected_devices_.c_str(),
                    steering_publish_rate_hz_,
                    steering_timeout_ms_);
    }

private:
    std::map<int, DeviceConfig> devices_;
    std::map<int, rclcpp::Publisher<camera_interfaces::msg::SteeringCommand>::SharedPtr> steering_pubs_;
    std::map<int, rclcpp::Client<camera_interfaces::srv::GimbalControl>::SharedPtr> gimbal_clients_;

    rclcpp::Subscription<camera_interfaces::msg::MissionCommand>::SharedPtr mission_sub_;
    rclcpp::TimerBase::SharedPtr steering_timer_;

    std::map<int, camera_interfaces::msg::SteeringCommand> latest_steering_cmds_;
    std::map<int, rclcpp::Time> latest_steering_times_;

    std::string selected_devices_{"all"};
    int service_wait_timeout_sec_{3};

    bool remap_to_single_selected_device_{true};
    int default_device_id_{-1};

    double steering_publish_rate_hz_{20.0};
    int steering_timeout_ms_{300};

private:
    static std::string trim(std::string s) {
        const auto begin = s.find_first_not_of(" \t\n\r");
        if (begin == std::string::npos) {
            return "";
        }

        const auto end = s.find_last_not_of(" \t\n\r");
        return s.substr(begin, end - begin + 1);
    }

    static std::string lower_copy(std::string s) {
        std::transform(
            s.begin(),
            s.end(),
            s.begin(),
            [](unsigned char c) {
                return static_cast<char>(std::tolower(c));
            });
        return s;
    }

    bool match_selected_devices(const DeviceConfig& dev) const {
        if (!dev.enabled) {
            return false;
        }

        const std::string selected = trim(selected_devices_);

        if (selected.empty() || selected == "all") {
            return true;
        }

        std::stringstream ss(selected);
        std::string token;

        while (std::getline(ss, token, ',')) {
            token = trim(token);

            if (token.empty()) {
                continue;
            }

            if (token == std::to_string(dev.id)) {
                return true;
            }

            if (token == dev.name) {
                return true;
            }

            if (token == "model:" + dev.model) {
                return true;
            }

            if (lower_copy(token) == "model:" + lower_copy(dev.model)) {
                return true;
            }
        }

        return false;
    }

    int resolve_device_id(int requested_device_id) {
        if (devices_.find(requested_device_id) != devices_.end()) {
            return requested_device_id;
        }

        if (default_device_id_ >= 0 &&
            devices_.find(default_device_id_) != devices_.end()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *this->get_clock(),
                1000,
                "Requested device %d is not selected, remap to default device %d",
                requested_device_id,
                default_device_id_);
            return default_device_id_;
        }

        if (remap_to_single_selected_device_ && devices_.size() == 1) {
            const int only_device_id = devices_.begin()->first;

            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *this->get_clock(),
                1000,
                "Requested device %d is not selected, remap to only selected device %d",
                requested_device_id,
                only_device_id);

            return only_device_id;
        }

        return requested_device_id;
    }

    bool load_devices_config(const std::string& config_file) {
        YAML::Node devices_config;

        try {
            devices_config = YAML::LoadFile(config_file);
        } catch (const YAML::Exception& e) {
            RCLCPP_ERROR(get_logger(),
                         "Failed to load devices config from %s: %s",
                         config_file.c_str(),
                         e.what());
            return false;
        }

        if (!devices_config["devices"]) {
            RCLCPP_ERROR(get_logger(),
                         "Invalid devices config: missing 'devices'");
            return false;
        }

        for (const auto& dev_node : devices_config["devices"]) {
            DeviceConfig dev;

            if (!dev_node["id"]) {
                RCLCPP_WARN(get_logger(), "Skip device without id");
                continue;
            }

            dev.id = dev_node["id"].as<int>();
            dev.name = dev_node["name"] ?
                dev_node["name"].as<std::string>() :
                ("device_" + std::to_string(dev.id));

            dev.model = dev_node["model"] ?
                dev_node["model"].as<std::string>() :
                "unknown";

            dev.enabled = dev_node["enabled"] ?
                dev_node["enabled"].as<bool>() :
                true;

            if (dev_node["capabilities"]) {
                const auto cap = dev_node["capabilities"];

                dev.thermal = cap["thermal"] ?
                    cap["thermal"].as<bool>() :
                    false;

                dev.visible_camera = cap["visible_camera"] ?
                    cap["visible_camera"].as<bool>() :
                    true;

                dev.digital_zoom = cap["digital_zoom"] ?
                    cap["digital_zoom"].as<bool>() :
                    true;

                dev.optical_zoom = cap["optical_zoom"] ?
                    cap["optical_zoom"].as<bool>() :
                    false;

                dev.temperature_measurement = cap["temperature_measurement"] ?
                    cap["temperature_measurement"].as<bool>() :
                    false;

                dev.video_split = cap["video_split"] ?
                    cap["video_split"].as<bool>() :
                    false;
            } else {
                apply_default_capabilities_by_model(dev);
            }

            if (!match_selected_devices(dev)) {
                RCLCPP_INFO(get_logger(),
                            "Skip device id=%d name=%s model=%s enabled=%d by selected_devices=%s",
                            dev.id,
                            dev.name.c_str(),
                            dev.model.c_str(),
                            dev.enabled,
                            selected_devices_.c_str());
                continue;
            }

            devices_[dev.id] = dev;

            RCLCPP_INFO(get_logger(),
                        "Load executor device id=%d name=%s model=%s visible=%d zoom=%d thermal=%d video_split=%d",
                        dev.id,
                        dev.name.c_str(),
                        dev.model.c_str(),
                        dev.visible_camera,
                        dev.digital_zoom || dev.optical_zoom,
                        dev.thermal,
                        dev.video_split);
        }

        if (devices_.empty()) {
            RCLCPP_WARN(get_logger(),
                        "No devices selected. selected_devices=%s",
                        selected_devices_.c_str());
        }

        return true;
    }

    void apply_default_capabilities_by_model(DeviceConfig& dev) const {
        const std::string model = lower_copy(dev.model);

        dev.visible_camera = true;
        dev.digital_zoom = true;
        dev.optical_zoom = false;
        dev.thermal = false;
        dev.temperature_measurement = false;
        dev.video_split = false;

        if (model == "zt6") {
            dev.thermal = true;
            dev.temperature_measurement = true;
            dev.video_split = true;
            dev.digital_zoom = true;
            dev.optical_zoom = false;
        } else if (model == "zr30") {
            dev.optical_zoom = true;
        } else if (model == "zt30") {
            dev.thermal = true;
            dev.temperature_measurement = true;
            dev.video_split = true;
            dev.optical_zoom = true;
        }
    }

    void setup_device_io() {
        for (const auto& [id, dev] : devices_) {
            const std::string steering_topic =
                "/gimbal/steering/device_" + std::to_string(id);

            steering_pubs_[id] =
                this->create_publisher<camera_interfaces::msg::SteeringCommand>(
                    steering_topic,
                    10);

            // 初始化每个设备的默认零速命令。
            camera_interfaces::msg::SteeringCommand zero_cmd;
            zero_cmd.header.stamp = this->now();
            zero_cmd.mode = zero_cmd.MODE_SPEED;
            zero_cmd.yaw_speed = 0;
            zero_cmd.pitch_speed = 0;
            zero_cmd.yaw_angle = 0.0f;
            zero_cmd.pitch_angle = 0.0f;

            latest_steering_cmds_[id] = zero_cmd;
            latest_steering_times_[id] = this->now();

            const std::string service_name =
                "gimbal_control/device_" + std::to_string(id);

            auto client =
                this->create_client<camera_interfaces::srv::GimbalControl>(
                    service_name);

            if (!client->wait_for_service(
                    std::chrono::seconds(service_wait_timeout_sec_))) {
                RCLCPP_WARN(get_logger(),
                            "Service %s not available after %d sec, skip control client for device %d",
                            service_name.c_str(),
                            service_wait_timeout_sec_,
                            id);
            } else {
                gimbal_clients_[id] = client;
                RCLCPP_INFO(get_logger(),
                            "Connected to control service: %s",
                            service_name.c_str());
            }
        }
    }

private:
    void mission_callback(
        const camera_interfaces::msg::MissionCommand::SharedPtr msg) {
        handle_motion_command(msg);
        handle_control_command(msg);
    }

    void handle_motion_command(
        const camera_interfaces::msg::MissionCommand::SharedPtr& msg) {
        // 高频 steering topic 只允许速度控制。
        // 角度控制不允许进入 /gimbal/steering/device_x，避免触发 0x0E ACK/retry 阻塞。
        if (msg->motion_type == msg->MOTION_POSITION) {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *this->get_clock(),
                1000,
                "Reject MOTION_POSITION on high-frequency steering topic. "
                "Angle control should be implemented as a low-frequency service.");
            return;
        }

        if (msg->motion_type != msg->MOTION_SPEED) {
            return;
        }

        const int device_id = resolve_device_id(msg->device_id);

        auto pub_it = steering_pubs_.find(device_id);
        if (pub_it == steering_pubs_.end()) {
            RCLCPP_WARN_THROTTLE(get_logger(),
                                *this->get_clock(),
                                1000,
                                "No steering publisher for requested device %d, resolved device %d",
                                msg->device_id,
                                device_id);
            return;
        }

        camera_interfaces::msg::SteeringCommand steer_msg;
        steer_msg.header.stamp = this->now();
        steer_msg.mode = steer_msg.MODE_SPEED;
        steer_msg.yaw_speed =
            static_cast<int8_t>(std::clamp(msg->yaw, -100.0f, 100.0f));
        steer_msg.pitch_speed =
            static_cast<int8_t>(std::clamp(msg->pitch, -100.0f, 100.0f));
        steer_msg.yaw_angle = 0.0f;
        steer_msg.pitch_angle = 0.0f;

        latest_steering_cmds_[device_id] = steer_msg;
        latest_steering_times_[device_id] = this->now();

        // 立即发布一次，降低输入延迟。
        pub_it->second->publish(steer_msg);
    }

    camera_interfaces::msg::SteeringCommand make_zero_speed_cmd() {
        camera_interfaces::msg::SteeringCommand cmd;
        cmd.header.stamp = this->now();
        cmd.mode = cmd.MODE_SPEED;
        cmd.yaw_speed = 0;
        cmd.pitch_speed = 0;
        cmd.yaw_angle = 0.0f;
        cmd.pitch_angle = 0.0f;
        return cmd;
    }

    void publish_steering_timer() {
    const auto now = this->now();

    for (const auto& [device_id, pub] : steering_pubs_) {
        camera_interfaces::msg::SteeringCommand cmd = make_zero_speed_cmd();
        cmd.header.stamp = now;

        auto cmd_it = latest_steering_cmds_.find(device_id);
        auto time_it = latest_steering_times_.find(device_id);

        if (cmd_it != latest_steering_cmds_.end() &&
            time_it != latest_steering_times_.end()) {
            const double age_ms =
                (now - time_it->second).seconds() * 1000.0;

            const bool fresh =
                age_ms <= static_cast<double>(steering_timeout_ms_);

            const bool is_speed =
                cmd_it->second.mode == cmd.MODE_SPEED;

            if (fresh && is_speed) {
                cmd = cmd_it->second;
                cmd.header.stamp = now;
            }
        }

        // 强制保证高频 topic 只发布 MODE_SPEED。
        if (cmd.mode != cmd.MODE_SPEED) {
            cmd = make_zero_speed_cmd();
            cmd.header.stamp = now;
        }

        pub->publish(cmd);
    }
}

    void handle_control_command(
        const camera_interfaces::msg::MissionCommand::SharedPtr& msg) {
        if (msg->control_cmd == msg->CMD_NONE) {
            return;
        }

        const int device_id = resolve_device_id(msg->device_id);

        auto dev_it = devices_.find(device_id);
        if (dev_it == devices_.end()) {
            RCLCPP_WARN(get_logger(),
                        "Device %d not configured or not selected, requested device=%d",
                        device_id,
                        msg->device_id);
            return;
        }

        std::string reason;
        if (!can_execute_control(dev_it->second, msg->control_cmd, reason)) {
            RCLCPP_WARN(get_logger(),
                        "Reject control command for device %d: %s",
                        device_id,
                        reason.c_str());
            return;
        }

        auto client_it = gimbal_clients_.find(device_id);
        if (client_it == gimbal_clients_.end()) {
            RCLCPP_WARN(get_logger(),
                        "No gimbal control client for device %d",
                        device_id);
            return;
        }

        auto req =
            std::make_shared<camera_interfaces::srv::GimbalControl::Request>();

        if (!fill_gimbal_request_from_mission(msg, *req, reason)) {
            RCLCPP_WARN(get_logger(),
                        "Failed to convert mission command for device %d: %s",
                        device_id,
                        reason.c_str());
            return;
        }

        client_it->second->async_send_request(
            req,
            [this, device_id](
                rclcpp::Client<camera_interfaces::srv::GimbalControl>::SharedFuture future) {
                auto res = future.get();

                if (!res->success) {
                    RCLCPP_WARN(get_logger(),
                                "Control command failed for device %d: %s",
                                device_id,
                                res->message.c_str());
                } else {
                    RCLCPP_INFO(get_logger(),
                                "Control command succeeded for device %d, yaw=%.2f pitch=%.2f roll=%.2f",
                                device_id,
                                res->current_yaw,
                                res->current_pitch,
                                res->current_roll);
                }
            });
    }

    bool can_execute_control(const DeviceConfig& dev,
                             uint8_t control_cmd,
                             std::string& reason) const {
        switch (control_cmd) {
            case camera_interfaces::msg::MissionCommand::CMD_TAKE_PHOTO:
            case camera_interfaces::msg::MissionCommand::CMD_START_RECORD:
            case camera_interfaces::msg::MissionCommand::CMD_STOP_RECORD:
                if (!dev.visible_camera) {
                    reason = "device does not support visible camera";
                    return false;
                }
                return true;

            case camera_interfaces::msg::MissionCommand::CMD_ZOOM_IN:
            case camera_interfaces::msg::MissionCommand::CMD_ZOOM_OUT:
                if (!dev.digital_zoom && !dev.optical_zoom) {
                    reason = "device does not support zoom";
                    return false;
                }
                return true;

            default:
                reason = "unknown or unsupported control command";
                return false;
        }
    }

    bool fill_gimbal_request_from_mission(
        const camera_interfaces::msg::MissionCommand::SharedPtr& msg,
        camera_interfaces::srv::GimbalControl::Request& req,
        std::string& error_msg) const {
        if (msg->control_cmd == msg->CMD_TAKE_PHOTO) {
            req.cmd_type =
                camera_interfaces::srv::GimbalControl::Request::CMD_PHOTO;
            return true;
        }

        if (msg->control_cmd == msg->CMD_START_RECORD) {
            req.cmd_type =
                camera_interfaces::srv::GimbalControl::Request::CMD_RECORD_START;
            return true;
        }

        if (msg->control_cmd == msg->CMD_STOP_RECORD) {
            req.cmd_type =
                camera_interfaces::srv::GimbalControl::Request::CMD_RECORD_STOP;
            return true;
        }

        if (msg->control_cmd == msg->CMD_ZOOM_IN) {
            req.cmd_type =
                camera_interfaces::srv::GimbalControl::Request::CMD_ZOOM_IN;
            req.zoom_factor = msg->control_param == 0.0f ? 1.0f : msg->control_param;
            return true;
        }

        if (msg->control_cmd == msg->CMD_ZOOM_OUT) {
            req.cmd_type =
                camera_interfaces::srv::GimbalControl::Request::CMD_ZOOM_OUT;
            req.zoom_factor = msg->control_param == 0.0f ? 1.0f : msg->control_param;
            return true;
        }

        error_msg = "unsupported mission control command";
        return false;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CameraExecutor>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}