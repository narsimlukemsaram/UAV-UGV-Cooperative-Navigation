#include "rclcpp/rclcpp.hpp"

#include "camera_interfaces/msg/steering_command.hpp"
#include "camera_interfaces/srv/gimbal_control.hpp"
#include "camera_interfaces/srv/zt6_control.hpp"

#include "camera_driver/camera_driver_base.hpp"

#include <pluginlib/class_loader.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

class GimbalServiceNode : public rclcpp::Node {
public:
    struct DeviceConfig {
        int id = -1;
        std::string name;
        std::string model{"unknown"};
        bool enabled = true;

        std::string driver_type;
        std::string config_file;

        bool prepare_enable = false;
        bool prepare_follow_mode = false;
        int prepare_return_to_center = 0;
        bool prepare_auto_record = false;
    };

    GimbalServiceNode() : Node("gimbal_service") {
        loader_ =
            std::make_unique<pluginlib::ClassLoader<camera_driver::CameraDriverBase>>(
                "camera_driver",
                "camera_driver::CameraDriverBase");

        this->declare_parameter("devices_config_file", "");
        this->declare_parameter("selected_devices", "all");

        const std::string config_file =
            this->get_parameter("devices_config_file").as_string();

        selected_devices_ =
            this->get_parameter("selected_devices").as_string();

        RCLCPP_INFO(this->get_logger(),
                    "Config file parameter: '%s'",
                    config_file.c_str());

        RCLCPP_INFO(this->get_logger(),
                    "Selected devices parameter: '%s'",
                    selected_devices_.c_str());

        if (config_file.empty()) {
            RCLCPP_ERROR(this->get_logger(),
                         "devices_config_file not provided");
            rclcpp::shutdown();
            return;
        }

        const std::filesystem::path devices_config_path =
            std::filesystem::absolute(config_file).lexically_normal();

        std::ifstream file_check(devices_config_path);
        if (!file_check.good()) {
            RCLCPP_ERROR(this->get_logger(),
                         "Config file does not exist or cannot be read: %s",
                         devices_config_path.string().c_str());

            RCLCPP_INFO(this->get_logger(),
                        "Current working directory: %s",
                        std::filesystem::current_path().string().c_str());

            rclcpp::shutdown();
            return;
        }

        devices_config_dir_ = devices_config_path.parent_path();

        RCLCPP_INFO(this->get_logger(),
                    "Devices config directory: %s",
                    devices_config_dir_.string().c_str());

        YAML::Node devices_config;
        try {
            devices_config = YAML::LoadFile(devices_config_path.string());

            RCLCPP_INFO(this->get_logger(),
                        "Successfully loaded config from: %s",
                        devices_config_path.string().c_str());
        } catch (const YAML::Exception& e) {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to load devices config from %s: %s",
                         devices_config_path.string().c_str(),
                         e.what());
            rclcpp::shutdown();
            return;
        }

        if (!devices_config["devices"] ||
            !devices_config["devices"].IsSequence()) {
            RCLCPP_ERROR(this->get_logger(),
                         "Invalid devices config: missing sequence field 'devices'");
            rclcpp::shutdown();
            return;
        }

        for (const auto& dev_node : devices_config["devices"]) {
            DeviceConfig dev;

            if (!parse_device_config(dev_node, dev)) {
                continue;
            }

            if (!match_selected_devices(dev)) {
                RCLCPP_INFO(this->get_logger(),
                            "Skip device id=%d name=%s model=%s enabled=%d by selected_devices=%s",
                            dev.id,
                            dev.name.c_str(),
                            dev.model.c_str(),
                            dev.enabled,
                            selected_devices_.c_str());
                continue;
            }

            std::shared_ptr<camera_driver::CameraDriverBase> driver;

            try {
                driver = loader_->createSharedInstance(dev.driver_type);
            } catch (const pluginlib::PluginlibException& ex) {
                RCLCPP_ERROR(this->get_logger(),
                             "Failed to create driver for device %d (%s): %s",
                             dev.id,
                             dev.name.c_str(),
                             ex.what());
                continue;
            }

            if (!driver->init(dev.config_file)) {
                RCLCPP_ERROR(this->get_logger(),
                             "Driver init failed for device %d (%s), config=%s",
                             dev.id,
                             dev.name.c_str(),
                             dev.config_file.c_str());
                continue;
            }

            drivers_[dev.id] = driver;

            if (dev.prepare_enable) {
                if (!camera_prepare(driver,
                                    dev.prepare_follow_mode,
                                    dev.prepare_return_to_center,
                                    dev.prepare_auto_record,
                                    this)) {
                    RCLCPP_WARN(this->get_logger(),
                                "Camera preparation failed for device %d (%s/%s), continuing...",
                                dev.id,
                                dev.name.c_str(),
                                dev.model.c_str());
                }
            }

            create_steering_subscription(dev.id);
            create_gimbal_control_service(dev.id);

            if (is_zt6_like(dev)) {
                create_zt6_control_service(dev.id);
            }

            RCLCPP_INFO(this->get_logger(),
                        "Device %d loaded: name=%s, model=%s, driver=%s, config=%s",
                        dev.id,
                        dev.name.c_str(),
                        dev.model.c_str(),
                        dev.driver_type.c_str(),
                        dev.config_file.c_str());
        }

        if (drivers_.empty()) {
            RCLCPP_WARN(this->get_logger(),
                        "No gimbal devices were loaded. Check devices.yaml and selected_devices.");
        }
    }

    ~GimbalServiceNode() override {
        services_.clear();
        zt6_services_.clear();
        steering_subs_.clear();
        drivers_.clear();
        loader_.reset();

        RCLCPP_INFO(this->get_logger(),
                    "GimbalServiceNode shutting down cleanly");
    }

private:
    std::map<int, std::shared_ptr<camera_driver::CameraDriverBase>> drivers_;

    std::map<int, rclcpp::Subscription<camera_interfaces::msg::SteeringCommand>::SharedPtr>
        steering_subs_;

    std::map<int, rclcpp::Service<camera_interfaces::srv::GimbalControl>::SharedPtr>
        services_;

    std::map<int, rclcpp::Service<camera_interfaces::srv::Zt6Control>::SharedPtr>
        zt6_services_;

    std::unique_ptr<pluginlib::ClassLoader<camera_driver::CameraDriverBase>> loader_;

    std::filesystem::path devices_config_dir_;
    std::string selected_devices_{"all"};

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

        if (selected.empty() || lower_copy(selected) == "all") {
            return true;
        }

        std::stringstream ss(selected);
        std::string token;

        while (std::getline(ss, token, ',')) {
            token = trim(token);

            if (token.empty()) {
                continue;
            }

            const std::string token_lower = lower_copy(token);
            const std::string model_lower = lower_copy(dev.model);
            const std::string name_lower = lower_copy(dev.name);

            if (token == std::to_string(dev.id)) {
                return true;
            }

            if (token == dev.name || token_lower == name_lower) {
                return true;
            }

            if (token_lower == "model:" + model_lower) {
                return true;
            }
        }

        return false;
    }

    std::string resolve_driver_config_path(const std::string& raw_path) const {
        std::filesystem::path p(raw_path);

        if (p.is_absolute()) {
            return p.lexically_normal().string();
        }

        const std::filesystem::path cwd_candidate =
            std::filesystem::absolute(p).lexically_normal();

        const std::filesystem::path config_dir_candidate =
            (devices_config_dir_ / p).lexically_normal();

        const std::filesystem::path filename_candidate =
            (devices_config_dir_ / p.filename()).lexically_normal();

        if (std::filesystem::exists(cwd_candidate)) {
            return cwd_candidate.string();
        }

        if (std::filesystem::exists(config_dir_candidate)) {
            return config_dir_candidate.string();
        }

        if (std::filesystem::exists(filename_candidate)) {
            return filename_candidate.string();
        }

        // 默认返回最推荐的 config_dir 相对路径，方便错误日志定位。
        return config_dir_candidate.string();
    }

    bool parse_device_config(const YAML::Node& dev_node, DeviceConfig& dev) {
        try {
            if (!dev_node["id"]) {
                RCLCPP_ERROR(this->get_logger(),
                             "Device config missing required field 'id'");
                return false;
            }

            if (!dev_node["driver_type"]) {
                RCLCPP_ERROR(this->get_logger(),
                             "Device %d config missing required field 'driver_type'",
                             dev_node["id"].as<int>());
                return false;
            }

            if (!dev_node["config_file"]) {
                RCLCPP_ERROR(this->get_logger(),
                             "Device %d config missing required field 'config_file'",
                             dev_node["id"].as<int>());
                return false;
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

            dev.driver_type = dev_node["driver_type"].as<std::string>();

            const std::string raw_config_file =
                dev_node["config_file"].as<std::string>();

            dev.config_file = resolve_driver_config_path(raw_config_file);

            RCLCPP_INFO(this->get_logger(),
                        "Resolved device %d config_file: %s",
                        dev.id,
                        dev.config_file.c_str());

            if (dev_node["prepare"]) {
                const auto prep = dev_node["prepare"];

                // 只使用 prepare.enable，不再兼容 prepare.prepare_enable。
                dev.prepare_enable = prep["enable"] ?
                    prep["enable"].as<bool>() :
                    false;

                dev.prepare_follow_mode = prep["follow_mode"] ?
                    prep["follow_mode"].as<bool>() :
                    false;

                dev.prepare_return_to_center = prep["return_to_center"] ?
                    prep["return_to_center"].as<int>() :
                    0;

                dev.prepare_auto_record = prep["auto_record"] ?
                    prep["auto_record"].as<bool>() :
                    false;
            }

            return true;
        } catch (const YAML::Exception& e) {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to parse one device config: %s",
                         e.what());
            return false;
        }
    }

    static bool is_zt6_like(const DeviceConfig& dev) {
        const std::string model = lower_copy(dev.model);
        return model == "zt6" || model == "zt30";
    }

    void create_steering_subscription(int device_id) {
        const std::string steering_topic =
            "/gimbal/steering/device_" + std::to_string(device_id);

        auto sub =
            this->create_subscription<camera_interfaces::msg::SteeringCommand>(
                steering_topic,
                10,
                [this, device_id](
                    const camera_interfaces::msg::SteeringCommand::SharedPtr msg) {
                    auto it = drivers_.find(device_id);

                    if (it == drivers_.end()) {
                        RCLCPP_WARN_THROTTLE(this->get_logger(),
                                             *this->get_clock(),
                                             1000,
                                             "Steer failed: device %d not found",
                                             device_id);
                        return;
                    }

                    // RCLCPP_DEBUG_THROTTLE(
                    //     this->get_logger(),
                    //     *this->get_clock(),
                    //     500,
                    //     "Steering device %d: mode=%u yaw_speed=%d pitch_speed=%d yaw_angle=%.2f pitch_angle=%.2f",
                    //     device_id,
                    //     msg->mode,
                    //     msg->yaw_speed,
                    //     msg->pitch_speed,
                    //     msg->yaw_angle,
                    //     msg->pitch_angle);

                    std::string error;
                    if (!it->second->steer(msg, error)) {
                        RCLCPP_WARN_THROTTLE(this->get_logger(),
                                             *this->get_clock(),
                                             1000,
                                             "Steer failed for device %d: %s",
                                             device_id,
                                             error.c_str());
                    }
                });

        steering_subs_[device_id] = sub;

        RCLCPP_INFO(this->get_logger(),
                    "Steering subscription created: %s",
                    steering_topic.c_str());
    }

    void create_gimbal_control_service(int device_id) {
        const std::string service_name =
            "gimbal_control/device_" + std::to_string(device_id);

        auto service =
            this->create_service<camera_interfaces::srv::GimbalControl>(
                service_name,
                [this, device_id](
                    const std::shared_ptr<camera_interfaces::srv::GimbalControl::Request> req,
                    std::shared_ptr<camera_interfaces::srv::GimbalControl::Response> res) {
                    this->handle_control(device_id, req, res);
                });

        services_[device_id] = service;

        RCLCPP_INFO(this->get_logger(),
                    "Gimbal control service created: %s",
                    service_name.c_str());
    }

    void create_zt6_control_service(int device_id) {
        const std::string service_name =
            "zt6_control/device_" + std::to_string(device_id);

        auto service =
            this->create_service<camera_interfaces::srv::Zt6Control>(
                service_name,
                [this, device_id](
                    const std::shared_ptr<camera_interfaces::srv::Zt6Control::Request> req,
                    std::shared_ptr<camera_interfaces::srv::Zt6Control::Response> res) {
                    this->handle_zt6_control(device_id, req, res);
                });

        zt6_services_[device_id] = service;

        RCLCPP_INFO(this->get_logger(),
                    "ZT6 control service created: %s",
                    service_name.c_str());
    }

    void handle_control(
        int device_id,
        const std::shared_ptr<camera_interfaces::srv::GimbalControl::Request> req,
        std::shared_ptr<camera_interfaces::srv::GimbalControl::Response> res) {
        auto it = drivers_.find(device_id);

        if (it == drivers_.end()) {
            res->success = false;
            res->message = "Device not found";
            return;
        }

        auto& driver = it->second;

        std::string error;
        bool success = false;

        switch (req->cmd_type) {
            case camera_interfaces::srv::GimbalControl::Request::CMD_PHOTO:
                success = driver->photo(error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_RECORD_START:
                success = driver->record_start(error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_RECORD_STOP:
                success = driver->record_stop(error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_ZOOM_IN:
                success = driver->zoom(req->zoom_factor, error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_ZOOM_OUT:
                success = driver->zoom(-req->zoom_factor, error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_CENTER:
                success = driver->return_to_center(
                    req->center_pos == 0 ? 1 : req->center_pos,
                    error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_FOLLOW_MODE:
                success = driver->set_follow_mode(error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_LOCK_MODE:
                success = driver->set_lock_mode(error);
                break;

            case camera_interfaces::srv::GimbalControl::Request::CMD_FPV_MODE:
                success = driver->set_fpv_mode(error);
                break;

            default:
                success = false;
                error = "Unknown command type";
                break;
        }

        res->success = success;
        res->message = error.empty() ? (success ? "OK" : "Unknown error") : error;

        if (success) {
            std::string angle_error;

            if (!driver->get_current_angles(res->current_yaw,
                                            res->current_pitch,
                                            res->current_roll,
                                            angle_error)) {
                RCLCPP_WARN(this->get_logger(),
                            "Command succeeded but failed to get current angles for device %d: %s",
                            device_id,
                            angle_error.c_str());
            }
        }
    }

    void handle_zt6_control(
        int device_id,
        const std::shared_ptr<camera_interfaces::srv::Zt6Control::Request> req,
        std::shared_ptr<camera_interfaces::srv::Zt6Control::Response> res) {
        auto it = drivers_.find(device_id);

        if (it == drivers_.end()) {
            res->success = false;
            res->message = "Device not found";
            return;
        }

        auto& driver = it->second;

        std::string error;
        bool success = false;

        switch (req->cmd_type) {
            case camera_interfaces::srv::Zt6Control::Request::CMD_ZOOM_LINKAGE_TOGGLE:
                success = driver->set_zoom_linkage(error);
                break;

            case camera_interfaces::srv::Zt6Control::Request::CMD_SET_THERMAL_PALETTE:
                success = driver->set_thermal_palette(req->value, error);
                break;

            case camera_interfaces::srv::Zt6Control::Request::CMD_SET_VIDEO_MODE:
                success = driver->set_video_mode(req->value, error);
                break;

            case camera_interfaces::srv::Zt6Control::Request::CMD_THERMAL_SHUTTER:
                success = driver->thermal_shutter_update(error);
                break;

            case camera_interfaces::srv::Zt6Control::Request::CMD_GLOBAL_TEMP:
                success = driver->get_global_temperature(
                    res->max_temp,
                    res->min_temp,
                    res->avg_temp,
                    error);
                break;

            case camera_interfaces::srv::Zt6Control::Request::CMD_POINT_TEMP:
                success = driver->get_point_temperature(
                    req->x,
                    req->y,
                    res->point_temp,
                    error);
                break;

            case camera_interfaces::srv::Zt6Control::Request::CMD_AREA_TEMP:
                success = driver->get_area_temperature(
                    req->x,
                    req->y,
                    req->width,
                    req->height,
                    res->max_temp,
                    res->min_temp,
                    res->avg_temp,
                    error);
                break;

            default:
                success = false;
                error = "Unknown ZT6 command type";
                break;
        }

        res->success = success;
        res->message = error.empty() ? (success ? "OK" : "Unknown error") : error;
    }

    bool camera_prepare(std::shared_ptr<camera_driver::CameraDriverBase> driver,
                        bool follow_mode,
                        int return_to_center_pos,
                        bool auto_record,
                        rclcpp::Node* node = nullptr) {
        std::string error_msg;

        auto log_info = [node](const std::string& msg) {
            if (node) {
                RCLCPP_INFO(node->get_logger(), "%s", msg.c_str());
            } else {
                std::cout << "[INFO] " << msg << std::endl;
            }
        };

        auto log_error = [node](const std::string& msg) {
            if (node) {
                RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str());
            } else {
                std::cerr << "[ERROR] " << msg << std::endl;
            }
        };

        if (follow_mode) {
            log_info("Setting follow mode...");

            if (!driver->set_follow_mode(error_msg)) {
                log_error("Failed to set follow mode: " + error_msg);
                return false;
            }

            log_info("Follow mode set successfully");

            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }

        if (return_to_center_pos > 0) {
            if (return_to_center_pos < 1 || return_to_center_pos > 4) {
                log_error("Invalid return_to_center position, expected 1~4");
                return false;
            }

            log_info("Returning to center...");

            if (!driver->return_to_center(
                    static_cast<uint8_t>(return_to_center_pos),
                    error_msg)) {
                log_error("Failed to return to center: " + error_msg);
                return false;
            }

            log_info("Return to center succeeded");

            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        if (auto_record) {
            log_info("Starting recording...");

            if (!driver->record_start(error_msg)) {
                log_error("Failed to start recording: " + error_msg);
                return false;
            }

            log_info("Recording started");
        }

        return true;
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<GimbalServiceNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}