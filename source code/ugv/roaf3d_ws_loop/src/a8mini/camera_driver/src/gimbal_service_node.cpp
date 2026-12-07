#include "rclcpp/rclcpp.hpp"
#include "camera_interfaces/msg/steering_command.hpp"
#include "camera_interfaces/srv/gimbal_control.hpp"
#include "camera_driver/camera_driver_base.hpp"
#include <pluginlib/class_loader.hpp>
#include <yaml-cpp/yaml.h>
#include <map>
#include <memory>
#include <filesystem>
#include <fstream>

class GimbalServiceNode : public rclcpp::Node {
public:
    GimbalServiceNode() : Node("gimbal_service") {
    loader_ = std::make_unique<pluginlib::ClassLoader<camera_driver::CameraDriverBase>>(
    "camera_driver", "camera_driver::CameraDriverBase");

    this->declare_parameter("devices_config_file", "");
    std::string config_file = this->get_parameter("devices_config_file").as_string();
    
    // 打印调试信息
    RCLCPP_INFO(this->get_logger(), "Config file parameter: '%s'", config_file.c_str());
    
    if (config_file.empty()) {
        RCLCPP_ERROR(this->get_logger(), "devices_config_file not provided");
        rclcpp::shutdown();
        return;
    }
    
    // 检查文件是否存在
    std::ifstream file_check(config_file);
    if (!file_check.good()) {
        RCLCPP_ERROR(this->get_logger(), "Config file does not exist or cannot be read: %s", config_file.c_str());
        RCLCPP_INFO(this->get_logger(), "Current working directory: %s", std::filesystem::current_path().c_str());
        rclcpp::shutdown();
        return;
    }
    
    // 加载全局配置
    YAML::Node devices_config;
    try {
        devices_config = YAML::LoadFile(config_file);
        RCLCPP_INFO(this->get_logger(), "Successfully loaded config from: %s", config_file.c_str());
    } catch (const YAML::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load devices config from %s: %s", 
                     config_file.c_str(), e.what());
        rclcpp::shutdown();
        return;
    }

        // 遍历设备
        for (const auto& dev_node : devices_config["devices"]) {
            int id = dev_node["id"].as<int>();
            std::string driver_type = dev_node["driver_type"].as<std::string>();
            std::string driver_config = dev_node["config_file"].as<std::string>();

            // 创建驱动实例
            std::shared_ptr<camera_driver::CameraDriverBase> driver;
            try {
                driver = loader_->createSharedInstance(driver_type);
            } catch (const pluginlib::PluginlibException& ex) {
                RCLCPP_ERROR(this->get_logger(), "Failed to create driver for device %d: %s", id, ex.what());
                continue;
            }

            // 初始化驱动（传入设备配置文件）
            if (!driver->init(driver_config)) {
                RCLCPP_ERROR(this->get_logger(), "Driver init failed for device %d", id);
                continue;
            }

            // 存储驱动
            drivers_[id] = driver;

            // 执行相机准备（当前是a8mini，进行准备工作）
            if (id == 0) {  // 或者单独配置一个参数控制是否执行准备
                if (!camera_prepare(driver, this)) {
                    RCLCPP_WARN(get_logger(), "Camera preparation failed for device %d, continuing...", id);
                }
            }

            // 为每个设备创建独立的转向命令订阅话题
            std::string steering_topic = "/gimbal/steering/device_" + std::to_string(id);
            auto sub = this->create_subscription<camera_interfaces::msg::SteeringCommand>(
                steering_topic, 10,
                [this, id](const camera_interfaces::msg::SteeringCommand::SharedPtr msg) {
                    std::string error;
                    if (!drivers_[id]->steer(msg, error)) {
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                             "Steer failed for device %d: %s", id, error.c_str());
                    }
                });
            steering_subs_[id] = sub;

            // 为每个设备创建独立服务：/gimbal_control/device_0, /gimbal_control/1
            std::string service_name = "gimbal_control/device_" + std::to_string(id);
            auto service = this->create_service<camera_interfaces::srv::GimbalControl>(
                service_name,
                [this, id](const std::shared_ptr<camera_interfaces::srv::GimbalControl::Request> req,
                           std::shared_ptr<camera_interfaces::srv::GimbalControl::Response> res) {
                    this->handle_control(id, req, res);
                });
            services_[id] = service;

            RCLCPP_INFO(this->get_logger(), "Device %d loaded (driver: %s)", id, driver_type.c_str());
        }

        // // 可选：启动心跳定时器，定期检查所有设备状态(未实现)
        // heartbeat_timer_ = this->create_wall_timer(
        //     std::chrono::seconds(10),
        //     [this]() { this->heartbeat_check(); });
    }

    ~GimbalServiceNode() {
services_.clear();
    steering_subs_.clear();
    heartbeat_timer_.reset();
    drivers_.clear();
    loader_.reset();
    RCLCPP_INFO(this->get_logger(), "GimbalServiceNode shutting down cleanly");
    }
private:
    std::map<int, std::shared_ptr<camera_driver::CameraDriverBase>> drivers_;
    std::map<int, rclcpp::Subscription<camera_interfaces::msg::SteeringCommand>::SharedPtr> steering_subs_;
    std::map<int, rclcpp::Service<camera_interfaces::srv::GimbalControl>::SharedPtr> services_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;

    std::unique_ptr<pluginlib::ClassLoader<camera_driver::CameraDriverBase>> loader_;

    void handle_control(int device_id,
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
            default:
                error = "Unknown command type";
        }
        res->success = success;
        res->message = error.empty() ? (success ? "OK" : "Unknown error") : error;
        if (success) {
            driver->get_current_angles(res->current_yaw, res->current_pitch, res->current_roll, error);
        }
    }

    void heartbeat_check() {
        for (const auto& [id, driver] : drivers_) {
            std::string error;
            float yaw, pitch, roll;
            if (!driver->get_current_angles(yaw, pitch, roll, error)) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                      "Heartbeat failed for device %d: %s", id, error.c_str());
            } else {
                RCLCPP_DEBUG(this->get_logger(), "Device %d heartbeat OK", id);
            }
        }
    }

    bool camera_prepare(std::shared_ptr<camera_driver::CameraDriverBase> driver,
                    rclcpp::Node* node = nullptr) {
    std::string error_msg;
    auto log_info = [node](const std::string& msg) {
        if (node) RCLCPP_INFO(node->get_logger(), "%s", msg.c_str());
        else std::cout << "[INFO] " << msg << std::endl;
    };
    auto log_error = [node](const std::string& msg) {
        if (node) RCLCPP_ERROR(node->get_logger(), "%s", msg.c_str());
        else std::cerr << "[ERROR] " << msg << std::endl;
    };

    // 1. 设置跟随模式
    log_info("Setting follow mode...");
    if (!driver->set_follow_mode(error_msg)) {
        log_error("Failed to set follow mode: " + error_msg);
        return false;
    }
    log_info("Follow mode set successfully");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // 2. 一键回中（参数 1 = 一键回中）
    log_info("Returning to center...");
    if (!driver->return_to_center(1, error_msg)) {
        log_error("Failed to return to center: " + error_msg);
        return false;
    }
    log_info("Return to center succeeded");
    std::this_thread::sleep_for(std::chrono::milliseconds(500));  // 等待云台移动

    // 3. 开始录像
    log_info("Starting recording...");
    if (!driver->record_start(error_msg)) {
        log_error("Failed to start recording: " + error_msg);
        return false;
    }
    log_info("Recording started");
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