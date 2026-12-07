#include "rclcpp/rclcpp.hpp"
#include "camera_interfaces/msg/mission_command.hpp"
#include "camera_interfaces/msg/steering_command.hpp"
#include "camera_interfaces/srv/gimbal_control.hpp"
#include <yaml-cpp/yaml.h>
#include <map>
#include <algorithm>

class CameraExecutor : public rclcpp::Node {
public:
    CameraExecutor() : Node("camera_executor") {
        // 获取全局设备配置文件路径
        this->declare_parameter("devices_config_file", "/home/khadas/roaf3d_ws_loop/src/a8mini/camera_driver/config/devices.yaml");
        std::string config_file = this->get_parameter("devices_config_file").as_string();
        if (config_file.empty()) {
            RCLCPP_ERROR(get_logger(), "devices_config_file not provided");
            rclcpp::shutdown();
            return;
        }

        // 加载全局配置，为每个设备创建发布者和服务客户端
        YAML::Node devices_config = YAML::LoadFile(config_file);
        for (const auto& dev_node : devices_config["devices"]) {
            int id = dev_node["id"].as<int>();

            // 创建转向命令发布者
            std::string steering_topic = "/gimbal/steering/device_" + std::to_string(id);
            auto pub = this->create_publisher<camera_interfaces::msg::SteeringCommand>(steering_topic, 10);
            steering_pubs_[id] = pub;

            // 创建控制服务客户端（用于低频命令）
            std::string service_name = "gimbal_control/device_" + std::to_string(id);
            auto client = this->create_client<camera_interfaces::srv::GimbalControl>(service_name);
            while (!client->wait_for_service(std::chrono::seconds(1))) {
                if (!rclcpp::ok()) return;
                RCLCPP_INFO(get_logger(), "Waiting for service %s...", service_name.c_str());
            }
            gimbal_clients_[id] = client;
        }

        // 订阅统一命令
        mission_sub_ = this->create_subscription<camera_interfaces::msg::MissionCommand>(
            "/mission/command", 10,
            std::bind(&CameraExecutor::mission_callback, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "CameraExecutor started with %zu devices", steering_pubs_.size());
    }

private:
    std::map<int, rclcpp::Publisher<camera_interfaces::msg::SteeringCommand>::SharedPtr> steering_pubs_;
    std::map<int, rclcpp::Client<camera_interfaces::srv::GimbalControl>::SharedPtr> gimbal_clients_;
    rclcpp::Subscription<camera_interfaces::msg::MissionCommand>::SharedPtr mission_sub_;

    void mission_callback(const camera_interfaces::msg::MissionCommand::SharedPtr msg) {
        int device_id = msg->device_id;

        // 处理运动意图（高频）
        if (msg->motion_type == msg->MOTION_SPEED || msg->motion_type == msg->MOTION_POSITION) {
            camera_interfaces::msg::SteeringCommand steer_msg;
            steer_msg.header.stamp = this->now();
            if (msg->motion_type == msg->MOTION_SPEED) {
                steer_msg.mode = steer_msg.MODE_SPEED;
                steer_msg.yaw_speed = static_cast<int8_t>(std::clamp(msg->yaw, -100.0f, 100.0f));
                steer_msg.pitch_speed = static_cast<int8_t>(std::clamp(msg->pitch, -100.0f, 100.0f));
            } else {
                steer_msg.mode = steer_msg.MODE_ANGLE;
                steer_msg.yaw_angle = std::clamp(msg->yaw, -180.0f, 180.0f);
                steer_msg.pitch_angle = std::clamp(msg->pitch, -90.0f, 90.0f);
            }
            auto it = steering_pubs_.find(device_id);
            if (it != steering_pubs_.end()) {
                it->second->publish(steer_msg);
            } else {
                RCLCPP_WARN(get_logger(), "Device %d not found", device_id);
            }
        }

        // 处理控制意图（低频）
        if (msg->control_cmd != msg->CMD_NONE) {
            auto it = gimbal_clients_.find(device_id);
            if (it == gimbal_clients_.end()) {
                RCLCPP_WARN(get_logger(), "Device %d not found for control", device_id);
                return;
            }

            auto req = std::make_shared<camera_interfaces::srv::GimbalControl::Request>();
            if (msg->control_cmd == msg->CMD_TAKE_PHOTO) {
                req->cmd_type = camera_interfaces::srv::GimbalControl::Request::CMD_PHOTO;
            } else if (msg->control_cmd == msg->CMD_START_RECORD) {
                req->cmd_type = camera_interfaces::srv::GimbalControl::Request::CMD_RECORD_START;
            } else if (msg->control_cmd == msg->CMD_STOP_RECORD) {
                req->cmd_type = camera_interfaces::srv::GimbalControl::Request::CMD_RECORD_STOP;
            } else if (msg->control_cmd == msg->CMD_ZOOM_IN) {
                req->cmd_type = camera_interfaces::srv::GimbalControl::Request::CMD_ZOOM_IN;
                req->zoom_factor = msg->control_param;
            } else if (msg->control_cmd == msg->CMD_ZOOM_OUT) {
                req->cmd_type = camera_interfaces::srv::GimbalControl::Request::CMD_ZOOM_OUT;
                req->zoom_factor = msg->control_param;
            } else {
                return;
            }
            it->second->async_send_request(req,
                [this, device_id](rclcpp::Client<camera_interfaces::srv::GimbalControl>::SharedFuture future) {
                    auto res = future.get();
                    if (!res->success) {
                        RCLCPP_WARN(get_logger(), "Control command failed for device %d: %s", device_id, res->message.c_str());
                    } else {
                        RCLCPP_INFO(get_logger(), "Control command succeeded for device %d", device_id);
                    }
                });
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CameraExecutor>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}