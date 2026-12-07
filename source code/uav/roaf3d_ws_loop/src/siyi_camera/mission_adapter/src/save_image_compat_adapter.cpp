#include "rclcpp/rclcpp.hpp"

#include "camera/srv/save_image.hpp"
#include "camera_interfaces/msg/mission_command.hpp"
#include "camera_interfaces/srv/gimbal_control.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <future>
#include "rclcpp/executors/multi_threaded_executor.hpp"

using namespace std::chrono_literals;

class SaveImageCompatAdapter : public rclcpp::Node {
public:
    SaveImageCompatAdapter()
        : Node("save_image_compat_adapter") {
        this->declare_parameter<std::string>("mode", "service");
        this->declare_parameter<int>("target_device_id", 1);

        this->declare_parameter<std::string>(
            "save_image_service_name",
            "save_image");

        this->declare_parameter<std::string>(
            "mission_topic",
            "/mission/command");

        this->declare_parameter<std::string>(
            "gimbal_control_service",
            "");

        this->declare_parameter<int>(
            "service_wait_timeout_ms",
            8000);

        mode_ =
            this->get_parameter("mode").as_string();

        target_device_id_ =
            static_cast<int>(
                this->get_parameter("target_device_id").as_int());

        save_image_service_name_ =
            this->get_parameter("save_image_service_name").as_string();

        mission_topic_ =
            this->get_parameter("mission_topic").as_string();
        
        gimbal_control_service_ =
            this->get_parameter("gimbal_control_service").as_string();

            if (gimbal_control_service_.empty()) {
                gimbal_control_service_ =
                    "/gimbal_control/device_" + std::to_string(target_device_id_);
            }    

        service_wait_timeout_ms_ =
            static_cast<int>(
                this->get_parameter("service_wait_timeout_ms").as_int());

        mission_pub_ =
            this->create_publisher<camera_interfaces::msg::MissionCommand>(
                mission_topic_,
                10);

        service_cb_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        client_cb_group_ =
            this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);


        gimbal_client_ =
            this->create_client<camera_interfaces::srv::GimbalControl>(
                gimbal_control_service_,
                rmw_qos_profile_services_default,
                client_cb_group_);

        save_image_service_ =
            this->create_service<camera::srv::SaveImage>(
                save_image_service_name_,
                std::bind(&SaveImageCompatAdapter::handle_save_image,
                        this,
                        std::placeholders::_1,
                        std::placeholders::_2),
                rmw_qos_profile_services_default,
                service_cb_group_);

        RCLCPP_INFO(this->get_logger(),
                    "SaveImageCompatAdapter started: service=/%s mode=%s target_device_id=%d mission_topic=%s gimbal_service=%s",
                    save_image_service_name_.c_str(),
                    mode_.c_str(),
                    target_device_id_,
                    mission_topic_.c_str(),
                    gimbal_control_service_.c_str());
    }

private:
    std::string mode_{"service"};
    int target_device_id_{1};

    std::string save_image_service_name_{"save_image"};
    std::string mission_topic_{"/mission/command"};
    std::string gimbal_control_service_{"/gimbal_control/device_1"};

    int service_wait_timeout_ms_{8000};

    rclcpp::Service<camera::srv::SaveImage>::SharedPtr save_image_service_;
    rclcpp::Publisher<camera_interfaces::msg::MissionCommand>::SharedPtr mission_pub_;
    rclcpp::Client<camera_interfaces::srv::GimbalControl>::SharedPtr gimbal_client_;
    rclcpp::CallbackGroup::SharedPtr service_cb_group_;
    rclcpp::CallbackGroup::SharedPtr client_cb_group_;

private:
    void handle_save_image(
        const std::shared_ptr<camera::srv::SaveImage::Request> request,
        std::shared_ptr<camera::srv::SaveImage::Response> response) {
        if (mode_ == "topic") {
            publish_photo_mission(request, response);
            return;
        }

        if (mode_ == "service") {
            call_gimbal_photo_service(request, response);
            return;
        }

        response->success = false;
        response->message =
            "invalid save_image compat mode: " + mode_ +
            ", expected 'service' or 'topic'";
    }

    void publish_photo_mission(
        const std::shared_ptr<camera::srv::SaveImage::Request> request,
        std::shared_ptr<camera::srv::SaveImage::Response> response) {
        (void)request;

        camera_interfaces::msg::MissionCommand cmd;
        cmd.header.stamp = this->now();

        cmd.device_id = static_cast<uint8_t>(target_device_id_);

        // 如果你的 MissionCommand.msg 没有 MOTION_NONE，
        // 请改成不会触发运动控制的合法值，或者保持 MOTION_SPEED + yaw/pitch=0。
        cmd.motion_type = cmd.MOTION_NONE;

        cmd.yaw = 0.0f;
        cmd.pitch = 0.0f;

        cmd.control_cmd = cmd.CMD_TAKE_PHOTO;
        cmd.control_param = 0.0f;

        mission_pub_->publish(cmd);

        response->success = true;
        response->message =
            "photo mission submitted to " + mission_topic_ +
            ", device_id=" + std::to_string(target_device_id_) +
            ". Result path is not available in topic mode.";
    }


    void call_gimbal_photo_service(
        const std::shared_ptr<camera::srv::SaveImage::Request> request,
        std::shared_ptr<camera::srv::SaveImage::Response> response) {
        (void)request;

        if (!gimbal_client_->wait_for_service(
                std::chrono::milliseconds(service_wait_timeout_ms_))) {
            response->success = false;
            response->message =
                "gimbal control service not available: " +
                gimbal_control_service_;
            return;
        }

        auto req =
            std::make_shared<camera_interfaces::srv::GimbalControl::Request>();

        req->cmd_type =
            camera_interfaces::srv::GimbalControl::Request::CMD_PHOTO;

        auto future = gimbal_client_->async_send_request(req);

        const auto status =
            future.wait_for(std::chrono::milliseconds(service_wait_timeout_ms_));

        if (status != std::future_status::ready) {
            response->success = false;
            response->message =
                "timeout while calling gimbal photo service: " +
                gimbal_control_service_;
            return;
        }

        const auto result = future.get();

        response->success = result->success;

        if (result->success) {
            response->message =
                result->message.empty()
                    ? "Image saved"
                    : result->message;
        } else {
            response->message =
                "gimbal photo failed: " + result->message;
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<SaveImageCompatAdapter>();

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();

    return 0;
}