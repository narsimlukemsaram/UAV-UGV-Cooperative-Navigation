#include "rclcpp/rclcpp.hpp"
#include "camera_interfaces/msg/mission_command.hpp"
#include "mavros_msgs/msg/rc_in.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

class MissionAdapter : public rclcpp::Node {
public:
    MissionAdapter() : Node("mission_adapter") {
        // 参数
        this->declare_parameter("rc.yaw_channel", 11);
        this->declare_parameter("rc.pitch_channel", 10);
        this->declare_parameter("rc.pwm_min", 1050);
        this->declare_parameter("rc.pwm_max", 1950);
        this->declare_parameter("digital.photo_cmd", 1);
        this->declare_parameter("digital.record_start_cmd", 2);
        this->declare_parameter("digital.record_stop_cmd", 3);

        rc_yaw_channel_ = this->get_parameter("rc.yaw_channel").as_int();
        rc_pitch_channel_ = this->get_parameter("rc.pitch_channel").as_int();
        rc_pwm_min_ = this->get_parameter("rc.pwm_min").as_int();
        rc_pwm_max_ = this->get_parameter("rc.pwm_max").as_int();
        digital_photo_cmd_ = this->get_parameter("digital.photo_cmd").as_int();
        digital_record_start_cmd_ = this->get_parameter("digital.record_start_cmd").as_int();
        digital_record_stop_cmd_ = this->get_parameter("digital.record_stop_cmd").as_int();

        // 订阅
        rc_sub_ = this->create_subscription<mavros_msgs::msg::RCIn>(
            "/mavros/rc/in", 10,
            std::bind(&MissionAdapter::rc_callback, this, std::placeholders::_1));
        digital_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            "/custom/digital", 10,
            std::bind(&MissionAdapter::digital_callback, this, std::placeholders::_1));
        analog_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/custom/analog", 10,
            std::bind(&MissionAdapter::analog_callback, this, std::placeholders::_1));

        // 发布
        mission_pub_ = this->create_publisher<camera_interfaces::msg::MissionCommand>(
            "/mission/command", 10);

        RCLCPP_INFO(this->get_logger(), "Mission Adapter started");
    }

private:
    void rc_callback(const mavros_msgs::msg::RCIn::SharedPtr msg) {
        if (msg->channels.size() <= std::max(rc_yaw_channel_, rc_pitch_channel_)) return;

        uint8_t yaw_speed = (uint8_t)map_pwm_to_100(msg->channels[rc_yaw_channel_]);
        uint8_t pitch_speed = (uint8_t)map_pwm_to_100(msg->channels[rc_pitch_channel_]);

        camera_interfaces::msg::MissionCommand cmd;
        cmd.header.stamp = this->now();
        cmd.motion_type = cmd.MOTION_SPEED;
        cmd.yaw = yaw_speed;
        cmd.pitch = pitch_speed;
        cmd.control_cmd = cmd.CMD_NONE;

        cmd.device_id = 0;  // 固定为设备 0
        mission_pub_->publish(cmd);
    }

    void digital_callback(const std_msgs::msg::Int32::SharedPtr msg) {
        camera_interfaces::msg::MissionCommand cmd;
        cmd.header.stamp = this->now();
        cmd.motion_type = cmd.MOTION_SPEED;
        cmd.yaw = 0;
        cmd.pitch = 0;

        if (msg->data == digital_photo_cmd_)
            cmd.control_cmd = cmd.CMD_TAKE_PHOTO;
        else if (msg->data == digital_record_start_cmd_)
            cmd.control_cmd = cmd.CMD_START_RECORD;
        else if (msg->data == digital_record_stop_cmd_)
            cmd.control_cmd = cmd.CMD_STOP_RECORD;
        else
            return;

        mission_pub_->publish(cmd);
    }

    void analog_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 2) return;
        camera_interfaces::msg::MissionCommand cmd;
        cmd.header.stamp = this->now();
        cmd.motion_type = cmd.MOTION_SPEED;
        cmd.yaw = msg->data[0];
        cmd.pitch = msg->data[1];
        if (msg->data.size() >= 3)
            cmd.control_cmd = static_cast<uint8_t>(msg->data[2]);
        mission_pub_->publish(cmd);
    }

    int16_t map_pwm_to_100(uint16_t value) {
        value = std::clamp(value, static_cast<uint16_t>(rc_pwm_min_), static_cast<uint16_t>(rc_pwm_max_));
        int32_t range = rc_pwm_max_ - rc_pwm_min_;
        int32_t scaled = (static_cast<int32_t>(value - rc_pwm_min_) * 200);
        return (scaled / range) - 100;
    }

    int rc_yaw_channel_, rc_pitch_channel_;
    int rc_pwm_min_, rc_pwm_max_;
    int digital_photo_cmd_, digital_record_start_cmd_, digital_record_stop_cmd_;

    rclcpp::Subscription<mavros_msgs::msg::RCIn>::SharedPtr rc_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr digital_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr analog_sub_;
    rclcpp::Publisher<camera_interfaces::msg::MissionCommand>::SharedPtr mission_pub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MissionAdapter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}