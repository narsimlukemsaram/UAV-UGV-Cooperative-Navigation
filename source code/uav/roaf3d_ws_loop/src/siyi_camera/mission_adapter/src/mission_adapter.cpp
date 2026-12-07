#include "rclcpp/rclcpp.hpp"
#include "camera_interfaces/msg/mission_command.hpp"

#include "mavros_msgs/msg/rc_in.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

class MissionAdapter : public rclcpp::Node {
public:
    MissionAdapter() : Node("mission_adapter") {
        // ============================
        // General parameters
        // ============================
        this->declare_parameter("target_device_id", 1);

        // Topic parameters
        this->declare_parameter("topics.rc_in", "/mavros/rc/in");
        this->declare_parameter("topics.digital", "/custom/digital");
        this->declare_parameter("topics.analog", "/custom/analog");
        this->declare_parameter("topics.mission_out", "/mission/command");

        // RC parameters
        this->declare_parameter("rc.yaw_channel", 11);
        this->declare_parameter("rc.pitch_channel", 10);
        this->declare_parameter("rc.pwm_min", 1050);
        this->declare_parameter("rc.pwm_mid", 1500);
        this->declare_parameter("rc.pwm_max", 1950);
        this->declare_parameter("rc.deadzone", 5);
        this->declare_parameter("rc.max_speed", 100);

        // Digital command mapping
        this->declare_parameter("digital.photo_cmd", 1);
        this->declare_parameter("digital.record_start_cmd", 2);
        this->declare_parameter("digital.record_stop_cmd", 3);
        this->declare_parameter("digital.zoom_in_cmd", 4);
        this->declare_parameter("digital.zoom_out_cmd", 5);

        // Analog input mode
        // true: /custom/analog data[0]/data[1] already in -100~100
        // false: /custom/analog data[0]/data[1] normalized in -1~1
        this->declare_parameter("analog.input_is_speed", true);
        this->declare_parameter("analog.deadzone", 3.0);
        this->declare_parameter("analog.max_speed", 100.0);

        target_device_id_ = static_cast<int>(
            this->get_parameter("target_device_id").as_int());

        rc_topic_ = this->get_parameter("topics.rc_in").as_string();
        digital_topic_ = this->get_parameter("topics.digital").as_string();
        analog_topic_ = this->get_parameter("topics.analog").as_string();
        mission_topic_ = this->get_parameter("topics.mission_out").as_string();

        rc_yaw_channel_ = static_cast<int>(
            this->get_parameter("rc.yaw_channel").as_int());
        rc_pitch_channel_ = static_cast<int>(
            this->get_parameter("rc.pitch_channel").as_int());
        rc_pwm_min_ = static_cast<int>(
            this->get_parameter("rc.pwm_min").as_int());
        rc_pwm_mid_ = static_cast<int>(
            this->get_parameter("rc.pwm_mid").as_int());
        rc_pwm_max_ = static_cast<int>(
            this->get_parameter("rc.pwm_max").as_int());
        rc_deadzone_ = static_cast<int>(
            this->get_parameter("rc.deadzone").as_int());
        rc_max_speed_ = static_cast<int>(
            this->get_parameter("rc.max_speed").as_int());

        digital_photo_cmd_ = static_cast<int>(
            this->get_parameter("digital.photo_cmd").as_int());
        digital_record_start_cmd_ = static_cast<int>(
            this->get_parameter("digital.record_start_cmd").as_int());
        digital_record_stop_cmd_ = static_cast<int>(
            this->get_parameter("digital.record_stop_cmd").as_int());
        digital_zoom_in_cmd_ = static_cast<int>(
            this->get_parameter("digital.zoom_in_cmd").as_int());
        digital_zoom_out_cmd_ = static_cast<int>(
            this->get_parameter("digital.zoom_out_cmd").as_int());

        analog_input_is_speed_ =
            this->get_parameter("analog.input_is_speed").as_bool();
        analog_deadzone_ =
            this->get_parameter("analog.deadzone").as_double();
        analog_max_speed_ =
            this->get_parameter("analog.max_speed").as_double();

        validate_params();

        // ============================
        // Subscriptions
        // ============================
        rc_sub_ = this->create_subscription<mavros_msgs::msg::RCIn>(
            rc_topic_,
            10,
            std::bind(&MissionAdapter::rc_callback,
                      this,
                      std::placeholders::_1));

        digital_sub_ = this->create_subscription<std_msgs::msg::Int32>(
            digital_topic_,
            10,
            std::bind(&MissionAdapter::digital_callback,
                      this,
                      std::placeholders::_1));

        analog_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            analog_topic_,
            10,
            std::bind(&MissionAdapter::analog_callback,
                      this,
                      std::placeholders::_1));

        // ============================
        // Publisher
        // ============================
        mission_pub_ =
            this->create_publisher<camera_interfaces::msg::MissionCommand>(
                mission_topic_,
                10);

        RCLCPP_INFO(this->get_logger(),
                    "MissionAdapter started: target_device_id=%d rc_topic=%s digital_topic=%s analog_topic=%s mission_topic=%s",
                    target_device_id_,
                    rc_topic_.c_str(),
                    digital_topic_.c_str(),
                    analog_topic_.c_str(),
                    mission_topic_.c_str());
    }

private:
    // ============================
    // Parameter validation
    // ============================
    void validate_params() {
        if (target_device_id_ < 0) {
            RCLCPP_WARN(this->get_logger(),
                        "target_device_id < 0, reset to 0");
            target_device_id_ = 0;
        }

        if (rc_pwm_min_ >= rc_pwm_mid_ || rc_pwm_mid_ >= rc_pwm_max_) {
            RCLCPP_WARN(this->get_logger(),
                        "Invalid RC pwm range, reset to 1050/1500/1950");
            rc_pwm_min_ = 1050;
            rc_pwm_mid_ = 1500;
            rc_pwm_max_ = 1950;
        }

        rc_deadzone_ = std::clamp(rc_deadzone_, 0, 100);
        rc_max_speed_ = std::clamp(rc_max_speed_, 1, 100);

        analog_deadzone_ = std::clamp(analog_deadzone_, 0.0, 100.0);
        analog_max_speed_ = std::clamp(analog_max_speed_, 1.0, 100.0);
    }

    // ============================
    // Common message helper
    // ============================
    camera_interfaces::msg::MissionCommand make_base_command() {
        camera_interfaces::msg::MissionCommand cmd;
        cmd.header.stamp = this->now();
        cmd.device_id = target_device_id_;
        cmd.motion_type = cmd.MOTION_SPEED;
        cmd.yaw = 0.0f;
        cmd.pitch = 0.0f;
        cmd.control_cmd = cmd.CMD_NONE;
        cmd.control_param = 0.0f;
        return cmd;
    }

    static float apply_deadzone(float value, float deadzone) {
        if (std::fabs(value) < deadzone) {
            return 0.0f;
        }
        return value;
    }

    // ============================
    // RC input
    // ============================
    void rc_callback(const mavros_msgs::msg::RCIn::SharedPtr msg) {
        const int max_channel = std::max(rc_yaw_channel_, rc_pitch_channel_);

        if (max_channel < 0 ||
            msg->channels.size() <= static_cast<size_t>(max_channel)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(),
                                 *this->get_clock(),
                                 1000,
                                 "RC input does not contain required channels: size=%zu yaw_ch=%d pitch_ch=%d",
                                 msg->channels.size(),
                                 rc_yaw_channel_,
                                 rc_pitch_channel_);
            return;
        }

        const int16_t yaw_speed =
            map_pwm_to_speed(msg->channels[rc_yaw_channel_]);

        const int16_t pitch_speed =
            map_pwm_to_speed(msg->channels[rc_pitch_channel_]);

        auto cmd = make_base_command();
        cmd.motion_type = cmd.MOTION_SPEED;
        cmd.yaw = static_cast<float>(yaw_speed);
        cmd.pitch = static_cast<float>(pitch_speed);
        cmd.control_cmd = cmd.CMD_NONE;

        mission_pub_->publish(cmd);
    }

    int16_t map_pwm_to_speed(uint16_t value) const {
        const int pwm = std::clamp(static_cast<int>(value),
                                   rc_pwm_min_,
                                   rc_pwm_max_);

        int scaled = 0;

        if (pwm >= rc_pwm_mid_) {
            const int denom = std::max(1, rc_pwm_max_ - rc_pwm_mid_);
            scaled = ((pwm - rc_pwm_mid_) * rc_max_speed_) / denom;
        } else {
            const int denom = std::max(1, rc_pwm_mid_ - rc_pwm_min_);
            scaled = -((rc_pwm_mid_ - pwm) * rc_max_speed_) / denom;
        }

        if (std::abs(scaled) < rc_deadzone_) {
            scaled = 0;
        }

        scaled = std::clamp(scaled, -100, 100);
        return static_cast<int16_t>(scaled);
    }

    // ============================
    // Digital input
    // ============================
    void digital_callback(const std_msgs::msg::Int32::SharedPtr msg) {
        auto cmd = make_base_command();

        // 数字命令不应产生运动速度。
        cmd.motion_type = cmd.MOTION_NONE;
        cmd.yaw = 0.0f;
        cmd.pitch = 0.0f;

        if (msg->data == digital_photo_cmd_) {
            cmd.control_cmd = cmd.CMD_TAKE_PHOTO;
        } else if (msg->data == digital_record_start_cmd_) {
            cmd.control_cmd = cmd.CMD_START_RECORD;
        } else if (msg->data == digital_record_stop_cmd_) {
            cmd.control_cmd = cmd.CMD_STOP_RECORD;
        } else if (msg->data == digital_zoom_in_cmd_) {
            cmd.control_cmd = cmd.CMD_ZOOM_IN;
            cmd.control_param = 1.0f;
        } else if (msg->data == digital_zoom_out_cmd_) {
            cmd.control_cmd = cmd.CMD_ZOOM_OUT;
            cmd.control_param = 1.0f;
        } else {
            RCLCPP_WARN_THROTTLE(this->get_logger(),
                                 *this->get_clock(),
                                 1000,
                                 "Unknown digital command: %d",
                                 msg->data);
            return;
        }

        mission_pub_->publish(cmd);
    }

    // ============================
    // Analog input
    // ============================
    void analog_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 2) {
            RCLCPP_WARN_THROTTLE(this->get_logger(),
                                 *this->get_clock(),
                                 1000,
                                 "Analog input requires at least 2 values: yaw, pitch");
            return;
        }

        float yaw = msg->data[0];
        float pitch = msg->data[1];

        if (!analog_input_is_speed_) {
            // 输入为 -1~1，转换为 -100~100。
            yaw = yaw * static_cast<float>(analog_max_speed_);
            pitch = pitch * static_cast<float>(analog_max_speed_);
        }

        yaw = std::clamp(yaw, -100.0f, 100.0f);
        pitch = std::clamp(pitch, -100.0f, 100.0f);

        yaw = apply_deadzone(yaw, static_cast<float>(analog_deadzone_));
        pitch = apply_deadzone(pitch, static_cast<float>(analog_deadzone_));

        auto cmd = make_base_command();
        cmd.motion_type = cmd.MOTION_SPEED;
        cmd.yaw = yaw;
        cmd.pitch = pitch;
        cmd.control_cmd = cmd.CMD_NONE;

        // 可选：第三个元素作为控制命令。
        // 注意：如果第三个元素长期保持非 0，会重复触发拍照/录像等动作。
        // 更推荐数字命令走 /custom/digital。
        if (msg->data.size() >= 3) {
            const uint8_t control_cmd =
                static_cast<uint8_t>(std::clamp(msg->data[2], 0.0f, 255.0f));

            if (control_cmd != cmd.CMD_NONE) {
                cmd.control_cmd = control_cmd;

                if (msg->data.size() >= 4) {
                    cmd.control_param = msg->data[3];
                }
            }
        }

        mission_pub_->publish(cmd);
    }

private:
    // ============================
    // Parameters
    // ============================
    int target_device_id_{1};

    std::string rc_topic_;
    std::string digital_topic_;
    std::string analog_topic_;
    std::string mission_topic_;

    int rc_yaw_channel_{11};
    int rc_pitch_channel_{10};
    int rc_pwm_min_{1050};
    int rc_pwm_mid_{1500};
    int rc_pwm_max_{1950};
    int rc_deadzone_{5};
    int rc_max_speed_{100};

    int digital_photo_cmd_{1};
    int digital_record_start_cmd_{2};
    int digital_record_stop_cmd_{3};
    int digital_zoom_in_cmd_{4};
    int digital_zoom_out_cmd_{5};

    bool analog_input_is_speed_{true};
    double analog_deadzone_{3.0};
    double analog_max_speed_{100.0};

    // ============================
    // ROS interfaces
    // ============================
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