#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "camera_interfaces/msg/mission_command.hpp"

/**
 * @brief 将 Float32MultiArray 转换为云台控制指令
 *
 * 约定数组索引：
 *   [5] = yaw          (云台水平角度或速度)
 *   [6] = pitch        (云台俯仰角度或速度)
 *   [7] = roll         (云台滚转角度或速度，备用)
 *   [8] = control_cmd  (命令: 0-无,1-拍照,2-开始录像,3-停止录像,4-放大,5-缩小)
 *   [9] = control_param (命令参数，如变倍系数)
 *
 * 若数组长度不足10，缺失字段使用默认值0。
 */
class ArrayToGimbalCommand : public rclcpp::Node
{
public:
    ArrayToGimbalCommand() : Node("array_to_gimbal_command")
    {
        gimbal_pub_ = this->create_publisher<camera_interfaces::msg::MissionCommand>(
            "/mission/command", 10);

        this->declare_parameter("array_topic", "/control/array");
        std::string array_topic = this->get_parameter("array_topic").as_string();

        array_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            array_topic, 10,
            std::bind(&ArrayToGimbalCommand::array_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "ArrayToGimbalCommand started");
        RCLCPP_INFO(this->get_logger(), "Subscribing to: %s", array_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Publishing to: /mission/command");
        RCLCPP_INFO(this->get_logger(), "Array indices: [5]yaw [6]pitch [7]roll [8]cmd [9]param");
    }

private:
    void array_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        auto gimbal_msg = camera_interfaces::msg::MissionCommand();
        const auto& data = msg->data;

        // 默认值
        float yaw = 0.0f, pitch = 0.0f, roll = 0.0f;
        uint8_t control_cmd = camera_interfaces::msg::MissionCommand::CMD_NONE;
        float control_param = 0.0f;

        if (data.size() > 5) yaw = data[5];
        if (data.size() > 6) pitch = data[6];
        if (data.size() > 7) roll = data[7];
        if (data.size() > 8) control_cmd = static_cast<uint8_t>(data[8]);
        if (data.size() > 9) control_param = data[9];

        gimbal_msg.header.stamp = this->now();
        gimbal_msg.motion_type = gimbal_msg.MOTION_SPEED;  // 速度模式，可根据需要改为位置
        gimbal_msg.yaw = yaw*100;
        gimbal_msg.pitch = pitch*100;
        gimbal_msg.roll = roll*100;
        gimbal_msg.control_cmd = control_cmd;
        gimbal_msg.control_param = control_param;

        gimbal_pub_->publish(gimbal_msg);
        RCLCPP_INFO(this->get_logger(),
            "Gimbal cmd: yaw=%.2f pitch=%.2f roll=%.2f cmd=%d param=%.2f",
            yaw, pitch, roll, control_cmd, control_param);
    }

    rclcpp::Publisher<camera_interfaces::msg::MissionCommand>::SharedPtr gimbal_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr array_sub_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArrayToGimbalCommand>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}