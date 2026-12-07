#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"
#include <linux/can.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>
#include <iomanip>
#include <sstream>

#define _GNU_SOURCE

class CanReceiver : public rclcpp::Node {
public:
    CanReceiver() : Node("can_receiver") {
        // 创建发布者
        rc_publisher_ = this->create_publisher<std_msgs::msg::Int8MultiArray>("ugv/rc_channel", 10);
        // 初始化CAN接口
        initCAN();
        // 启动接收线程
        receive_thread_ = std::thread(&CanReceiver::receiveLoop, this);
    }
    ~CanReceiver() {
        if (receive_thread_.joinable()) {
            receive_thread_.join();
        }
        close(sock_);
    }

private:
    void initCAN() {
        if ((sock_ = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Socket creation failed");
            return;
        }
        struct ifreq ifr;
        strcpy(ifr.ifr_name, "can0");
        if (ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
            RCLCPP_ERROR(this->get_logger(), "IOCTL failed");
            close(sock_);
            return;
        }
        struct sockaddr_can addr;
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(sock_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Bind failed");
            close(sock_);
            return;
        }
    }
    void receiveLoop() {
        struct can_frame frame;
        while (rclcpp::ok()) {
            if(read(sock_, &frame, sizeof(frame)) > 0) {
                if(frame.can_id == 0x241 && frame.can_dlc == 8) {
                    processID241(frame);
                }
            }
        }
    }
    void processID241(const can_frame &frame) {
        // 创建10位数组消息
        auto msg = std_msgs::msg::Int8MultiArray();
        /* 数据位1-4来自byte0的各个开关位 */
        uint8_t byte0 = frame.data[0];
        // 位0-1: SWA (2=上档, 3=下档)
        msg.data.push_back((byte0 & 0b00000011)); 
        // 位2-3: SWB (2=上档, 1=中档, 3=下档)
        msg.data.push_back((byte0 & 0b00001100) >> 2);
        // 位4-5: SWC (2=上档, 1=中档, 3=下档)
        msg.data.push_back((byte0 & 0b00110000) >> 4);
        // 位6-7: SWD (2=上档, 3=下档)
        msg.data.push_back((byte0 & 0b11000000) >> 6);
        /* 数据位5-10来自byte1,2,3,4,5,7 */
        msg.data.push_back(frame.data[1]); // 右 左右
        msg.data.push_back(frame.data[2]); // 右 上下
        msg.data.push_back(frame.data[3]); // 左 上下
        msg.data.push_back(frame.data[4]); // 左 左右
        msg.data.push_back(frame.data[5]); // 左 旋钮
        msg.data.push_back(frame.data[7]); // 自增 校验位
        // 发布消息
        rc_publisher_->publish(msg);
        // 调试输出
        // RCLCPP_INFO(this->get_logger(), 
        //     "Parsed Data: "
        //     "SWA=%d, SWB=%d, SWC=%d, SWD=%d | "
        //     "CH5=%d, CH6=%d, CH7=%d, CH8=%d, CH9=%d, check=%d",
        //     msg.data[0], msg.data[1], msg.data[2], msg.data[3],
        //     msg.data[4], msg.data[5], msg.data[6], 
        //     msg.data[7], msg.data[8], msg.data[9]);
    }
    
    void printCanFrame(const can_frame &frame) {
        std::stringstream ss;
        ss << "can0  " << std::hex << std::setw(3) << std::setfill('0') 
           << frame.can_id << "   [" << std::dec << (int)frame.can_dlc << "]  ";
        
        for (int i = 0; i < frame.can_dlc; i++) {
            ss << std::hex << std::setw(2) << std::setfill('0') 
               << (int)frame.data[i] << " ";
        }
        
        RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
    }

    int sock_;
    std::thread receive_thread_;
    rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr rc_publisher_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CanReceiver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}