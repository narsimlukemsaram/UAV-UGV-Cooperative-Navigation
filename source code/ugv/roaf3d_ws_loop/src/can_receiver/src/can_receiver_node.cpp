#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8_multi_array.hpp"
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <unistd.h>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <cmath>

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
    int sock_;
    std::thread receive_thread_;
    rclcpp::Publisher<std_msgs::msg::Int8MultiArray>::SharedPtr rc_publisher_;
    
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
        
        // 设置过滤器，只接收ID为0x18C4EBEF的CAN帧
        struct can_filter filter;
        filter.can_id = 0x18C4EBEF | CAN_EFF_FLAG;  // 使用扩展帧标志
        filter.can_mask = CAN_EFF_MASK | CAN_RTR_FLAG;  // 匹配所有RTR帧
        
        // 修复setsockopt调用
        if (setsockopt(sock_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Setsockopt failed");
            close(sock_);
            return;
        }
        
        RCLCPP_INFO(this->get_logger(), "CAN receiver initialized successfully");
    }
    
    void receiveLoop() {
        struct can_frame frame;
        while (rclcpp::ok()) {
            int nbytes = read(sock_, &frame, sizeof(frame));
            if (nbytes > 0) {
                // 打印接收到的CAN帧信息
                printCanFrame(frame);
                
                if((frame.can_id & CAN_EFF_MASK) == 0x18C4EBEF && frame.can_dlc == 8) {
                    processRCFrame(frame);
                }
            }
        }
    }
    
    void processRCFrame(const can_frame &frame) {
        auto msg = std_msgs::msg::Int8MultiArray();
        
        // 1. 解析L-key (字节0的位0)
        uint8_t l_key = (frame.data[0] & 0x01);
        msg.data.push_back(l_key);
        
        // 2. 解析R-key (字节0的位1)
        uint8_t r_key = (frame.data[0] >> 1) & 0x01;
        msg.data.push_back(r_key);
        
        // 3. 解析SWD-Switch (字节0的位2)
        uint8_t swd_switch = (frame.data[0] >> 2) & 0x01;
        msg.data.push_back(swd_switch);
        
        // 4. 解析S1-joystick (12位数据，字节0的位4-7和字节1的位0-7)
        uint16_t s1_raw = ((frame.data[0] & 0xF0) >> 4) | (frame.data[1] << 4);
        int8_t s1_mapped = mapToRange(s1_raw, 250, 1800, -100, 100);
        msg.data.push_back(s1_mapped);
        
        // 5. 解析S2-joystick (12位数据，字节2的位0-7和字节3的位0-3)
        uint16_t s2_raw = frame.data[2] | ((frame.data[3] & 0x0F) << 8);
        int8_t s2_mapped = mapToRange(s2_raw, 250, 1800, -100, 100);
        msg.data.push_back(s2_mapped);
        
        // 6. 解析VRA_Knob (12位数据，字节3的位4-7和字节4的位0-7)
        uint16_t vra_raw = ((frame.data[3] & 0xF0) >> 4) | (frame.data[4] << 4);
        int8_t vra_mapped = mapToRange(vra_raw, 250, 1800, -100, 100);
        msg.data.push_back(vra_mapped);
        
        // 发布消息
        rc_publisher_->publish(msg);
        
        // 调试输出
        // RCLCPP_INFO(this->get_logger(), 
        //     "Parsed Data: L-key=%d, R-key=%d, SWD=%d | S1=%d, S2=%d, VRA=%d",
        //     msg.data[0], msg.data[1], msg.data[2],
        //     msg.data[3], msg.data[4], msg.data[5]);
    }
    
    // 将原始值映射到指定范围
    int8_t mapToRange(uint16_t x, uint16_t in_min, uint16_t in_max, int8_t out_min, int8_t out_max) {
        // 确保输入值在有效范围内
        x = (x < in_min) ? in_min : (x > in_max) ? in_max : x;
        
        // 执行线性映射
        float mapped = (float)(x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
        
        // 四舍五入并返回
        return static_cast<int8_t>(round(mapped));
    }
    
    void printCanFrame(const can_frame &frame) {
        std::stringstream ss;
        ss << "can0  " << std::hex << std::setw(8) << std::setfill('0') 
           << frame.can_id << "   [" << std::dec << (int)frame.can_dlc << "]  ";
        
        for (int i = 0; i < frame.can_dlc; i++) {
            ss << std::hex << std::setw(2) << std::setfill('0') 
               << (int)frame.data[i] << " ";
        }
        
        RCLCPP_DEBUG(this->get_logger(), "%s", ss.str().c_str());
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CanReceiver>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
