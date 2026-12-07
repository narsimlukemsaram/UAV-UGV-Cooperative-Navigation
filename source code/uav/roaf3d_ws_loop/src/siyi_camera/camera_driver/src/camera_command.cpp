#include "camera_driver/camera_command.hpp"

// static uint16_t g_seq_number = 0;   // 全局序列号，用于协议

//CRC表
const uint16_t crc16_tab[256]= 
{
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
    0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
    0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
    0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
    0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
    0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
    0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
    0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
    0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
    0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
    0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
    0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
    0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
    0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
    0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
    0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
    0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
    0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
    0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
    0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
    0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
    0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
    0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0
};

// CRC16计算函数 XMODEM标准 
/*********************************************************** 
CRC16 Coding & Decoding G(X) = X^16+X^12+X^5+1 
***********************************************************/ 
uint16_t CRC16_cal(const uint8_t *ptr, uint32_t len) 
{ 
    uint16_t crc = 0x0000;// XMODEM 初始值
    while (len-- != 0) 
    { 
        crc = (crc << 8)^ crc16_tab[((crc >> 8) ^ *ptr++) & 0xFF];
    } 
    return crc;
}

// 打印字节流（十六进制格式）
void print_hex(const std::vector<uint8_t>& data, const std::string& title) {
    std::cout << title << " (" << data.size() << " bytes): ";
    for (uint8_t b : data) {
        std::cout << std::hex << std::setw(2) << std::setfill('0') 
                  << static_cast<int>(b) << " ";
    }
    std::cout << std::dec << std::endl;  // 恢复十进制输出
}

// 截取字节流
std::vector<uint8_t> extract_bytes(const std::vector<uint8_t>& data, size_t offset, size_t length) {
    // 确保偏移量和长度不超出原始数据范围
    if (offset + length > data.size()) {
        std::cerr << "Error: Attempt to extract beyond the data size." << std::endl;
        return {}; // 返回空的字节向量
    }

    // 使用 std::vector 的构造函数来截取数据
    return std::vector<uint8_t>(data.begin() + offset, data.begin() + offset + length);
}

// 构建协议数据包
std::vector<uint8_t> build_packet(uint8_t cmd_id, const uint8_t* data, uint16_t data_len,  uint16_t seq, bool need_ack) {
    ProtocolHeader header;
    header.ctrl = need_ack ? 0x01 : 0x00;
    header.data_len = htole16(data_len);
    header.seq = htole16(seq);
    header.cmd_id = cmd_id;

    std::vector<uint8_t> packet = {}; //低字节在前
    packet.insert(packet.end(), (uint8_t*)&header, (uint8_t*)&header + sizeof(header));
    if (data_len > 0) {
    packet.insert(packet.end(), data, data + data_len);
    }

    // 计算并附加CRC16
    uint16_t crc = CRC16_cal(packet.data(), packet.size());
    crc = htole16(crc);
    packet.insert(packet.end(), (uint8_t*)&crc, (uint8_t*)&crc + sizeof(crc));

    // // 打印数据包（调试用）
    // print_hex(packet, "Generated Packet");

    return packet;
}


// 验证数据包
bool validate_packet(const uint8_t* data, size_t length) {
    if (length < sizeof(ProtocolHeader) + 2) return false; // 头部+CRC
    
    // 检查STX
    uint16_t stx;
    memcpy(&stx, data, 2);
    if (stx != STX) return false;
    
    // 检查CRC
    uint16_t received_crc;
    memcpy(&received_crc, data + length - 2, 2);  // 获取接收到的CRC值（最后两个字节）
    received_crc = le16toh(received_crc);  // 转换为主机字节序

    // 计算前length-2个字节的CRC
    uint16_t computed_crc = CRC16_cal(data, length - 2);
    
    // 比较接收到的CRC和计算的CRC
    return received_crc == computed_crc;
}

bool parse_packet(const uint8_t* data,
                  size_t length,
                  GimbalResponse& response,
                  std::string& error_msg) {
    response = GimbalResponse{};

    if (length < sizeof(ProtocolHeader) + 2) {
        error_msg = "Packet too short";
        return false;
    }

    if (!validate_packet(data, length)) {
        error_msg = "CRC or STX validation failed";
        return false;
    }

    ProtocolHeader header{};
    std::memcpy(&header, data, sizeof(header));

    uint16_t stx = le16toh(header.stx);
    if (stx != STX) {
        error_msg = "Invalid STX";
        return false;
    }

    uint16_t data_len = le16toh(header.data_len);
    size_t expected_len = sizeof(ProtocolHeader) + data_len + 2;

    if (length < expected_len) {
        error_msg = "Packet length shorter than declared data_len";
        return false;
    }

    response.ctrl = header.ctrl;
    response.cmd_id = header.cmd_id;
    response.seq = le16toh(header.seq);

    if (data_len > 0) {
        const uint8_t* payload_begin = data + sizeof(ProtocolHeader);
        response.data.assign(payload_begin, payload_begin + data_len);
    }

    return true;
}

/**
 * @brief 发送云台控制指令并接收响应
 * @param cmd_id 指令ID
 * @param control_data 控制数据（接收小端字节序数据，先用value_to_bytes函数转换）
 * @param response 输出参数，接收响应数据
 * @return GimbalStatus 状态码
 */
// GimbalStatus send_gimbal_command(int sockfd, sockaddr_in server_addr, uint8_t cmd_id,
//                                  const std::vector<uint8_t>& control_data,
//                                  GimbalResponse& response,
//                                  bool need_ack) {
//     // 构建数据包，传入need_ack
//     auto packet = build_packet(cmd_id, control_data.data(), control_data.size(),
//                                ++g_seq_number, need_ack);

//     // 发送数据
//     ssize_t sent = sendto(sockfd, packet.data(), packet.size(), 0,
//                           (sockaddr*)&server_addr, sizeof(server_addr));
//     if (sent < 0) {
//         perror("sendto failed");
//         return GIMBAL_SEND_ERROR;
//     }

//     // 如果不需要响应，直接返回成功
//     if (!need_ack) {
//         return GIMBAL_OK;
//     }

//     // 接收响应（原有逻辑）
//     uint8_t recv_buf[BUFFER_SIZE];
//     sockaddr_in recv_addr{};
//     socklen_t addr_len = sizeof(recv_addr);
//     ssize_t recv_len = recvfrom(sockfd, recv_buf, BUFFER_SIZE, 0,
//                                 (sockaddr*)&recv_addr, &addr_len);
//     if (recv_len < 0) {
//         perror("recvfrom failed");
//         return GIMBAL_RECV_ERROR;
//     }

//     // 验证和解析响应（原有代码）
//     if (!validate_packet(recv_buf, recv_len)) {
//         std::cerr << "Invalid packet received" << std::endl;
//         return GIMBAL_PROTOCOL_ERROR;
//     }

//     // 解析响应头和数据...
//     ProtocolHeader header;
//     memcpy(&header, recv_buf, sizeof(header));
//     response.cmd_id = header.cmd_id;
//     response.seq = le16toh(header.seq);
//     uint16_t data_len = le16toh(header.data_len);
//     if (data_len > 0) {
//         response.data.assign(recv_buf + sizeof(header),
//                              recv_buf + sizeof(header) + data_len);
//     }
//     return GIMBAL_OK;
// }

