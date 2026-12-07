#ifndef CAMERA_COMMAND_HPP
#define CAMERA_COMMAND_HPP

#define BUFFER_SIZE 1024
#define STX 0x6655

#include <stdint.h>
#include <vector>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <endian.h>
#include <string>
#include <iostream>
#include <cstring>   // for memcpy, strerror
#include <cerrno>    // for errno
#include <iomanip>   // for std::setw, std::setfill, std::hex, std::dec
#include <cstdint>   // 可选，确保uint8_t等可用
#include <type_traits>

#pragma pack(push, 1)
struct ProtocolHeader {
    uint16_t stx = STX;
    uint8_t ctrl;
    uint16_t data_len;
    uint16_t seq;
    uint8_t cmd_id;
};
#pragma pack(pop)

enum GimbalStatus {
    GIMBAL_OK = 0,
    GIMBAL_SEND_ERROR,
    GIMBAL_RECV_ERROR,
    GIMBAL_TIMEOUT,
    GIMBAL_PROTOCOL_ERROR,
    GIMBAL_CRC_ERROR,
    GIMBAL_ACK_MISMATCH,
    GIMBAL_INVALID_RESPONSE
};

struct GimbalResponse {
    uint8_t cmd_id = 0;
    uint16_t seq = 0;
    uint8_t ctrl = 0;
    std::vector<uint8_t> data;
};

uint16_t CRC16_cal(const uint8_t *ptr, uint32_t len);

std::vector<uint8_t> build_packet(uint8_t cmd_id, const uint8_t* data, uint16_t data_len,
                                  uint16_t seq = 0, bool need_ack = false);

bool validate_packet(const uint8_t* data, size_t length);

bool parse_packet(const uint8_t* data,
                  size_t length,
                  GimbalResponse& response,
                  std::string& error_msg);

inline bool packet_is_ack(uint8_t ctrl) {
    return (ctrl & 0x02) != 0;
}                 
                  
GimbalStatus send_gimbal_command(int sockfd, sockaddr_in server_addr, uint8_t cmd_id,
                                 const std::vector<uint8_t>& control_data,
                                 GimbalResponse& response,
                                 bool need_ack = true);

//主机字节序转换为小端字节序
template <typename T>
std::vector<uint8_t> value_to_bytes(T value) {
    std::vector<uint8_t> bytes(sizeof(T));  // 创建一个足够大小的字节数组

    // 对于 8 位数据类型（int8_t, uint8_t）
    if constexpr (std::is_same<T, int8_t>::value || std::is_same<T, uint8_t>::value) {
        bytes[0] = static_cast<uint8_t>(value);  // 直接存储为一个字节
    }
    // 对于 16 位数据类型（int16_t, uint16_t）
    else if constexpr (std::is_same<T, int16_t>::value || std::is_same<T, uint16_t>::value) {
        uint16_t value_16 = static_cast<uint16_t>(value);
        value_16 = htole16(value_16);  // 转换为小端字节序
        std::memcpy(bytes.data(), &value_16, sizeof(value_16));  // 将转换后的字节拷贝到 vector
    }
    // 对于 32 位数据类型（int32_t, uint32_t）
    else if constexpr (std::is_same<T, int32_t>::value || std::is_same<T, uint32_t>::value) {
        uint32_t value_32 = static_cast<uint32_t>(value);
        value_32 = htole32(value_32);  // 转换为小端字节序
        std::memcpy(bytes.data(), &value_32, sizeof(value_32));  // 将转换后的字节拷贝到 vector
    }
    // 对于 64 位数据类型（int64_t, uint64_t）
    else if constexpr (std::is_same<T, int64_t>::value || std::is_same<T, uint64_t>::value) {
        uint64_t value_64 = static_cast<uint64_t>(value);
        value_64 = htole64(value_64);  // 转换为小端字节序
        std::memcpy(bytes.data(), &value_64, sizeof(value_64));  // 将转换后的字节拷贝到 vector
    }
    // 对于浮点数类型（float）
    else if constexpr (std::is_same<T, float>::value) {
        uint32_t temp;
        std::memcpy(&temp, &value, sizeof(temp));  // 将浮点数转为32位整数
        temp = htole32(temp);  // 转换为小端字节序
        std::memcpy(bytes.data(), &temp, sizeof(temp));  // 将转换后的字节拷贝到 vector
    }

    return bytes;
}

// 小端字节序转换为主机字节序
template <typename T>
T bytes_to_value(const std::vector<uint8_t>& bytes) {
    T value;
    if constexpr (std::is_same<T, int8_t>::value || std::is_same<T, uint8_t>::value) {
        value = static_cast<T>(bytes[0]);
    }
    // 16 位数据类型（int16_t, uint16_t）
    else if constexpr (std::is_same<T, int16_t>::value || std::is_same<T, uint16_t>::value) {
        uint16_t value_16;
        std::memcpy(&value_16, bytes.data(), sizeof(value_16));
        value = static_cast<T>(le16toh(value_16));  // 小端转主机字节序
    }
    // 32 位数据类型（int32_t, uint32_t）
    else if constexpr (std::is_same<T, int32_t>::value || std::is_same<T, uint32_t>::value) {
        uint32_t value_32;
        std::memcpy(&value_32, bytes.data(), sizeof(value_32));
        value = static_cast<T>(le32toh(value_32));  // 小端转主机字节序
    }
    // 64 位数据类型（int64_t, uint64_t）
    else if constexpr (std::is_same<T, int64_t>::value || std::is_same<T, uint64_t>::value) {
        uint64_t value_64;
        std::memcpy(&value_64, bytes.data(), sizeof(value_64));
        value = static_cast<T>(le64toh(value_64));  // 小端转主机字节序
    }
    // 浮点数类型（float）
    else if constexpr (std::is_same<T, float>::value) {
        uint32_t temp;
        std::memcpy(&temp, bytes.data(), sizeof(temp));
        temp = le32toh(temp);  // 小端转主机字节序
        std::memcpy(&value, &temp, sizeof(value));
    }
    return value;
}


#endif