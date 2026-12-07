#ifndef SIYI_SDK_DEFS_HPP
#define SIYI_SDK_DEFS_HPP

#include <cstdint>

namespace siyi {

enum class CmdId : uint8_t {
    Heartbeat              = 0x00,
    RequestFirmwareVersion = 0x01,
    RequestHardwareId      = 0x02,

    AutoFocus              = 0x04,
    ManualZoom             = 0x05,
    ManualFocus            = 0x06,

    GimbalRotate           = 0x07,
    GimbalCenter           = 0x08,

    RequestSystemInfo      = 0x0A,
    FunctionFeedback       = 0x0B,
    FunctionControl        = 0x0C,

    RequestAttitude        = 0x0D,
    SetAttitude            = 0x0E,

    AbsoluteZoom           = 0x0F,

    RequestVideoMode       = 0x10,
    SetVideoMode           = 0x11,

    // ZT6 / ZT30 temperature commands.
    ThermalPointTemp       = 0x12,
    ThermalAreaTemp        = 0x13,
    ThermalGlobalTemp      = 0x14,

    RequestMaxZoom         = 0x16,
    RequestCurrentZoom     = 0x18,
    RequestCurrentMode     = 0x19,

    RequestThermalPalette  = 0x1A,
    SetThermalPalette      = 0x1B,

    RequestEncodingParams  = 0x20,
    SetEncodingParams      = 0x21,

    SetDataStreamFrequency = 0x25,

    SetSystemTime          = 0x30,
    RequestSystemTime      = 0x40,

    FormatStorage          = 0x48,

    ThermalShutterUpdate   = 0x4F,

    SoftReboot             = 0x80,
    GetCameraIp            = 0x81,
    SetCameraIp            = 0x82
};

enum class FunctionType : uint8_t {
    Photo          = 0,
    HdrSwitch      = 1,
    RecordToggle   = 2,
    LockMode       = 3,
    FollowMode     = 4,
    FpvMode        = 5,
    HdmiOutput     = 6,
    CvbsOutput     = 7,
    VideoOutputOff = 8,
    Downward       = 9,
    ZoomLinkage    = 10
};

enum class RecordStatus : uint8_t {
    Stopped        = 0,
    Recording      = 1,
    NoTfCard       = 2,
    TfCardDataLost = 3
};

enum class MotionMode : uint8_t {
    Lock   = 0,
    Follow = 1,
    Fpv    = 2
};

enum class ProductCode : uint8_t {
    ZR10   = 0x6B,
    A8Mini = 0x73,
    A2Mini = 0x75,
    ZR30   = 0x78,
    ZT30   = 0x7A,
    ZT6    = 0x82
};

inline uint8_t u8(CmdId v) {
    return static_cast<uint8_t>(v);
}

inline uint8_t u8(FunctionType v) {
    return static_cast<uint8_t>(v);
}

inline uint8_t u8(RecordStatus v) {
    return static_cast<uint8_t>(v);
}

inline uint8_t u8(MotionMode v) {
    return static_cast<uint8_t>(v);
}

inline uint8_t u8(ProductCode v) {
    return static_cast<uint8_t>(v);
}

}  // namespace siyi

#endif