std_msgs/Header header

# 设备标识
uint8 device_id

# 运动类型
uint8 MOTION_NONE=0
uint8 MOTION_SPEED=1
uint8 MOTION_POSITION=2
uint8 motion_type

# 运动参数
float32 yaw
float32 pitch
float32 roll

# 控制命令
uint8 CMD_NONE=0
uint8 CMD_TAKE_PHOTO=1
uint8 CMD_START_RECORD=2
uint8 CMD_STOP_RECORD=3
# 变倍命令未实现
uint8 CMD_ZOOM_IN=4
uint8 CMD_ZOOM_OUT=5

uint8 control_cmd
float32 control_param