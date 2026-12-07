std_msgs/Header header

# 控制模式
uint8 MODE_SPEED=0
uint8 MODE_ANGLE=1

uint8 mode
int8 yaw_speed          # 速度模式：偏航速度（-100~100）
int8 pitch_speed        # 速度模式：俯仰速度（-100~100）
float32 yaw_angle       # 角度模式：目标偏航角（度）
float32 pitch_angle     # 角度模式：目标俯仰角（度）