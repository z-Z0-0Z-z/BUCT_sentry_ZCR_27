# 来源：公用消息接口，仿真/真机共用
# 作用：上层只发云台目标角度或速度，不关心底层是 Gazebo 还是串口
# 单位：角度 rad，角速度 rad/s

# 绝对角度模式：使用 big_yaw / small_yaw / pitch
uint8 MODE_ABSOLUTE=0
# 速度模式：使用 big_yaw_rate / small_yaw_rate / pitch_rate
uint8 MODE_RATE=1

float32 big_yaw            # 大 yaw 目标角
float32 small_yaw      # 小 yaw 目标角
float32 pitch          # pitch 目标角

uint8 mode             # 0=绝对角度，1=速度

float32 big_yaw_rate   # 大 yaw 角速度，mode=1 时使用
float32 small_yaw_rate # 小 yaw 角速度，mode=1 时使用
float32 pitch_rate     # pitch 角速度，mode=1 时使用