# 归一化的比赛状态，由裁判系统适配器或仿真事件节点发布。
# 控制度为双方当前剩余值，同一量纲即可，决策层只比较大小。
uint8 PREPARATION=0
uint8 ACTIVE=1
uint8 FINISHED=2
uint8 CENTER_NEUTRAL=0
uint8 CENTER_OWN=1
uint8 CENTER_OPPONENT=2

uint8 phase
float32 remaining_seconds
float32 health_percent
uint16 ammo_remaining
float32 own_control
float32 opponent_control
uint8 center_owner
bool center_contested
