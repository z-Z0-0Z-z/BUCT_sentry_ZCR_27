# 来源：ROS 2 官方 rosidl 消息生成模板
# 作用：把云台指令和比赛状态消息编译成 C++/Python 消息代码
cmake_minimum_required(VERSION 3.8)
project(sentry_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(
    ${PROJECT_NAME}
    "msg/GimbalCmd.msg"
    "msg/MatchState.msg"
)

ament_package()
