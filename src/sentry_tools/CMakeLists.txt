cmake_minimum_required(VERSION 3.8)
project(sentry_tools)

find_package(ament_cmake REQUIRED)

#注意注意 PROGRAMS + 指向文件 + lib
install(PROGRAMS
  scripts/keyboard_control.py
  DESTINATION lib/${PROJECT_NAME}
)

# 大 yaw 连续旋转：只发 /sentry/cmd_gimbal
install(PROGRAMS scripts/gimbal_spin.py
        DESTINATION lib/${PROJECT_NAME} RENAME gimbal_spin)

ament_package()
