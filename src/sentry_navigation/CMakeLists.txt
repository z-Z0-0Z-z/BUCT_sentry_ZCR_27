# 来源：ROS 2 官方 ament_cmake 模板
# 作用：把 Python 脚本装成可执行节点，装完名字叫 mid360_scan_accumulator
cmake_minimum_required(VERSION 3.8)
project(sentry_navigation)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/mid360_scan_accumulator.py
  DESTINATION lib/${PROJECT_NAME} RENAME mid360_scan_accumulator)

ament_package()
