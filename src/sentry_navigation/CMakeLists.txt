# 来源：ROS 2 官方 ament_cmake 模板
# 作用：安装 launch 目录和 Python 节点
cmake_minimum_required(VERSION 3.8)
project(sentry_navigation)

find_package(ament_cmake REQUIRED)

# launch：仿真/真机共用的导航启动
# rviz：RViz 显示配置
install(
  DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

# 把 Python 脚本装成可执行节点，装完名字叫 mid360_scan_accumulator
install(PROGRAMS scripts/mid360_scan_accumulator.py
  DESTINATION lib/${PROJECT_NAME} RENAME mid360_scan_accumulator)

ament_package()