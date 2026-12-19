# =============================================================================
# 来源：ROS 2 官方 ament_cmake 模板
# 作用：把 sentry_navigation 的资源目录和 Python 节点安装到 install/ 下，
#       这样 ros2 launch / ros2 run 才能找到它们。
# =============================================================================
cmake_minimum_required(VERSION 3.8)
project(sentry_navigation)

find_package(ament_cmake REQUIRED)

# 把整个目录原样复制到 install/sentry_navigation/share/sentry_navigation/ 下：
#   config：Nav2 参数表 nav2_params.yaml
#   maps：  比赛栅格地图 rmul_2027.pgm + rmul_2027.yaml
#   launch：仿真/真机共用的导航启动 nav.launch.py
#   rviz：  RViz 显示配置 nav.rviz
install(
  DIRECTORY launch rviz config maps
  DESTINATION share/${PROJECT_NAME}
)

# 把 Python 脚本装成可执行节点（去掉 .py，ros2 run 才能按名字找到）：
#   mid360_scan_accumulator：Mid-360 点云多帧累积 -> /sentry/scan
#   nav2_start：           手动按顺序激活 Nav2 生命周期
#   sentry_patrol：        四航点巡逻决策树
install(PROGRAMS scripts/mid360_scan_accumulator.py
        DESTINATION lib/${PROJECT_NAME} RENAME mid360_scan_accumulator)
install(PROGRAMS scripts/nav2_start.py
        DESTINATION lib/${PROJECT_NAME} RENAME nav2_start)
install(PROGRAMS scripts/sentry_patrol.py
        DESTINATION lib/${PROJECT_NAME} RENAME sentry_patrol)

ament_package()
