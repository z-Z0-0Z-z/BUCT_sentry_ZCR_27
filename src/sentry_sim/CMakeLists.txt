cmake_minimum_required(VERSION 3.8)
project(sentry_sim)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)

# 仿真底盘插件：只驱动 base_link，不重置云台关节速度。
# 作用与参数见 src/my_gazebo_ros_planar_move.cpp 文件头注释。
include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

add_library(my_gazebo_ros_planar_move SHARED src/my_gazebo_ros_planar_move.cpp)
ament_target_dependencies(my_gazebo_ros_planar_move
  rclcpp gazebo_ros geometry_msgs nav_msgs tf2_ros)

# 云台速度电机插件：三个关节各挂一个实例。
# 作用与参数见 src/my_gazebo_ros_joint_velocity.cpp 文件头注释。
add_library(my_gazebo_ros_joint_velocity SHARED src/my_gazebo_ros_joint_velocity.cpp)
ament_target_dependencies(my_gazebo_ros_joint_velocity rclcpp gazebo_ros std_msgs)

#TARGETS是编译产物（.so、可执行文件）用在C++ 插件、C++ 节点
install(TARGETS my_gazebo_ros_planar_move my_gazebo_ros_joint_velocity
        DESTINATION lib)

install(
  DIRECTORY urdf worlds models launch 
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/sim_gimbal_adapter.py
  DESTINATION lib/${PROJECT_NAME} RENAME sim_gimbal_adapter
)

ament_package()

