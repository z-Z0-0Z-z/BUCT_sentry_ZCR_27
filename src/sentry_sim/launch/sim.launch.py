#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写，参考 ROS 2 Humble 官方 gazebo_ros / nav2_bringup launch。
文件作用：
  一键启动完整仿真 + 导航：
    1) Gazebo 2027 3V3 场地
    2) 机器人、云台 ros2_control、Mid-360、IMU
    3) 云台指令适配器
    4) RViz
    5) 延时 include sentry_navigation 的 nav.launch.py
       （Nav2 + /scan 累积 + 生命周期启动 + 可选巡逻，仿真和真机共用）

用法：
  ros2 launch sentry_sim sim.launch.py
  ros2 launch sentry_sim sim.launch.py patrol:=true
  ros2 launch sentry_sim sim.launch.py gui:=false rviz:=false
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory,get_package_prefix #`libros2_livox.so` 装在`install/ros2_livox_simulation/lib/` ，这个目录不在 Gazebo 默认搜索路径里。不加这一步，Gazebo 启动时会报找不到插件，或者传感器静默不工作。
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # =========================================================================
    # 1. 路径（绝对路径）
    # =========================================================================
    sim_share = get_package_share_directory('sentry_sim')
    description_share = get_package_share_directory('sentry_description')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    navigation_share = get_package_share_directory('sentry_navigation')

    world_path = os.path.join(sim_share, 'worlds', 'rmul_2027.world')
    xacro_path = os.path.join(sim_share, 'urdf', 'sentry_sim.xacro')
    rviz_path = os.path.join(navigation_share, 'rviz', 'nav.rviz')

    # =========================================================================
    # 2
    # =========================================================================
    def make_robot_state_publisher(context):
        fixed_base = LaunchConfiguration('fixed_base').perform(context)
        robot_description = xacro.process_file(
            xacro_path,
            mappings={'fixed_base': fixed_base.strip().lower()}).toxml()
        robot_description = robot_description.replace(
            'package://sentry_description',
            'file://' + description_share,
        )
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
        )]

    robot_state_publisher = OpaqueFunction(function=make_robot_state_publisher)

    # =========================================================================
    # 4. Gazebo 环境变量
    # =========================================================================
    models_path = os.path.join(sim_share, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    gazebo_model_path = os.pathsep.join(
        [p for p in (models_path, '/usr/share/gazebo-11/models', existing_model_path) if p]
    )
    # =========================================================================
    # 4.1 Gazebo 插件搜索路径
    # 来源：Gazebo 11 的 GAZEBO_PLUGIN_PATH 环境变量
    # 作用：libros2_livox.so 装在 install/ros2_livox_simulation/lib 下，
    #       不把该目录加进来，Gazebo 加载传感器插件时会失败。
    # =========================================================================
    livox_prefix = get_package_prefix('ros2_livox_simulation')
    sim_prefix = get_package_prefix('sentry_sim')
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    # 本包自写的底盘插件装在install/sentry_sim/lib，
    # 不把该目录加进来，Gazebo会报找不到libgazebo_ros_planar_base.so
    gazebo_plugin_path = os.pathsep.join(
        [p for p in (
            os.path.join(sim_prefix, 'lib'),
            os.path.join(livox_prefix, 'lib'),
            existing_plugin_path) if p]
    )
    # =========================================================================
    # 5. Gazebo
    # =========================================================================
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_path,
        }.items(),
    )
    # =========================================================================
    # 7. 在 Gazebo 中生成机器人
    # 蓝方侧空地 (10.05, 3.20)，朝向 -X
    # =========================================================================
    spin_arg = DeclareLaunchArgument(
        'spin_gimbal', default_value='true',
        description='是否让大 yaw 连续旋转扫描',
    )

    fixed_base_arg = DeclareLaunchArgument(
        'fixed_base', default_value='false',
        description='是否钉住底盘并关闭底盘插件（FAST-LIO 自旋验证用）',
    )

    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='是否启动 RViz',
    )
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'sentry',
            '-x', '10.05',
            '-y', '0.50',
            '-z', '0.02',
            '-Y', '3.14159',
        ]
    )
    # =========================================================================
    # 9. 云台适配器：/cmd_gimbal -> /gimbal_controller/joint_trajectory
    # =========================================================================
    sim_gimbal_adapter = Node(
        package='sentry_sim',
        executable='sim_gimbal_adapter',
        name='sim_gimbal_adapter',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            # 大 yaw 由 gimbal_spin 连续驱动时，绝对角度消息不打断它
            'auto_spin_bigyaw': ParameterValue(
                LaunchConfiguration('spin_gimbal'), value_type=bool
            ),
        }],
    )

    gimbal_spin = Node(
        package='sentry_tools',
        executable='gimbal_spin',
        name='gimbal_spin',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'spin_speed': 3.0,
            'publish_rate': 10.0,
        }],
        condition=IfCondition(LaunchConfiguration('spin_gimbal')),
    )

    # =========================================================================
    # 共用导航（sentry_navigation）
    # 作用：Mid-360 点云累积 -> /sentry/scan。第 5 块在这里面继续加 Nav2。
    # 机器人生成后启动，保证 TF 和点云都已就绪。
    # =========================================================================
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_share, 'launch', 'nav.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items(),
    )

    def after_spawn(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError('Gazebo 生成 sentry 失败，退出码 %d' % event.returncode)
        return [sim_gimbal_adapter, gimbal_spin, navigation]

    spawn_handler = RegisterEventHandler(
        OnProcessExit(target_action=spawn_entity, on_exit=after_spawn))

    # =========================================================================
    # 10. RViz：导航调试视图
    # 说明：配置文件在 sentry_navigation/rviz/nav.rviz；
    #       rviz:=false 可以关掉。
    # =========================================================================
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_path],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        spin_arg,
        fixed_base_arg,
        rviz_arg,
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', gazebo_plugin_path),
        robot_state_publisher,
        gazebo,
        rviz,
        spawn_handler,
        spawn_entity,
    ])