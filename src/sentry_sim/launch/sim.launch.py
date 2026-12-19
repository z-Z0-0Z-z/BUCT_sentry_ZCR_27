#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
文件来源：本项目编写，参考 ROS 2 Humble 官方 gazebo_ros / nav2_bringup launch。
文件作用：
  一键启动仿真：
    1) Gazebo 2027 3V3 场地
    2) 机器人、云台速度电机、Mid-360 雷达、IMU
    3) 云台适配器 + 大 yaw 连续旋转（gimbal_spin）
    4) RViz
    5) 机器人生成成功后 include sentry_navigation 的 nav.launch.py
       （当前只有 Mid-360 点云累积 -> /sentry/scan；第 5 块再加 Nav2）
  所有 ROS 节点、TF、RViz 统一放在 /sentry 命名空间（北极熊方案）。

用法：
  ros2 launch sentry_sim sim.launch.py
  ros2 launch sentry_sim sim.launch.py rviz:=false
  ros2 launch sentry_sim sim.launch.py spin_gimbal:=false
  ros2 launch sentry_sim sim.launch.py fixed_base:=true
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # =========================================================================
    # 1. 路径
    # =========================================================================
    sim_share = get_package_share_directory('sentry_sim')
    description_share = get_package_share_directory('sentry_description')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')
    navigation_share = get_package_share_directory('sentry_navigation')

    world_path = os.path.join(sim_share, 'worlds', 'rmul_2027.world')
    xacro_path = os.path.join(sim_share, 'urdf', 'sentry_sim.xacro')
    rviz_path = os.path.join(navigation_share, 'rviz', 'nav.rviz')

    # =========================================================================
    # 2. 启动参数
    #    这些参数由 ros2 launch 命令行传入，generate_launch_description
    #    执行时还拿不到真实值，所以后面 xacro 展开要用 OpaqueFunction 延迟。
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

    # =========================================================================
    # 3. 机器人描述（robot_state_publisher）
    #    作用：把 xacro 展开成 URDF 字符串，发布 /sentry/robot_description
    #          和 /sentry/tf、/sentry/tf_static，并订阅 /sentry/joint_states。
    #    为什么用 OpaqueFunction：
    #      fixed_base 是 launch 参数，运行时才求值；而 xacro 必须在构造
    #      robot_state_publisher 之前展开，所以把展开动作推迟到执行阶段。
    #    为什么把 package:// 换成 file://：
    #      Gazebo 11 不解析 package://，遇到会静默跳过模型级插件。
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
    # 4.1 模型搜索路径：场地模型 model://rmul_2027 在本包 models 目录下
    models_path = os.path.join(sim_share, 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    gazebo_model_path = os.pathsep.join(
        [p for p in (models_path, '/usr/share/gazebo-11/models', existing_model_path) if p]
    )

    # 4.2 插件搜索路径（GAZEBO_PLUGIN_PATH）
    #     本包自写的底盘插件、云台速度电机插件装在 install/sentry_sim/lib；
    #     libros2_livox.so 装在 install/ros2_livox_simulation/lib。
    #     不把这两个目录加进来，Gazebo 加载插件时会失败或传感器静默不工作。
    livox_prefix = get_package_prefix('ros2_livox_simulation')
    sim_prefix = get_package_prefix('sentry_sim')
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    gazebo_plugin_path = os.pathsep.join(
        [p for p in (
            os.path.join(sim_prefix, 'lib'),
            os.path.join(livox_prefix, 'lib'),
            existing_plugin_path) if p]
    )

    # =========================================================================
    # 5. Gazebo 启动
    #    说明：gazebo.launch.py 启动的是 gzserver / gzclient 普通进程，
    #          不是 ROS 节点，所以不放进下面的 sentry_group。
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
    # 6. 在 Gazebo 中生成机器人
    #    蓝方侧空地 (10.05, 0.50)，朝向 -X（yaw = 3.14159）
    #    说明：-topic robot_description 是相对名，节点在 /sentry 下，
    #          实际订阅 /sentry/robot_description，和 robot_state_publisher 对上。
    # =========================================================================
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
    # 7. 云台控制节点
    #    7.1 sim_gimbal_adapter：订阅 /sentry/cmd_gimbal 和 /sentry/joint_states，
    #        把目标角度 / 角速度折算成三个关节的目标角速度，发给
    #        /sentry/gimbal_controller/{bigyaw,smallyaw,pitch}_velocity，
    #        由云台速度电机插件驱动。
    #    7.2 gimbal_spin：以 3 rad/s 连续转大 yaw，扫开 Mid-360 的遮挡扇区，
    #        受 spin_gimbal 参数控制。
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
    # 8. 共用导航（sentry_navigation）
    #    作用：Mid-360 点云累积 -> /sentry/scan；第 5 块在这里面继续加 Nav2。
    #    说明：nav.launch.py 内部自己 PushRosNamespace('sentry')，
    #          所以这里直接 include，不要套进 sentry_group，否则变成 /sentry/sentry。
    #    注意：这个 include 在 after_spawn 里才真正执行（机器人生成成功后启动）。
    # =========================================================================
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_share, 'launch', 'nav.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items(),
    )

    # =========================================================================
    # 9. 机器人生成成功后的回调
    #    作用：spawn_entity 退出时触发；成功才启动云台节点和导航。
    #    为什么这里再开一个 GroupAction：
    #      事件回调返回的动作不在主 sentry_group 的作用域里，
    #      所以 sim_gimbal_adapter、gimbal_spin 要自己再包一层命名空间和 TF 重映射。
    #    为什么 navigation 单独返回：
    #      它自己管理命名空间，不能再套 PushRosNamespace。
    # =========================================================================
    def after_spawn(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError('Gazebo 生成 sentry 失败，退出码 %d' % event.returncode)
        return [
            GroupAction([
                PushRosNamespace(namespace='sentry'),
                SetRemap('/tf', 'tf'),
                SetRemap('/tf_static', 'tf_static'),
                sim_gimbal_adapter,
                gimbal_spin,
            ]),
            navigation,
        ]

    spawn_handler = RegisterEventHandler(
        OnProcessExit(target_action=spawn_entity, on_exit=after_spawn))

    # =========================================================================
    # 10. RViz：导航调试视图
    #     配置文件在 sentry_navigation/rviz/nav.rviz；rviz:=false 可以关掉。
    #     节点定义在这里，实际在下面 sentry_group 里启动（/sentry 命名空间）。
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

    # =========================================================================
    # 11. 统一命名空间：主节点组
    #     来源：SMBU-PolarBear（北极熊）pb_rm_simulation 的写法。
    #     GroupAction 的作用域内：
    #       PushRosNamespace('sentry')：节点都变成 /sentry/xxx；
    #       SetRemap('/tf','tf')、SetRemap('/tf_static','tf_static')：
    #         tf2 默认的绝对话题 /tf、/tf_static 改成相对名，
    #         跟着命名空间走，最终是 /sentry/tf、/sentry/tf_static。
    #     这里放 robot_state_publisher、spawn_entity、rviz 三个：
    #       - robot_state_publisher 发 TF 和 robot_description；
    #       - spawn_entity 要订阅 /sentry/robot_description；
    #       - rviz2 要监听 /sentry/tf。
    #     gazebo 是普通进程，navigation 自己管命名空间，都不放进来。
    # =========================================================================
    sentry_group = GroupAction([
        PushRosNamespace(namespace='sentry'),
        SetRemap('/tf', 'tf'),
        SetRemap('/tf_static', 'tf_static'),
        robot_state_publisher,
        spawn_entity,
        rviz,
    ])

    # =========================================================================
    # 12. 组装
    #     spawn_handler 放在 gazebo / sentry_group 之前，
    #     保证 spawn_entity 退出前事件监听已经注册好。
    # =========================================================================
    return LaunchDescription([
        spin_arg,
        fixed_base_arg,
        rviz_arg,
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', gazebo_plugin_path),
        spawn_handler,
        gazebo,
        sentry_group,
    ])
