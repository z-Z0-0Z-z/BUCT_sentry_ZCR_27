#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 【属于仿真总入口】一键启动 Gazebo、机器人、云台、LIO 里程计和 Nav2 导航，是整个仿真的启动入口。
# 把“Gazebo 真值定位”换成“FAST-LIO 定位”，并让云台等 LIO 出第一帧后再转。
"""
文件来源：本项目编写，参考 ROS 2 Humble 官方 gazebo_ros / nav2_bringup launch。
文件作用：
  一键启动仿真：
    1) Gazebo 2027 3V3 场地
    2) 机器人、云台速度电机、Mid-360 雷达、IMU
    3) 云台适配器 + 大 yaw 连续旋转（gimbal_spin，等 LIO 出第一帧后自动开始）
    4) RViz
    5) 机器人生成成功后 include sentry_navigation 的 fastlio.launch.py
       （FAST-LIO + lio_odom_bridge，仿真唯一的 /sentry/odom 和 TF 来源）
    6) 机器人生成成功后 include sentry_navigation 的 nav.launch.py
       （Nav2 + Mid-360 点云累积 -> /sentry/scan + 生命周期启动 + 可选巡逻）
  所有 ROS 节点、TF、RViz 统一放在 /sentry 命名空间（北极熊方案）。

  说明：仿真已不使用 Gazebo 真值里程计 —— 底盘插件只驱动不发布 odom/TF，
  map->odom、odom->base_link 都由 lio_odom_bridge 发布。

用法：
  ros2 launch sentry_sim sim.launch.py
  ros2 launch sentry_sim sim.launch.py rviz:=false
  ros2 launch sentry_sim sim.launch.py spin_gimbal:=false
  ros2 launch sentry_sim sim.launch.py patrol:=true
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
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
    # =========================================================================
    spin_arg = DeclareLaunchArgument(
        'spin_gimbal', default_value='true',
        description='是否让大 yaw 连续旋转扫描（等 LIO 出第一帧后自动开始）',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='是否启动 RViz',
    )
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='是否启动 Gazebo 客户端；无界面测试可关闭',
    )
    patrol_arg = DeclareLaunchArgument(
        'patrol', default_value='false',
        description='是否启动哨兵比赛决策树',
    )
    simulate_match_arg = DeclareLaunchArgument(
        'simulate_match', default_value='true',
        description='是否自动模拟比赛状态，关闭后可手动发布比赛状态',
    )
    match_sim_params_arg = DeclareLaunchArgument(
        'match_sim_params_file',
        default_value=os.path.join(navigation_share, 'config', 'match_sim_params.yaml'),
    )

    # =========================================================================
    # 3. 机器人描述（robot_state_publisher）
    #    作用：把 xacro 展开成 URDF 字符串，发布 /sentry/robot_description
    #          和 /sentry/tf、/sentry/tf_static，并订阅 /sentry/joint_states。
    #    为什么把 package:// 换成 file://：
    #      Gazebo 11 不解析 package://，遇到会静默跳过模型级插件。
    # =========================================================================
    robot_description = xacro.process_file(xacro_path).toxml()
    robot_description = robot_description.replace(
        'package://sentry_description',
        'file://' + description_share,
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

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
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )

    # =========================================================================
    # 6. 在 Gazebo 中生成机器人
    #    蓝方侧空地 (10.05, 0.50)，朝向 -X（yaw = 3.14159）
    #    说明：-topic robot_description 是相对名，节点在 /sentry 下，
    #          实际订阅 /sentry/robot_description，和 robot_state_publisher 对上。
    #          这个出生位姿必须和 lio_bridge_sim.yaml 的 initial_x/y/z/yaw 一致。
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
            # 中央铺装最高 10mm，底盘高度 12mm 可跨过铺装；
            # 洞顶净空约 1.5mm，由平面底盘插件严格保持高度和水平。
            '-z', '0.012',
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
    #        wait_for_odom=True：先等 /sentry/odom 出现（LIO 出第一帧）再转，
    #        因为 FAST-LIO 初始化要求静止。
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
            'wait_for_odom': True,       # 等 LIO 出第一帧后再转
            'odom_topic': '/sentry/odom',
            'start_delay': 1.0,          # 收到第一帧后再等 1 秒，让 LIO 稳定
        }],
        condition=IfCondition(LaunchConfiguration('spin_gimbal')),
    )

    # =========================================================================
    # 8. FAST-LIO 定位（仿真唯一的 odom / TF 来源）
    #    作用：启动 fast_lio + lio_odom_bridge：
    #          lio_odom_bridge 发布 /sentry/odom、odom -> base_link、
    #          map -> odom（按 lio_bridge_sim.yaml 的出生位姿）。
    #    说明：fastlio.launch.py 内部自己 PushRosNamespace('sentry')，
    #          所以这里直接 include，不要套进 sentry_group，否则变成 /sentry/sentry。
    #    注意：这个 include 在 after_spawn 里才真正执行（机器人生成成功后启动）。
    # =========================================================================
    fastlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_share, 'launch', 'fastlio.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
        }.items(),
    )

    # =========================================================================
    # 9. 共用导航（sentry_navigation）
    #    作用：Nav2 + Mid-360 点云累积 -> /sentry/scan + 生命周期启动 + 可选巡逻。
    #    说明：nav.launch.py 内部自己 PushRosNamespace('sentry')，
    #          所以这里直接 include，不要套进 sentry_group，否则变成 /sentry/sentry。
    #    注意：这个 include 在 after_spawn 里才真正执行（机器人生成成功后启动）。
    # =========================================================================
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(navigation_share, 'launch', 'nav.launch.py')
        ),
        launch_arguments={
            # 仿真里所有节点都用 Gazebo 的 /clock
            'use_sim_time': 'true',
            # patrol:=true 时启动比赛决策树，仿真默认提供比赛事件。
            'patrol': LaunchConfiguration('patrol'),
            'simulate_match': LaunchConfiguration('simulate_match'),
            'match_sim_params_file': LaunchConfiguration('match_sim_params_file'),
        }.items(),
    )

    # =========================================================================
    # 10. 机器人生成成功后的回调
    #     作用：spawn_entity 退出时触发；成功才启动云台节点、LIO 和导航。
    #     为什么这里再开一个 GroupAction：
    #       事件回调返回的动作不在主 sentry_group 的作用域里，
    #       所以 sim_gimbal_adapter、gimbal_spin 要自己再包一层命名空间和 TF 重映射。
    #     为什么 fastlio / navigation 单独返回：
    #       它们自己管理命名空间，不能再套 PushRosNamespace。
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
            fastlio,
            navigation,
        ]

    spawn_handler = RegisterEventHandler(
        OnProcessExit(target_action=spawn_entity, on_exit=after_spawn))

    # =========================================================================
    # 11. RViz：导航调试视图
    #      配置文件在 sentry_navigation/rviz/nav.rviz；rviz:=false 可以关掉。
    #      节点定义在这里，实际在下面 sentry_group 里启动（/sentry 命名空间）。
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
    # 12. 统一命名空间：主节点组
    #      来源：SMBU-PolarBear（北极熊）pb_rm_simulation 的写法。
    #      GroupAction 的作用域内：
    #        PushRosNamespace('sentry')：节点都变成 /sentry/xxx；
    #        SetRemap('/tf','tf')、SetRemap('/tf_static','tf_static')：
    #          tf2 默认的绝对话题 /tf、/tf_static 改成相对名，
    #          跟着命名空间走，最终是 /sentry/tf、/sentry/tf_static。
    #      这里放 robot_state_publisher、spawn_entity、rviz 三个：
    #        - robot_state_publisher 发 TF 和 robot_description；
    #        - spawn_entity 要订阅 /sentry/robot_description；
    #        - rviz2 要监听 /sentry/tf。
    #      gazebo 是普通进程，fastlio / navigation 自己管命名空间，都不放进来。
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
    # 13. 组装
    #      spawn_handler 放在 gazebo / sentry_group 之前，
    #      保证 spawn_entity 退出前事件监听已经注册好。
    # =========================================================================
    return LaunchDescription([
        spin_arg,
        rviz_arg,
        gui_arg,
        patrol_arg,
        simulate_match_arg,
        match_sim_params_arg,
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', gazebo_plugin_path),
        spawn_handler,
        gazebo,
        sentry_group,
    ])
