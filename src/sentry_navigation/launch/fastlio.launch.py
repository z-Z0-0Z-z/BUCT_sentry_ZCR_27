#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 【属于 LIO 启动】启动 fast_lio 和 lio_odom_bridge，为全车提供 odom->base_link 里程计，并按出生位姿发布静态 map->odom。
"""
文件作用：
  只启动 FAST-LIO 本体和云台补偿翻译官，仿真和真机共用：
    订阅 /sentry/livox/lidar（CustomMsg）和 /sentry/livox/imu
    发布 /sentry/Odometry、/sentry/cloud_registered、/sentry/path
    广播 camera_init -> body 的 TF（/sentry/tf）
    lio_odom_bridge 再把它换算成 /sentry/odom 和 odom -> base_link，
    并按出生位姿发布一次 map -> odom（/sentry/tf_static）
  不启动 Nav2。

用法：
  ros2 launch sentry_navigation fastlio.launch.py use_sim_time:=true
  ros2 launch sentry_navigation fastlio.launch.py use_sim_time:=false \
      config_file:=/path/to/fastlio_mid360_real.yaml
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def make_nodes(context):
    """launch 参数求值后才会执行这里，负责校验参数、拼出两个节点。"""
    # 本包安装目录，用来找默认的仿真配置
    nav = get_package_share_directory('sentry_navigation')
    # 仿真标志：true 表示用 Gazebo 的 /clock，并用自带仿真参数
    simulated = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    # 用户显式传入的 fast_lio 参数文件和翻译官参数文件（默认为空）
    config = LaunchConfiguration('config_file').perform(context)
    bridge = LaunchConfiguration('bridge_params_file').perform(context)

    # 仿真默认用自带的仿真参数；真机必须显式给标定文件
    if not config:
        if not simulated:
            raise RuntimeError('真机 FAST-LIO 必须通过 config_file 显式提供 IMU-LiDAR 标定参数')
        config = os.path.join(nav, 'config', 'fastlio_mid360_sim.yaml')
    # 仿真默认加载 lio_bridge_sim.yaml（含出生位姿，用来发 map -> odom）
    if not bridge and simulated:
        bridge = os.path.join(nav, 'config', 'lio_bridge_sim.yaml')

    # 读 fastlio 参数：做启动前检查，并把 IMU-LiDAR 外参同步给翻译官
    with open(config, encoding='utf-8') as handle:
        params = yaml.safe_load(handle)['/**']['ros__parameters']
    mapping = params['mapping']
    # 翻译官要求外参固定，才能用同一套外参把 body 换成底盘
    if mapping['extrinsic_est_en']:
        raise ValueError('当前底盘补偿要求固定外参：extrinsic_est_en 必须为 false')
    # 仿真雷达发的是 CustomMsg，只有 lidar_type==1 才会订阅 CustomMsg
    if params['preprocess']['lidar_type'] != 1:
        raise ValueError('当前接口要求 CustomMsg，lidar_type 必须为 1')
    # 入口话题必须和 /sentry 命名空间下的雷达/IMU 对上
    if (params['common']['lid_topic'] != '/sentry/livox/lidar'
            or params['common']['imu_topic'] != '/sentry/livox/imu'):
        raise ValueError('雷达入口要求 /sentry/livox/lidar 与 /sentry/livox/imu')
    # 导航和点云累积需要 cloud_registered；真机还需要稠密点云
    publish = params['publish']
    if not publish['scan_publish_en'] or (not simulated and not publish['dense_publish_en']):
        raise ValueError('导航需要 scan_publish_en=true；真机还需 dense_publish_en=true')

    # 把 fastlio 里的 IMU-LiDAR 外参转给翻译官，保证两边用的是同一套外参
    conversion = {
        'use_sim_time': simulated,
        'lidar_to_imu_translation': mapping['extrinsic_T'],
        'lidar_to_imu_rotation': mapping['extrinsic_R'],
    }
    # 没给真机 map->odom 来源时保持缺失，由定位模块负责
    bridge_parameters = [bridge] if bridge else [{'map_frame': ''}]

    # -------------------------------------------------------------------------
    # 节点 1：FAST-LIO 本体
    #   输入：lid_topic / imu_topic（来自上面的 yaml，已在 /sentry 下）
    #   输出：/sentry/Odometry、/sentry/path、/sentry/cloud_registered 等
    #   TF  ：camera_init -> body，由组里的 SetRemap('/tf','tf') 发到 /sentry/tf
    # -------------------------------------------------------------------------
    fast_lio = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fastlio_mapping',
        output='screen',
        parameters=[config, {'use_sim_time': simulated}],
        # fast_lio 源码里写死了绝对话题名 /Odometry、/path 等；
        # 改成相对名后跟着 /sentry 命名空间走，变成 /sentry/Odometry 等。
        remappings=[
            ('/Odometry', 'Odometry'),
            ('/path', 'path'),
            ('/cloud_registered', 'cloud_registered'),
            ('/cloud_registered_body', 'cloud_registered_body'),
            ('/cloud_effected', 'cloud_effected'),
            ('/Laser_map', 'Laser_map'),
        ],
    )

    # -------------------------------------------------------------------------
    # 节点 2：云台补偿翻译官
    #   输入：/sentry/Odometry + TF base_link -> mid360s（含云台实时角度）
    #   输出：/sentry/odom、TF odom -> base_link、静态 map -> odom
    # -------------------------------------------------------------------------
    lio_odom_bridge = Node(
        package='sentry_navigation',
        executable='lio_odom_bridge',
        name='lio_odom_bridge',
        output='screen',
        # 先加载翻译官自己的 yaml（出生位姿等），再叠加从 fastlio 读到的外参
        parameters=bridge_parameters + [conversion],
    )

    # 两个节点统一放进 /sentry 命名空间，并把 tf2 默认的绝对 /tf、/tf_static
    # 改成相对名，跟着命名空间走成 /sentry/tf、/sentry/tf_static。
    return [
        GroupAction([
            PushRosNamespace(namespace='sentry'),
            SetRemap('/tf', 'tf'),
            SetRemap('/tf_static', 'tf_static'),
            fast_lio,
            lio_odom_bridge,
        ])
    ]


def generate_launch_description():
    return LaunchDescription([
        # 仿真为 true，真机为 false
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 真机必填；/**/ros__parameters 格式的真实标定文件
        DeclareLaunchArgument(
            'config_file', default_value='',
            description='真机必填；/**/ros__parameters 格式的真实标定文件'),
        # 可选底盘补偿参数；真机默认不生成 map->odom
        DeclareLaunchArgument(
            'bridge_params_file', default_value='',
            description='可选底盘补偿参数；真机默认不生成 map->odom'),
        # 参数求值后再执行 make_nodes（里面要读 yaml、做校验、拼节点）
        OpaqueFunction(function=make_nodes),
    ])
