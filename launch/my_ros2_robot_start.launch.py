#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T800 Docker3（ROS2 Humble）三节点统一启动 Launch。

启动的程序：
  1. engineai_pose_controller/my_switch_robotState
     - 订阅厂商 /motion/motion_state，发布标准 /my_ros2/motion/motion_state
     - 提供两个运动状态切换 Trigger Service（不会在启动时自动切换）
  2. engineai_pose_controller/body_vel_twist_to_vendor
     - 将 ROS1 桥接的 Twist/心跳与手柄输入交给原有安全门控处理
     - 该节点可能向真实机器人发送速度；本 Launch 不修改其安全逻辑
  3. t800_ros_api/api_server
     - 提供 FastAPI REST 接口，包括运动状态 GET 和两个切换 POST

使用方法：
  ros2 launch engineai_pose_controller my_ros2_robot_start.launch.py

可选修改 API 监听地址（默认为 Docker3 本地 127.0.0.1:8001）：
  ros2 launch engineai_pose_controller my_ros2_robot_start.launch.py \
      api_host:=127.0.0.1 api_port:=8001

前提：
  * 两个 ROS2 包都已 colcon build，并 source 工作区 install/setup.bash。
  * engineai_pose_controller/setup.py 已注册 my_switch_robotState 可执行入口。
  * Docker3 事先设置与厂商一致的 ROS_DOMAIN_ID、RMW_IMPLEMENTATION、
    CYCLONEDDS_URI 等环境变量；Launch 不改变 DDS 环境。
  * 同名速度适配节点和 API server 不应已有其他实例在运行。

安全说明：
  * Launch 不调用任何切换 Service，也不发送导航启动指令。
  * 所有节点 respawn=False，避免进程退出后未经人工确认自动重启。
  * 初次验证务必保持机器人静止、急停可用。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """返回 ROS2 标准 LaunchDescription，不手动调用 rclpy.init()。"""
    # 仅用于 FastAPI 监听；不影响 ROS2 Topic / Service 的名称或通信配置。
    api_host = LaunchConfiguration('api_host')
    api_port = LaunchConfiguration('api_port')

    # 1. 机器人运动状态转换与模式切换服务。
    #    节点启动时只监听状态，不会请求切换到 rl_basic 或 lower_body_balance。
    motion_state_node = Node(
        package='engineai_pose_controller',
        executable='my_switch_robotState',
        name='my_switch_robot_state',
        output='screen',
        emulate_tty=True,
        respawn=False,
    )

    # 2. ROS2 Twist -> 厂商 BodyVelCmd 速度适配节点。
    #    保留 body_vel_twist_to_vendor.py 自身的全部手柄/心跳安全门控。
    #    注意：不能与旧 start_robot.sh 单独启动的同名节点并存。
    velocity_adapter_node = Node(
        package='engineai_pose_controller',
        executable='body_vel_twist_to_vendor',
        name='body_vel_twist_to_vendor',
        output='screen',
        emulate_tty=True,
        respawn=False,
    )

    # 3. REST API 服务：入口实际是 t800_ros_api.server:main。
    #    API 使用环境变量 T800_API_HOST / T800_API_PORT 设置监听。
    #    不指定 0.0.0.0，避免在尚无认证机制时对外暴露运动控制接口。
    api_server_node = Node(
        package='t800_ros_api',
        executable='api_server',
        name='t800_ros_api_gateway',
        output='screen',
        emulate_tty=True,
        respawn=False,
        additional_env={
            'T800_API_HOST': api_host,
            'T800_API_PORT': api_port,
        },
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'api_host',
            default_value='127.0.0.1',
            description='FastAPI 监听地址；默认只允许 Docker3 本机访问。',
        ),
        DeclareLaunchArgument(
            'api_port',
            default_value='8001',
            description='FastAPI 监听端口；与当前 t800_ros_api 默认值一致。',
        ),
        LogInfo(msg='T800 Docker3: launching motion state, velocity adapter and REST API'),
        motion_state_node,
        velocity_adapter_node,
        api_server_node,
    ])
