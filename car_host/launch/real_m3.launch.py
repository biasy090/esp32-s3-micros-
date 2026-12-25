from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 真车联调（M3）：网关 + mission + recorder + car_web。
    # 前提：真车 ESP32 已启动，且 micro_ros_agent 已在同一 ROS_DOMAIN_ID 上运行
    #（默认域 0）。启动前先停掉所有仍占用 /cmd_vel 的旧节点，避免两个网关同时发指令。
    # 注意：页面无鉴权，默认仅监听 127.0.0.1；真车运动控制仍需谨慎，急停仅确认请求已发出，
    # 物理停止由网关租约 + 固件 300ms 看门狗兜底。
    db_default = str(Path.home() / 'esp32_ros' / 'data' / 'car.db')
    return LaunchDescription([
        DeclareLaunchArgument('db_path', default_value=db_default),
        DeclareLaunchArgument('bind_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('max_ws_clients', default_value='4'),
        DeclareLaunchArgument('turn_lead_s', default_value='0.18'),
        Node(
            package='car_host',
            executable='car_gateway',
            name='car_gateway',
            output='screen',
        ),
        Node(
            package='car_host',
            executable='car_mission',
            name='car_mission',
            output='screen',
            parameters=[{'turn_lead_s': ParameterValue(
                LaunchConfiguration('turn_lead_s'), value_type=float)}],
        ),
        Node(
            package='car_host',
            executable='car_recorder',
            name='car_recorder',
            output='screen',
            parameters=[{'db_path': LaunchConfiguration('db_path')}],
        ),
        Node(
            package='car_host',
            executable='car_web',
            name='car_web',
            output='screen',
            parameters=[{
                'db_path': LaunchConfiguration('db_path'),
                'bind_host': LaunchConfiguration('bind_host'),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'max_ws_clients': ParameterValue(
                    LaunchConfiguration('max_ws_clients'), value_type=int),
            }],
        ),
    ])