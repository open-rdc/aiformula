from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ros_ip = LaunchConfiguration('ros_ip')
    ros_port = LaunchConfiguration('ros_port')

    endpoint = Node(
        package='ros_tcp_endpoint',
        executable='default_server_endpoint',
        output='screen',
        parameters=[{'ROS_IP': ros_ip, 'ROS_TCP_PORT': ros_port}],
    )

    steered_to_twist = Node(
        package='simulator',
        executable='steered_to_twist.py',
        output='screen',
        parameters=[{
            'input_topic': '/cmd_vel',
            'output_topic': '/cmd_vel_twist',
            'wheel_base': 0.8,
            'use_sim_time': True,
        }],
    )

    convert_vectornav_velocity_body = Node(
        package='simulator',
        executable='convert_sim_to_vectornav_velocity_body.py',
        output='screen',
        parameters=[{'frame_id': 'vectornav', 'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('ros_ip', default_value='0.0.0.0'),
        DeclareLaunchArgument('ros_port', default_value='10000'),
        endpoint,
        steered_to_twist,
        convert_vectornav_velocity_body,
    ])
