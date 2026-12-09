from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    log_dir = LaunchConfiguration('log_dir')

    return LaunchDescription([
        DeclareLaunchArgument(
            'log_dir',
            default_value='',
            description='Directory for the joint load CSV logs (empty = default logs/ folder)',
        ),
        Node(
            package='arm_diagnostics',
            executable='joint_load_logger_node',
            name='joint_load_logger_node',
            namespace='arm',
            output='screen',
            parameters=[{'log_dir': log_dir}],
        ),
    ])
