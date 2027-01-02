"""Preview the rover model in RViz without a running rover or simulator."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory('rover_description'), 'urdf', 'rover.xacro')
    rviz_launch = os.path.join(
        get_package_share_directory('rover_viz'), 'launch', 'rviz.launch.py')

    rover_namespace = LaunchConfiguration('rover_namespace')
    use_joint_gui = LaunchConfiguration('use_joint_state_publisher_gui')

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_stereo_camera:=', LaunchConfiguration('use_stereo_camera'),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_joint_state_publisher_gui', default_value='true',
            description='Use joint_state_publisher_gui instead of joint_state_publisher.',
        ),
        DeclareLaunchArgument(
            'use_stereo_camera', default_value='true',
            description='Include the ZED2i in the robot description. Set false where the '
                        'ZED ROS 2 wrapper is unavailable: the URDF resolves '
                        '$(find zed_description), so without it the launch fails.',
        ),
        DeclareLaunchArgument(
            'rover_namespace',
            default_value=EnvironmentVariable('ROVER_NAMESPACE', default_value='rover'),
            description='ROS namespace of the publishers and RViz.',
        ),
        GroupAction([
            PushRosNamespace(rover_namespace),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                parameters=[{
                    'robot_description': robot_description,
                    'publish_frequency': 100.0,
                }],
                output='screen',
                arguments=['--ros-args', '--log-level', 'warn'],
            ),
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='joint_state_publisher_gui',
                output='screen',
                condition=IfCondition(use_joint_gui),
            ),
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                output='screen',
                condition=UnlessCondition(use_joint_gui),
            ),
        ]),
        # Outside the group: rviz.launch.py pushes the namespace itself.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rviz_launch),
            launch_arguments={
                'rover_namespace': rover_namespace,
                'use_sim_time': 'false',
            }.items(),
        ),
    ])
