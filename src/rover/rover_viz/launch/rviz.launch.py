import os
from typing import List

import launch.actions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, PushRosNamespace


def launch_nodes(context: LaunchContext,
                 **substitutions: launch.substitutions.LaunchConfiguration
                 ) -> List[Node]:
    kwargs = {k: perform_substitutions(context, [v]) for k, v in substitutions.items()}

    use_sim_time = kwargs.get('use_sim_time', 'false').lower() == 'true'
    use_nav = kwargs.get('use_nav', 'false').lower() == 'true'

    rviz_dir = os.path.join(get_package_share_directory('rover_viz'), 'rviz')
    config_name = 'navigation.rviz' if use_nav else 'robot.rviz'
    rviz_config_file = os.path.join(rviz_dir, config_name)
    rviz_args = ['-d', rviz_config_file] if os.path.exists(rviz_config_file) else []
    # Ogre renders through GLX only, so on Wayland Qt must be forced onto
    # XWayland - otherwise Ogre gets a Wayland window handle and fails with
    # "Invalid parentWindowHandle (wrong server or screen)". An explicit
    # QT_QPA_PLATFORM (e.g. offscreen) is left alone.
    rviz_env = {}
    on_wayland = os.environ.get('XDG_SESSION_TYPE', '') == 'wayland' or os.environ.get('WAYLAND_DISPLAY')
    if on_wayland and 'QT_QPA_PLATFORM' not in os.environ:
        rviz_env['QT_QPA_PLATFORM'] = 'xcb'

    return [Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=rviz_args,
        parameters=[{'use_sim_time': use_sim_time}],
        additional_env=rviz_env,
    )]


def generate_launch_description():
    return LaunchDescription([
        launch.actions.DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the Gazebo clock. Enable only with the simulator.',
        ),
        launch.actions.DeclareLaunchArgument(
            'use_nav', default_value='false',
            description='Load navigation.rviz (fixed frame: map) instead of robot.rviz (fixed frame: base_link).',
        ),
        launch.actions.DeclareLaunchArgument(
            'rover_namespace',
            default_value=EnvironmentVariable('ROVER_NAMESPACE', default_value='rover'),
            description='ROS namespace all rover nodes/topics are pushed under (arm excluded). '
                        'Must match the namespace of the rover graph being visualized.',
        ),
        launch.actions.GroupAction([
            PushRosNamespace(LaunchConfiguration('rover_namespace')),
            launch.actions.OpaqueFunction(
                function=launch_nodes,
                kwargs={
                    'use_sim_time': launch.substitutions.LaunchConfiguration('use_sim_time'),
                    'use_nav': launch.substitutions.LaunchConfiguration('use_nav'),
                },
            ),
        ]),
    ])