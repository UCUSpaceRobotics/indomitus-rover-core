# rover_navigation/launch/nav2.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    EnvironmentVariable,
    IfElseSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
)
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString, RewrittenYaml


def generate_launch_description():
    pkg = get_package_share_directory("rover_navigation")

    nav2_default_config = os.path.join(pkg, "config", "nav2_params.yaml")

    nav_to_pose_bt = os.path.join(pkg, "behaviour_trees", "navigate_to_pose_w_replanning.xml")
    nav_through_poses_bt = os.path.join(pkg, "behaviour_trees", "navigate_through_poses_w_replanning.xml")

    use_sim_time_val = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Make Gazebo to use sim clock.",
    )

    cmd_vel_topic_val = LaunchConfiguration("cmd_vel_topic")
    cmd_vel_topic_arg = DeclareLaunchArgument(
        "cmd_vel_topic",
        default_value="cmd_vel_nav",
        description="The topic Nav2 will publish its velocity commands to. Defaults to cmd_vel_nav for twist_mux routing.",
    )

    namespace_val = LaunchConfiguration("rover_namespace")
    namespace_arg = DeclareLaunchArgument(
        "rover_namespace",
        default_value=EnvironmentVariable("ROVER_NAMESPACE", default_value="rover"),
        description="Rover namespace, replaces <rover_namespace> in the costmap sensor topics.",
    )

    nav2_params_file_val = LaunchConfiguration("params_file") 
    nav2_params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=nav2_default_config,
        description="Full path to the ROS 2 parameters file to override default params",
    )

    is_params_file_present = NotEqualsSubstitution(nav2_params_file_val, "")
    # The costmaps are separate nodes (<server>/<name>_costmap) that only read
    # the file, so use_sim_time has to be rewritten in it, not passed per node.
    nav2_config = RewrittenYaml(
        source_file=ReplaceString(
            source_file=IfElseSubstitution(
                is_params_file_present,
                if_value=nav2_params_file_val,
                else_value=nav2_default_config,
            ),
            replacements={"<rover_namespace>": ("/", namespace_val)},
        ),
        param_rewrites={"use_sim_time": use_sim_time_val},
        convert_types=True,
    )

    lc_navigation = [
        "planner_server",
        "controller_server",
        "bt_navigator",
        "behavior_server",
        "waypoint_follower",
    ]

    return LaunchDescription([
        use_sim_time_arg,
        cmd_vel_topic_arg,
        namespace_arg,
        nav2_params_file_arg,

        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[nav2_config, {"use_sim_time": use_sim_time_val}],
        ),

        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[nav2_config, {"use_sim_time": use_sim_time_val}],
            remappings=[("cmd_vel", cmd_vel_topic_val)],
        ),

        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[nav2_config, {"use_sim_time": use_sim_time_val}],
            remappings=[("cmd_vel", cmd_vel_topic_val)],
        ),

        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[
                nav2_config,
                {
                    "use_sim_time": use_sim_time_val,
                    "default_nav_to_pose_bt_xml": nav_to_pose_bt,
                    "default_nav_through_poses_bt_xml": nav_through_poses_bt,
                },
            ],
        ),

        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[nav2_config, {"use_sim_time": use_sim_time_val}],
        ),

        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time_val,
                "autostart": True,
                "node_names": lc_navigation,
            }],
        ),
    ])