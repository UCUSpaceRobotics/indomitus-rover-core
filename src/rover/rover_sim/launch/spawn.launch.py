"""Spawns the rover into an already-running Gazebo (indomitus_sim sim.launch.py).

Stands in for the rover hardware only: model, ros_gz_bridge, robot_state_publisher and
the gz_ros2_control controller_manager (inside Gazebo). The software stack runs separately:
    ros2 launch rover_bringup rover.launch.py use_sim:=true
"""
import os
import re
import shutil
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from rover_bringup.launch_utils import include_launch

# Stands in for the rover's passive differential bar (rockers mirror each other).
DIFF_BAR_CONTROLLER = "diff_bar_effort_controller"

# Default coordinates for rover to spawn
DEFAULT_SPAWN_X = 0.0
DEFAULT_SPAWN_Y = 0.0
DEFAULT_SPAWN_Z = 0.5
DEFAULT_SPAWN_YAW = 0.0

# sensors:=true - the simulated sensors navigation needs (LiDAR scan + ZED2i depth)
SENSOR_XACRO_ARGS = {"lidar_simulate_scan": "true", "stereo_camera_simulate_depth": "true"}


def _resolve_package_uris(urdf: str) -> str:
    """package://<pkg>/... -> file://<pkg share>/... for the copy handed to Gazebo.

    Gazebo resolves package:// against GZ_SIM_RESOURCE_PATH, which it reads only once at
    startup - before this file runs, and from a launch that knows nothing about the rover.
    Absolute paths need no lookup, so the rover spawns into any running Gazebo.
    """
    return re.sub(
        r"package://([^/]+)/",
        lambda m: f"file://{get_package_share_directory(m.group(1))}/",
        urdf,
    )


def launch_setup(context, launch_tmp_dir: str) -> list:
    namespace = LaunchConfiguration("rover_namespace").perform(context)
    model_name = LaunchConfiguration("model_name").perform(context)
    sensors = LaunchConfiguration("sensors").perform(context).lower() == "true"

    rover_sim_share = get_package_share_directory("rover_sim")
    xacro_file = os.path.join(get_package_share_directory("rover_description"), "urdf", "rover.xacro")

    # Lives in rover_bringup: the spawners in rover.launch.py use_sim:=true load the
    # same file, and rover_sim isn't deployed to the rover.
    controllers_yaml_path = os.path.join(
        get_package_share_directory("rover_bringup"), "config", "controllers_sim.yaml")

    xacro_mappings = {
        "use_sim": "true",
        "controllers_yaml_path": controllers_yaml_path,
        "rover_namespace": namespace,
        **(SENSOR_XACRO_ARGS if sensors else {}),
    }

    urdf_path = os.path.join(launch_tmp_dir, f"{model_name}.urdf")
    with open(urdf_path, "w") as f:
        f.write(_resolve_package_uris(xacro.process_file(xacro_file, mappings=xacro_mappings).toxml()))

    bridge_node = Node(
        package="ros_gz_bridge",
        name="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"use_sim_time": True}],
        arguments=["--ros-args", "-p", f"config_file:={os.path.join(rover_sim_share, 'config', 'bridge_gz.yaml')}"],
        output="screen",
    )

    rsp_launch = include_launch("rover_description", "robot_state_publisher.launch.py", {
        "xacro_file": xacro_file,
        "xacro_args": " ".join(f"{k}:={v}" for k, v in xacro_mappings.items()),
        "use_sim_time": "true",
    })

    # ros_gz_sim's create keeps retrying until Gazebo is up, then exits once the
    # model is in - no fixed delay needed.
    spawn_node = Node(
        package="ros_gz_sim",
        name="rover_spawner",
        executable="create",
        arguments=[
            "-name", model_name,
            "-file", urdf_path,
            "-x", LaunchConfiguration("spawn_x"),
            "-y", LaunchConfiguration("spawn_y"),
            "-z", LaunchConfiguration("spawn_z"),
            "-Y", LaunchConfiguration("spawn_yaw"),
        ],
        output="screen",
    )

    # The diff bar is real hardware's passive mechanism, so it belongs to the sim,
    # not to the software stack: it lives as long as Gazebo does. Its controller_manager
    # exists only once the model is in Gazebo.
    diff_bar_spawner = RegisterEventHandler(OnProcessExit(
        target_action=spawn_node,
        on_exit=[
            # Actions fired from an event run after this group's namespace was popped.
            GroupAction([
                PushRosNamespace(namespace),
                Node(
                    package="controller_manager",
                    executable="spawner",
                    # Gazebo may not step yet while the world loads; the default
                    # 5 s switch timeout then leaves the controller inactive. The
                    # call timeout must be longer, or the spawner retries a switch
                    # that already went through and fails on it.
                    arguments=[DIFF_BAR_CONTROLLER, "--param-file", controllers_yaml_path,
                               "--switch-timeout", "30", "--service-call-timeout", "40"],
                    output="screen",
                ),
            ]),
        ],
    ))

    return [GroupAction([
        PushRosNamespace(namespace),
        bridge_node,
        rsp_launch,
        spawn_node,
        diff_bar_spawner,
    ])]


def generate_launch_description() -> LaunchDescription:
    LAUNCH_TMP_DIR = tempfile.mkdtemp(prefix="rover_sim_")

    def cleanup_tmp_dir(context):
        if os.path.exists(LAUNCH_TMP_DIR):
            shutil.rmtree(LAUNCH_TMP_DIR)

    return LaunchDescription([
        DeclareLaunchArgument("sensors", default_value="false", choices=["true", "false"],
                              description="Simulate the LiDAR scan and ZED2i depth (needed for navigation)."),
        DeclareLaunchArgument("model_name", default_value="indomitus_rover", description="The name assigned to the robot model."),
        DeclareLaunchArgument("spawn_x", default_value=f"{DEFAULT_SPAWN_X}", description="Initial X coordinate (in meters)."),
        DeclareLaunchArgument("spawn_y", default_value=f"{DEFAULT_SPAWN_Y}", description="Initial Y coordinate (in meters)."),
        DeclareLaunchArgument("spawn_z", default_value=f"{DEFAULT_SPAWN_Z}", description="Initial Z coordinate (in meters)."),
        DeclareLaunchArgument("spawn_yaw", default_value=f"{DEFAULT_SPAWN_YAW}", description="Initial yaw (in radians)."),
        DeclareLaunchArgument(
            "rover_namespace",
            default_value=EnvironmentVariable("ROVER_NAMESPACE", default_value="rover"),
            description="ROS namespace all rover nodes/topics are pushed under (arm excluded).",
        ),

        # Must match indomitus_sim sim.launch.py, or the bridge/spawner can't reach Gazebo
        SetEnvironmentVariable("GZ_IP", "127.0.0.1"),
        SetEnvironmentVariable("IGN_IP", "127.0.0.1"),

        OpaqueFunction(function=launch_setup, kwargs={"launch_tmp_dir": LAUNCH_TMP_DIR}),

        LogInfo(msg="[rover_sim] Rover hardware only. Start the software stack alongside: "
                    "ros2 launch rover_bringup rover.launch.py use_sim:=true"),

        # Trigger folder cleanup safely upon launch termination
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_tmp_dir)])),
    ])
