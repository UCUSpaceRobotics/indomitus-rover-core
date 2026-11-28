import os
import shutil
import tempfile
from string import Template

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    AppendEnvironmentVariable,
    IncludeLaunchDescription,
    TimerAction,
    RegisterEventHandler,
    LogInfo,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    IfElseSubstitution,
    NotEqualsSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace
from rover_bringup.launch_utils import include_launch

# Stands in for the rover's passive differential bar (rockers mirror each other).
DIFF_BAR_CONTROLLER = "diff_bar_effort_controller"

# List of available worlds.
SUPPORTED_WORLDS = ["mars_yard", "nav2_test_world"]

# List of available mars_yard map years.
SUPPORTED_MAP_YEARS = ["2025", "2026"]

# List of available map resolutions. Only applies to the 2025 mars_yard map.
SUPPORTED_MAP_RESOLUTIONS = ["low", "medium", "high"]

# Default coordinates for rover to spawn
DEFAULT_SPAWN_X = 0.0
DEFAULT_SPAWN_Y = 0.0
DEFAULT_SPAWN_Z = 0.5

def generate_bridge_and_rsp(context, rover_sim_share: str, rover_description_share: str, controllers_yaml_path: str, launch_tmp_dir: str, world_name_sub, model_name_sub, extra_xacro_args_sub) -> list:
    """Dynamically handles configuration switching for the bridge and robot description."""
    world = world_name_sub.perform(context)
    model = model_name_sub.perform(context)
    extra_xacro_args = extra_xacro_args_sub.perform(context)

    template_path = os.path.join(rover_sim_share, "config", "bridge_gz.yaml")

    with open(template_path) as f:
        rendered = Template(f.read()).substitute(world=world, model=model)

    bridge_yaml_path = os.path.join(launch_tmp_dir, f"bridge_{world}_{model}.yaml")
    with open(bridge_yaml_path, "w") as f:
        f.write(rendered)

    bridge_node = Node(
        package="ros_gz_bridge",
        name="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"use_sim_time": True}],
        arguments=["--ros-args", "-p", f"config_file:={bridge_yaml_path}"],
        output="screen",
    )

    rover_namespace = LaunchConfiguration("rover_namespace").perform(context)
    xacro_args = (
        f"use_sim:=true controllers_yaml_path:={controllers_yaml_path} "
        f"rover_namespace:={rover_namespace} {extra_xacro_args}"
    )

    rsp_launch = include_launch("rover_description", "robot_state_publisher.launch.py", {
        "xacro_file": os.path.join(rover_description_share, "urdf", "rover.xacro"),
        "xacro_args": xacro_args,
        "use_sim_time": "true",
    })

    return [bridge_node, rsp_launch]


def make_diff_bar_spawner(controllers_yaml_path: str) -> Node:
    """The diff bar is real hardware's passive mechanism, so it belongs to the sim,
    not to the software stack: it lives as long as Gazebo does."""
    return Node(
        package="controller_manager",
        executable="spawner",
        arguments=[DIFF_BAR_CONTROLLER, "--param-file", controllers_yaml_path],
        output="screen",
    )


def make_spawn_node(model_name_sub, spawn_x_sub, spawn_y_sub, spawn_z_sub) -> Node:
    return Node(
        package="ros_gz_sim",
        name="rover_spawner",
        executable="create",
        arguments=[
            "-name", model_name_sub,
            "-topic", "robot_description",
            "-x", spawn_x_sub,
            "-y", spawn_y_sub,
            "-z", spawn_z_sub
        ],
        output="screen",
    )


def generate_launch_description() -> LaunchDescription:
    rover_description_share = get_package_share_directory("rover_description")
    zed_description_share = get_package_share_directory("zed_description")
    rover_sim_share = get_package_share_directory("rover_sim")

    # Lives in rover_bringup: the spawners in rover.launch.py use_sim:=true load the
    # same file, and rover_sim isn't deployed to the rover.
    controllers_yaml_path = os.path.join(
        get_package_share_directory("rover_bringup"), "config", "controllers_sim.yaml")
    LAUNCH_TMP_DIR = tempfile.mkdtemp(prefix="rover_sim_")

    def cleanup_tmp_dir(context):
        if os.path.exists(LAUNCH_TMP_DIR):
            shutil.rmtree(LAUNCH_TMP_DIR)

    cleanup_handler = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_tmp_dir)]))

    is_world_name_present = NotEqualsSubstitution(LaunchConfiguration("world_name"), "")
    is_map_resolution_present = NotEqualsSubstitution(LaunchConfiguration("map_resolution"), "")
    is_map_year_present = NotEqualsSubstitution(LaunchConfiguration("map_year"), "")
    is_model_name_present = NotEqualsSubstitution(LaunchConfiguration("model_name"), "")
    is_spawn_x_present = NotEqualsSubstitution(LaunchConfiguration("spawn_x"), "")
    is_spawn_y_present = NotEqualsSubstitution(LaunchConfiguration("spawn_y"), "")
    is_spawn_z_present = NotEqualsSubstitution(LaunchConfiguration("spawn_z"), "")
    extra_xacro_args_present = NotEqualsSubstitution(LaunchConfiguration("extra_xacro_args"), "")

    world_name_sub = IfElseSubstitution(is_world_name_present, if_value=LaunchConfiguration("world_name"), else_value="mars_yard")
    map_resolution_sub = IfElseSubstitution(is_map_resolution_present, if_value=LaunchConfiguration("map_resolution"), else_value="high")
    map_year_sub = IfElseSubstitution(is_map_year_present, if_value=LaunchConfiguration("map_year"), else_value="2026")
    model_name_sub = IfElseSubstitution(is_model_name_present, if_value=LaunchConfiguration("model_name"), else_value="indomitus_rover")
    spawn_x_sub = IfElseSubstitution(is_spawn_x_present, if_value=LaunchConfiguration("spawn_x"), else_value=f"{DEFAULT_SPAWN_X}")
    spawn_y_sub = IfElseSubstitution(is_spawn_y_present, if_value=LaunchConfiguration("spawn_y"), else_value=f"{DEFAULT_SPAWN_Y}")
    spawn_z_sub = IfElseSubstitution(is_spawn_z_present, if_value=LaunchConfiguration("spawn_z"), else_value=f"{DEFAULT_SPAWN_Z}")
    extra_xacro_args_sub = IfElseSubstitution(extra_xacro_args_present, if_value=LaunchConfiguration("extra_xacro_args"), else_value="")

    return LaunchDescription([
        DeclareLaunchArgument(
            "world_name",
            default_value="mars_yard",
            choices=["", *SUPPORTED_WORLDS],
            description=f"Gazebo world file to load (without .sdf extension). Available options: {SUPPORTED_WORLDS}."
        ),
        DeclareLaunchArgument(
            "map_year",
            default_value="2026",
            choices=["", *SUPPORTED_MAP_YEARS],
            description=f"The year of the map to load. Options: {SUPPORTED_MAP_YEARS}. Dynamically applies only to: mars_yard."
        ),
        DeclareLaunchArgument(
            "map_resolution",
            default_value="high",
            choices=["", *SUPPORTED_MAP_RESOLUTIONS],
            description=f"Options: {SUPPORTED_MAP_RESOLUTIONS}. Dynamically applies ONLY to: mars_yard (2025). Ignored for 2026 or other worlds."
        ),
        DeclareLaunchArgument("model_name", default_value="indomitus_rover", description="The name assigned to the robot model."),
        DeclareLaunchArgument("spawn_delay", default_value="5.0", description="Time (in seconds) to wait before spawning the robot."),
        DeclareLaunchArgument("extra_xacro_args", default_value="", description="Additional flags to pass to the URDF xacro compiler."),
        DeclareLaunchArgument("spawn_x", default_value=f"{DEFAULT_SPAWN_X}", description="Initial X coordinate (in meters)."),
        DeclareLaunchArgument("spawn_y", default_value=f"{DEFAULT_SPAWN_Y}", description="Initial Y coordinate (in meters)."),
        DeclareLaunchArgument("spawn_z", default_value=f"{DEFAULT_SPAWN_Z}", description="Initial Z coordinate (in meters)."),
        DeclareLaunchArgument(
            "rover_namespace",
            default_value=EnvironmentVariable("ROVER_NAMESPACE", default_value="rover"),
            description="ROS namespace all rover nodes/topics are pushed under (arm excluded).",
        ),

        # 1. Support modern Gazebo (Harmonic/Ionic)
        AppendEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=f"{os.path.dirname(rover_description_share)}:{os.path.dirname(zed_description_share)}",
        ),

        # 2. Support Ignition Gazebo (Fortress)
        AppendEnvironmentVariable(
            name="IGN_GAZEBO_RESOURCE_PATH",
            value=f"{os.path.dirname(rover_description_share)}:{os.path.dirname(zed_description_share)}",
        ),

        # Not include_launch(): its scoped group would roll back the GZ_IP/graphics
        # fixes world.launch.py applies to os.environ, and the bridge/spawner below need them.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("indomitus_sim"), "launch", "world.launch.py")),
            launch_arguments={
                "world": world_name_sub,
                "map_year": map_year_sub,
                "map_resolution": map_resolution_sub,
            }.items(),
        ),

        GroupAction([
            PushRosNamespace(LaunchConfiguration("rover_namespace")),

            OpaqueFunction(
                function=generate_bridge_and_rsp,
                kwargs={
                    "rover_sim_share": rover_sim_share,
                    "rover_description_share": rover_description_share,
                    "controllers_yaml_path": controllers_yaml_path,
                    "launch_tmp_dir": LAUNCH_TMP_DIR,
                    "world_name_sub": world_name_sub,
                    "model_name_sub": model_name_sub,
                    "extra_xacro_args_sub": extra_xacro_args_sub
                }
            ),

            TimerAction(
                period=LaunchConfiguration("spawn_delay"),
                actions=[
                    make_spawn_node(model_name_sub, spawn_x_sub, spawn_y_sub, spawn_z_sub),
                    make_diff_bar_spawner(controllers_yaml_path),
                ]
            ),

        ]),

        # Gazebo hosts the controller_manager (gz_ros2_control) and spawns only the
        # diff bar - the other controllers, EKF, twist_mux and drive_manager come from the software stack.
        LogInfo(msg="[rover_sim] Gazebo only. Start the software stack alongside: "
                    "ros2 launch rover_bringup rover.launch.py use_sim:=true"),

        # Trigger folder cleanup safely upon launch termination
        cleanup_handler,
    ])