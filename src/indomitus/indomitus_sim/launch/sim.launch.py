"""The single entry point of the simulation: Gazebo + a world + the selected robots.

Robots are spawned by their own *_sim packages. Hardware stand-in only - the software
runs with the same launch files as on the rover:
    ros2 launch rover_bringup rover.launch.py use_sim:=true
    ros2 launch rover_bringup navigation.launch.py use_sim_time:=true   # needs rover_sensors:=true
"""
import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution

# List of worlds that utilize the dynamic resolution map loading feature.
SUPPORTED_RESOLUTION_WORLDS = ["mars_yard"]

# List of available mars_yard map years.
SUPPORTED_MAP_YEARS = ["2025", "2026"]

# List of available map resolutions. Only applies to the 2025 mars_yard map.
SUPPORTED_MAP_RESOLUTIONS = ["low", "medium", "high"]

# Mesh/material extensions tracked via Git LFS that must be resolved before simulation can start.
LFS_TRACKED_EXTENSIONS = (".obj",)


def _is_unresolved_lfs_pointer(path: str) -> bool:
    """An unpulled LFS file checks out as a small text pointer instead of the real binary."""
    try:
        with open(path, "rb") as f:
            head = f.read(200)
    except OSError:
        return False
    return head.startswith(b"version https://git-lfs.github.com/spec/v1")


def check_git_lfs(sim_share: str) -> None:
    """Fails fast with actionable instructions if the Git LFS mesh assets weren't pulled."""
    unresolved_files = []
    models_dir = os.path.join(sim_share, "models")
    if os.path.isdir(models_dir):
        for root, _, files in os.walk(models_dir):
            for name in files:
                if name.lower().endswith(LFS_TRACKED_EXTENSIONS):
                    full_path = os.path.join(root, name)
                    if _is_unresolved_lfs_pointer(full_path):
                        unresolved_files.append(full_path)

    if not unresolved_files:
        return

    lines = [
        "", "=" * 70,
        "Simulation mesh assets are missing (Git LFS pointers were not resolved):",
    ]
    lines.extend(f"    {path}" for path in unresolved_files)
    lines += [
        "",
        "Fix it by running, from the root of your indomitus-rover-core clone:",
        "  sudo apt update && sudo apt install git-lfs   # or: brew install git-lfs (macOS)",
        "  git lfs install",
        "  git lfs pull",
        "",
        "See the 'Git LFS' section in src/indomitus/indomitus_sim/README.md for details.",
        "=" * 70,
    ]
    raise RuntimeError("\n".join(lines))


def setup_environment() -> list:
    """Auto-detects host OS graphics and network issues, applying fixes instantly to the Python environment."""

    # IPC / Networking Fix (Forces local ZeroMQ. Prevents GUI black screen & spawner deaf loops)
    os.environ["GZ_IP"] = "127.0.0.1"
    os.environ["IGN_IP"] = "127.0.0.1"

    # Wayland GUI Crash Workaround (Forces X11 backend for Qt)
    if os.environ.get("XDG_SESSION_TYPE", "") == "wayland" or os.environ.get("WAYLAND_DISPLAY"):
        os.environ["QT_QPA_PLATFORM"] = "xcb"

    # Nvidia Optimus & EGL Deadlock Workaround (Prevents EGL dri2 crash)
    nvidia_egl_path = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
    if os.path.exists(nvidia_egl_path):
        os.environ["__NV_PRIME_RENDER_OFFLOAD"] = "1"
        os.environ["__GLX_VENDOR_LIBRARY_NAME"] = "nvidia"
        os.environ["__EGL_VENDOR_LIBRARY_FILENAMES"] = nvidia_egl_path


def _include(package: str, launch_file: str, launch_arguments: dict) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), "launch", launch_file)),
        launch_arguments=launch_arguments.items(),
    )


def make_gazebo_launch(sim_share: str) -> IncludeLaunchDescription:
    """Abstracts Gazebo startup through the official ros_gz_sim package."""
    world_file = PathJoinSubstitution([
        sim_share, "worlds", LaunchConfiguration("world")
    ])

    source = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    )
    return IncludeLaunchDescription(source, launch_arguments={
        "gz_args": ["-r ", world_file, ".sdf"],
        "on_exit_shutdown": "True",
    }.items())


def setup_dynamic_map(context, sim_share: str, launch_tmp_dir: str) -> list:
    world = LaunchConfiguration("world").perform(context)

    # Only run the dynamic map generation if we are using the mars yard world
    if world not in SUPPORTED_RESOLUTION_WORLDS:
        return []

    resolution = LaunchConfiguration("map_resolution").perform(context)
    year = LaunchConfiguration("map_year").perform(context)

    tmp_model_dir = os.path.join(launch_tmp_dir, "mars_yard")
    tmp_meshes_dir = os.path.join(tmp_model_dir, "meshes")
    os.makedirs(tmp_meshes_dir, exist_ok=True)

    if year == "2025":
        source_meshes_dir = os.path.join(sim_share, "models", "mars_yard_2025", "meshes")
        selected_obj = os.path.join(source_meshes_dir, f"mars_yard_2025_{resolution}_resolution.obj")
        target_obj = os.path.join(tmp_meshes_dir, "mars_yard.obj")

        if os.path.exists(selected_obj):
            shutil.copy(selected_obj, target_obj)
        else:
            raise RuntimeError(f"Resolution file not found: {selected_obj}")
    elif year == "2026":
        # Resolution argument is explicitly ignored for 2026 map
        source_meshes_dir = os.path.join(sim_share, "models", "mars_yard_2026", "meshes")
        source_obj = os.path.join(source_meshes_dir, "mars_yard_2026.obj")

        target_obj = os.path.join(tmp_meshes_dir, "mars_yard.obj")

        if os.path.exists(source_obj):
            shutil.copy(source_obj, target_obj)
        else:
            raise RuntimeError(f"2026 Mesh file not found: {source_obj}")
    else:
        raise ValueError(f"Unknown map_year: {year}")

    sdf_content = """<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="mars_yard">
    <static>true</static>
    <link name="map_link">
      <collision name="collision">
        <geometry>
          <mesh>
            <uri>model://mars_yard/meshes/mars_yard.obj</uri>
          </mesh>
        </geometry>
      </collision>
      <visual name="visual">
        <cast_shadows>false</cast_shadows>
        <geometry>
          <mesh>
            <uri>model://mars_yard/meshes/mars_yard.obj</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>0.6 0.3 0.1 1</ambient>
          <diffuse>0.7 0.35 0.15 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

    model_config_content = """<?xml version="1.0"?>
<model>
  <name>mars_yard</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
</model>"""

    with open(os.path.join(tmp_model_dir, "model.config"), "w") as f:
        f.write(model_config_content)

    with open(os.path.join(tmp_model_dir, "model.sdf"), "w") as f:
        f.write(sdf_content)

    return []


def generate_launch_description() -> LaunchDescription:
    setup_environment()

    sim_share = get_package_share_directory("indomitus_sim")
    check_git_lfs(sim_share)

    # Every worlds/<name>.sdf is a valid world:=<name>
    supported_worlds = sorted(
        f[:-len(".sdf")] for f in os.listdir(os.path.join(sim_share, "worlds")) if f.endswith(".sdf")
    )

    # Holds the generated model://mars_yard (see setup_dynamic_map)
    LAUNCH_TMP_DIR = tempfile.mkdtemp(prefix="indomitus_sim_")

    def cleanup_tmp_dir(context):
        if os.path.exists(LAUNCH_TMP_DIR):
            shutil.rmtree(LAUNCH_TMP_DIR)

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="mars_yard",
            choices=supported_worlds,
            description=f"Gazebo world file to load (without .sdf extension). Available options: {supported_worlds}."
        ),
        DeclareLaunchArgument(
            "map_year",
            default_value="2026",
            choices=SUPPORTED_MAP_YEARS,
            description=f"The year of the map to load. Options: {SUPPORTED_MAP_YEARS}. Dynamically applies only to: mars_yard."
        ),
        DeclareLaunchArgument(
            "map_resolution",
            default_value="high",
            choices=SUPPORTED_MAP_RESOLUTIONS,
            description=f"Options: {SUPPORTED_MAP_RESOLUTIONS}. Dynamically applies ONLY to: mars_yard (2025). Ignored for 2026 or other worlds."
        ),
        DeclareLaunchArgument("rover", default_value="true", choices=["true", "false"],
                              description="Spawn the rover (rover_sim spawn.launch.py)."),
        DeclareLaunchArgument("rover_sensors", default_value="false", choices=["true", "false"],
                              description="Simulate the rover's LiDAR scan and ZED2i depth (needed for navigation)."),
        DeclareLaunchArgument(
            "rover_namespace",
            default_value=EnvironmentVariable("ROVER_NAMESPACE", default_value="rover"),
            description="ROS namespace all rover nodes/topics are pushed under (arm excluded).",
        ),
        # Defaults match DEFAULT_SPAWN_* in rover_sim spawn.launch.py
        DeclareLaunchArgument("rover_x", default_value="0.0", description="Rover spawn X (m)."),
        DeclareLaunchArgument("rover_y", default_value="0.0", description="Rover spawn Y (m)."),
        DeclareLaunchArgument("rover_z", default_value="0.5", description="Rover spawn Z (m)."),
        DeclareLaunchArgument("rover_yaw", default_value="0.0", description="Rover spawn yaw (rad)."),

        # share/indomitus_sim/models itself comes from the package.xml export
        AppendEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=LAUNCH_TMP_DIR),
        AppendEnvironmentVariable(name="IGN_GAZEBO_RESOURCE_PATH", value=LAUNCH_TMP_DIR),

        OpaqueFunction(
            function=setup_dynamic_map,
            kwargs={"sim_share": sim_share, "launch_tmp_dir": LAUNCH_TMP_DIR},
        ),

        make_gazebo_launch(sim_share),

        # Scoped, so the spawn file's arguments don't leak into the ones above
        GroupAction([
            _include("rover_sim", "spawn.launch.py", {
                "sensors": LaunchConfiguration("rover_sensors"),
                "rover_namespace": LaunchConfiguration("rover_namespace"),
                "spawn_x": LaunchConfiguration("rover_x"),
                "spawn_y": LaunchConfiguration("rover_y"),
                "spawn_z": LaunchConfiguration("rover_z"),
                "spawn_yaw": LaunchConfiguration("rover_yaw"),
            }),
        ], condition=IfCondition(LaunchConfiguration("rover"))),

        # More robots (e.g. the arm) are added the same way: one argument and one
        # scoped include of <robot>_sim spawn.launch.py - see "Adding a robot" in the README.

        # Trigger folder cleanup safely upon launch termination
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup_tmp_dir)])),
    ])
