# rover_bringup/launch/navigation.launch.py

from typing import Callable, List, Optional, Union

from launch import LaunchContext, LaunchDescription, Action, Substitution
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch.actions import ExecuteProcess, RegisterEventHandler, LogInfo
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events.process import ProcessExited
from launch_ros.actions import PushRosNamespace
from rover_bringup.launch_utils import include_launch


def _declare_launch_arguments() -> List[Action]:
    return [
        DeclareLaunchArgument(
            "rover_namespace",
            default_value=EnvironmentVariable("ROVER_NAMESPACE", default_value="rover"),
            description="ROS namespace all rover nodes/topics are pushed under (arm excluded).",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Run against Gazebo (indomitus_sim sim.launch.py rover_sensors:=true): sim clock, "
                        "no RPLIDAR driver (Gazebo publishes the scan), no wait for zed2i/odom.",
        ),
        DeclareLaunchArgument(
            "rplidar_params_file",
            default_value="",
            description="Full path to the RPLIDAR S2 parameters file to override default params",
        ),
        DeclareLaunchArgument(
            "scan_filter_params_file",
            default_value="",
            description="Full path to the Scan Filter parameters file to override default params",
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value="",
            description="Full path to the Nav2 parameters file to override default params",
        ),
        DeclareLaunchArgument(
            "slam_params_file",
            default_value="",
            description="Full path to the SLAM parameters file to override default params",
        ),
    ]


def _wait_for_topic_cmd(
    namespace: Substitution,
    topics: Union[str, List[str]], waiting_message: str, interval: Union[Substitution, str],
) -> List:
    """
    Block until every topic in `topics` actually publishes a message, logging
    `waiting_message` every `interval` seconds while it waits.

    `topics` are relative names under `namespace` - this runs as a plain shell
    subprocess, not a ROS node, so it never sees the launch file's pushed ROS
    namespace and the rover namespace has to be spelled out here explicitly.
    """
    if isinstance(topics, str):
        topics = [topics]

    check_parts: List[Union[str, Substitution]] = []
    for i, topic in enumerate(topics):
        if i > 0:
            check_parts.append(" && ")
        check_parts += [
            "timeout ",
            interval,
            " ros2 topic echo --once --no-arr /", namespace, "/", topic,
            " > /dev/null 2>&1",
        ]

    return [
        "/bin/bash", "-c",
        [
            "trap 'exit 130' INT TERM; until ",
            *check_parts,
            f'; do echo "{waiting_message}"; sleep ',
            interval,
            "; done",
        ],
    ]


def _on_success(
    description: str, next_actions: List[Action],
) -> Callable[[ProcessExited, LaunchContext], Optional[List[Action]]]:
    """
    Build an `OnProcessExit.on_exit` callback that only runs `next_actions` if the process
    exited with code 0. Without this, a wait process that gets killed or fails still fires
    `on_exit`, which would let SLAM/Nav2 start without confirmed sensor data.
    """
    def _handle(event: ProcessExited, context: LaunchContext) -> Optional[List[Action]]:
        if event.returncode == 0:
            return next_actions
        return [
            LogInfo(
                msg=f"[navigation] {description} exited with code {event.returncode} "
                    "instead of 0 - aborting startup of downstream nodes."
            )
        ]
    return _handle


def _launch_setup(context: LaunchContext) -> List[Action]:
    use_sim_time = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    use_sim_time_str = "true" if use_sim_time else "false"

    namespace_val = LaunchConfiguration("rover_namespace")
    rplidar_params_file_val = LaunchConfiguration("rplidar_params_file")
    scan_filter_params_file_val = LaunchConfiguration("scan_filter_params_file")
    nav2_params_file_val = LaunchConfiguration("nav2_params_file")
    slam_params_file_val = LaunchConfiguration("slam_params_file")

    lidar_launch = include_launch("rover_sensors", "rplidar_s2.launch.py", {
        "config_path": rplidar_params_file_val,
    })

    scan_filter_launch = include_launch("rover_sensors", "scan_filter.launch.py", {
        "config_path": scan_filter_params_file_val,
        "use_sim_time": use_sim_time_str,
    })

    if use_sim_time:
        lidar_reminder = LogInfo(
            msg="[navigation] Simulation: starting the scan filter on the Gazebo RPLIDAR scan. "
                "Waiting for scans below."
        )
        zed2i_reminder = LogInfo(
            msg="[navigation] Simulation: expecting Gazebo with simulated sensors "
                "(indomitus_sim sim.launch.py rover_sensors:=true). Waiting for its topics below."
        )
        # Gazebo produces zed2i/points but no visual odometry (EKF in sim fuses wheel odom only)
        stereo_topics = ["zed2i/points"]
    else:
        lidar_reminder = LogInfo(
            msg="[navigation] Starting the RPLIDAR + scan filter pipeline. Waiting for scans "
                "below."
        )

        # This launch file no longer starts the ZED2i camera itself (see cameras.launch.py's
        # `zed2i_mode` argument) - it only waits for the topics the camera produces in 'nav' mode.
        zed2i_reminder = LogInfo(
            msg="[navigation] Expecting the ZED2i camera to already be running in 'nav' mode "
                "(cameras.launch.py zed2i_mode:=nav). Waiting for its topics below."
        )
        stereo_topics = ["zed2i/points", "zed2i/odom"]

    wait_for_lidar = ExecuteProcess(
        cmd=_wait_for_topic_cmd(
            namespace_val,
            "rplidar/scan_filtered",
            "[navigation] Waiting for RPLIDAR scan filter (topic rplidar/scan_filtered)...",
            "3",  # seconds between messages
        ),
        output="screen",
    )

    wait_for_stereo_camera = ExecuteProcess(
        cmd=_wait_for_topic_cmd(
            namespace_val,
            stereo_topics,
            f"[navigation] Waiting for ZED2i topics ({', '.join(stereo_topics)}) "
            + ("- is sim.launch.py running with rover_sensors:=true?" if use_sim_time
               else "- is cameras.launch.py running with zed2i_mode:=nav?"),
            "3",  # seconds between messages
        ),
        output="screen",
    )

    start_nav_and_slam = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=wait_for_stereo_camera,
            on_exit=_on_success(
                "Wait for ZED2i topics",
                [
                    LogInfo(msg="Sensors are online, launching SLAM and Navigation..."),

                    # A fresh push, not a reliance on the outer GroupAction's:
                    # that one is popped as soon as its own action list is
                    # visited, long before this on_exit callback ever fires.
                    GroupAction([
                        PushRosNamespace(namespace_val),

                        include_launch("rover_localization", "slam.launch.py", {
                            "use_sim_time": use_sim_time_str,
                            "config_path": slam_params_file_val,
                        }),

                        include_launch("rover_navigation", "nav2.launch.py", {
                            "use_sim_time": use_sim_time_str,
                            "cmd_vel_topic": "cmd_vel_nav",
                            "rover_namespace": namespace_val,
                            "params_file": nav2_params_file_val,
                        }),
                    ]),
                ]
            )
        )
    )

    start_camera_wait = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=wait_for_lidar,
            on_exit=_on_success("Wait for RPLIDAR scan filter", [wait_for_stereo_camera])
        )
    )

    return [
        GroupAction([
            PushRosNamespace(namespace_val),

            # In sim the scan comes from Gazebo instead of the driver
            *([] if use_sim_time else [lidar_launch]),
            scan_filter_launch,

            lidar_reminder,
            zed2i_reminder,
            wait_for_lidar,
            start_camera_wait,
            start_nav_and_slam,
        ]),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        *_declare_launch_arguments(),
        OpaqueFunction(function=_launch_setup),
    ])
