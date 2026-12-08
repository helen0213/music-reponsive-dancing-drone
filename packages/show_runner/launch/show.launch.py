#!/usr/bin/env python3
"""Start safety_node, primitives_node and player_node.

ros2 launch show_runner show.launch.py \
    schedule_path:=/path/to/schedule.json config_path:=/path/to/assets/config

config_path is a DIRECTORY containing limits.yaml, latency.yaml and flight.yaml.
primitives_node flies PX4 through MAVROS by default (backend:=mavros,
flight_profile:=sim|physical); stop the LX altitude_pid_node first.
In the Duckiematrix, true_pose:=true (the default) also starts
matrix_pose_bridge and gives primitives_node the simulator's true pose
(/matrix/true_pose) to hold position: without it the virtual drone drifts
metres per minute. Use true_pose:=false on the physical drone.
Audio is not a parameter: the music is played externally (phone) and the
laptop sends the start signal on show/start_at (or manually on show/start_in).
"""

import os

from launch import LaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PROJECT = os.environ.get("DT_PROJECT_PATH", ".")


def generate_launch_description():
    def as_str(name):  # keep paths (or an empty log_dir) from being parsed as YAML
        return ParameterValue(LaunchConfiguration(name), value_type=str)

    schedule_path = as_str("schedule_path")
    config_path = as_str("config_path")
    limits_file = PathJoinSubstitution([LaunchConfiguration("config_path"), "limits.yaml"])
    flight_file = PathJoinSubstitution([LaunchConfiguration("config_path"), "flight.yaml"])
    hover_altitude = ParameterValue(LaunchConfiguration("hover_altitude"), value_type=float)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "schedule_path",
                default_value=os.path.join(PROJECT, "assets", "music", "heat_waves_clip.schedule.json"),
                description="schedule.json to play (default: Heat Waves full palette, the demo).",
            ),
            DeclareLaunchArgument(
                "config_path",
                default_value=os.path.join(PROJECT, "assets", "config"),
                description="Directory containing limits.yaml and latency.yaml.",
            ),
            DeclareLaunchArgument("hover_altitude", default_value="0.8", description="Takeoff altitude, m."),
            DeclareLaunchArgument("range_topic", default_value="/" + os.environ.get("VEHICLE_NAME", "dd24")
                                  + "/bottom_tof_driver_node/range"),
            DeclareLaunchArgument("log_dir", default_value="", description="Where the player writes its CSV log."),
            DeclareLaunchArgument("backend", default_value="mavros",
                                  description="primitives_node backend: mavros (fly PX4) or none (log only)."),
            DeclareLaunchArgument("flight_profile", default_value="sim",
                                  description="Section of <config_path>/flight.yaml: sim or physical."),
            Node(
                package="show_runner",
                executable="safety_node",
                name="safety_node",
                output="screen",
                emulate_tty=True,
                parameters=[{"config_path": ParameterValue(limits_file, value_type=str), "hover_altitude": hover_altitude}],
            ),
            DeclareLaunchArgument("model_sim", default_value="false",
                                  description="Run a local altitude response model in place of the drone."),
            SetLaunchConfiguration("range_topic", "/show/model_range", condition=IfCondition(LaunchConfiguration("model_sim"))),
            DeclareLaunchArgument("true_pose", default_value="true",
                                  description="Duckiematrix only: hold position on the simulator's true pose "
                                              "(starts matrix_pose_bridge). false on the physical drone."),
            DeclareLaunchArgument("matrix_url", default_value="http://host.docker.internal:7501",
                                  description="Duckiematrix engine's world-side server, for matrix_pose_bridge."),
            DeclareLaunchArgument("pose_topic", default_value="",
                                  description="PoseStamped for the horizontal hold (set by true_pose)."),
            SetLaunchConfiguration("pose_topic", "/matrix/true_pose", condition=IfCondition(LaunchConfiguration("true_pose"))),
            Node(
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration("true_pose"), "' == 'true' and '",
                                                        LaunchConfiguration("model_sim"), "' != 'true'"])),
                package="drone_primitives",
                executable="matrix_pose_bridge",
                name="matrix_pose_bridge",
                output="screen",
                emulate_tty=True,
                parameters=[{"url": as_str("matrix_url"), "topic": "/matrix/true_pose"}],
            ),
            Node(
                condition=IfCondition(LaunchConfiguration("model_sim")),
                package="show_runner", executable="altitude_model", output="screen",
                parameters=[{"config_path": ParameterValue(limits_file, value_type=str),
                             "hover_altitude": hover_altitude}],
            ),
            Node(
                condition=UnlessCondition(LaunchConfiguration("model_sim")),
                package="drone_primitives",
                executable="primitives_node",
                name="primitives_node",
                output="screen",
                emulate_tty=True,
                parameters=[{"config_path": ParameterValue(limits_file, value_type=str), "hover_altitude": hover_altitude,
                             "backend": as_str("backend"), "range_topic": as_str("range_topic"),
                             "flight_config": ParameterValue(flight_file, value_type=str),
                             "flight_profile": as_str("flight_profile"), "pose_topic": as_str("pose_topic")}],
            ),
            Node(
                package="show_runner",
                executable="player_node",
                name="player_node",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "schedule_path": schedule_path,
                        "range_topic": as_str("range_topic"),
                        "config_path": config_path,
                        "log_dir": as_str("log_dir"),
                    }
                ],
            ),
        ]
    )
