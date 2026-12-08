#!/usr/bin/env python3
"""Track A: primitives_node alone, flying PX4 through MAVROS, with its action servers.

  ros2 launch drone_primitives primitives_launch.py [flight_profile:=sim] [enforce_limits:=true]

Then, in a second shell, either call single primitives:

  ros2 action send_goal /primitives/takeoff drone_interfaces/action/Primitive '{duration: 6.0}' --feedback
  ros2 action send_goal /primitives/ascend  drone_interfaces/action/Primitive '{params_json: "{\"dz\": 0.2}", duration: 2.0}' --feedback
  ros2 action send_goal /primitives/land    drone_interfaces/action/Primitive '{}'

or run the 10-run checkpoint:  ros2 run drone_primitives sim_runner --out /data/primitives
(add --sweep for the minimum durations, and relaunch with enforce_limits:=false).

The LX's altitude_pid_node must NOT be running (both would publish setpoints).

In the Duckiematrix, true_pose:=true (the default) also starts matrix_pose_bridge
and holds position on the simulator's true pose (/matrix/true_pose); translate,
side_step and circle are scored from it. Use true_pose:=false on the physical drone.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PROJECT = os.environ.get("DT_PROJECT_PATH", ".")


def generate_launch_description():
    def arg(name, typ=str):
        return ParameterValue(LaunchConfiguration(name), value_type=typ)

    cfg = LaunchConfiguration("config_path")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config_path", default_value=os.path.join(PROJECT, "assets", "config")),
            DeclareLaunchArgument("flight_profile", default_value="sim"),
            DeclareLaunchArgument("hover_altitude", default_value="0.8"),
            DeclareLaunchArgument("enforce_limits", default_value="true"),
            DeclareLaunchArgument("true_pose", default_value="true",
                                  description="Duckiematrix only: hold position on the simulator's true pose "
                                              "(starts matrix_pose_bridge). false on the physical drone."),
            DeclareLaunchArgument("matrix_url", default_value="http://host.docker.internal:7501"),
            DeclareLaunchArgument("pose_topic", default_value="",
                                  description="Optional PoseStamped for closed-loop xy (set by true_pose)."),
            SetLaunchConfiguration("pose_topic", "/matrix/true_pose", condition=IfCondition(LaunchConfiguration("true_pose"))),
            Node(
                condition=IfCondition(LaunchConfiguration("true_pose")),
                package="drone_primitives",
                executable="matrix_pose_bridge",
                name="matrix_pose_bridge",
                output="screen",
                emulate_tty=True,
                parameters=[{"url": arg("matrix_url"), "topic": "/matrix/true_pose"}],
            ),
            DeclareLaunchArgument(
                "range_topic",
                default_value="/" + os.environ.get("VEHICLE_NAME", "dd24") + "/bottom_tof_driver_node/range",
            ),
            Node(
                package="drone_primitives",
                executable="primitives_node",
                name="primitives_node",
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "backend": "mavros",
                        "config_path": ParameterValue(PathJoinSubstitution([cfg, "limits.yaml"]), value_type=str),
                        "flight_config": ParameterValue(PathJoinSubstitution([cfg, "flight.yaml"]), value_type=str),
                        "flight_profile": arg("flight_profile"),
                        "hover_altitude": arg("hover_altitude", float),
                        "enforce_limits": arg("enforce_limits", bool),
                        "range_topic": arg("range_topic"),
                        "pose_topic": arg("pose_topic"),
                    }
                ],
            ),
        ]
    )
