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
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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
            DeclareLaunchArgument("hover_altitude", default_value="0.7"),
            DeclareLaunchArgument("enforce_limits", default_value="true"),
            DeclareLaunchArgument("pose_topic", default_value="",
                                  description="Optional PoseStamped (e.g. /mavros/local_position/pose) for closed-loop xy."),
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
