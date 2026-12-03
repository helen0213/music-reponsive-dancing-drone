#!/bin/bash
# Track A: primitives_node flying PX4 through MAVROS, with its action servers.
# Stop the LX altitude_pid_node first (only one node may publish setpoints).

source /environment.sh

# initialize launch file
dt-launchfile-init

# YOUR CODE BELOW THIS LINE
# ----------------------------------------------------------------------------

dt-exec ros2 launch drone_primitives primitives_launch.py "$@"

# ----------------------------------------------------------------------------
# YOUR CODE ABOVE THIS LINE

# wait for app to end
dt-launchfile-join
