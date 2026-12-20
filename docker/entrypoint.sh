#!/bin/bash
# Source ROS and the catkin workspace, then run the given command.
set -e
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
exec "$@"
