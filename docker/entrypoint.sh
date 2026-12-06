#!/bin/bash
# Source ROS + workspace; ROS 1 master on port 11300+ROS_DOMAIN_ID (avoid clashes on shared hosts)
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-$((11300 + ROS_DOMAIN_ID))}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT}
export ROS_HOSTNAME=localhost
exec "$@"
