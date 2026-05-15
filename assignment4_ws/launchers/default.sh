#!/bin/bash

source /opt/ros/${ROS_DISTRO}/setup.bash
source /code/catkin_ws/devel/setup.bash

# Use VEHICLE_NAME from environment (set by DTS)
export VEHICLE_NAME=${VEHICLE_NAME:-duckiebot}

echo "Starting path_planner for vehicle: ${VEHICLE_NAME}"

roslaunch path_planner path_planner.launch veh:=${VEHICLE_NAME}
