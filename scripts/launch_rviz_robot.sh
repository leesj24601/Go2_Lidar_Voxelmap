#!/bin/bash
# Launch robot_state_publisher for Go2 RViz visualization

# Source ROS 2
source /opt/ros/humble/setup.bash

# Set package path for mesh files
export AMENT_PREFIX_PATH="/home/cvr/omni-mcp/go2_slam/assets/unitree_ros/robots:$AMENT_PREFIX_PATH"

# URDF path
URDF_PATH="/home/cvr/omni-mcp/go2_slam/assets/unitree_ros/robots/go2_description/urdf/go2_description.urdf"

echo "========================================"
echo "  Go2 Robot State Publisher for RViz"
echo "========================================"
echo "URDF: $URDF_PATH"
echo ""

# Run robot_state_publisher
ros2 run robot_state_publisher robot_state_publisher \
    --ros-args -p robot_description:="$(cat $URDF_PATH)"
