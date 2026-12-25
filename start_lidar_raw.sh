#!/bin/bash
source /opt/ros/noetic/setup.bash
source /home/clbrobot/goolge_ws/install_isolated/setup.bash
source /home/clbrobot/catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11311
export ROS_HOSTNAME=localhost
unset ROS_IP
exec python3 /home/clbrobot/radar_raw_publisher.py
