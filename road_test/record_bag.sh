#!/usr/bin/env bash
# Record a road-test bag with the same ROS env as road_test.sh (avoids the empty-bag discovery problem).
# Before driving, check the output lists "Subscribed to topic '/dbw/accel_cmd'", '/filter/velocity' and '/gnss'.
# Cameras: the three roof cameras are published by the BEV (~/data_acquisition/code/CamBEV/run_bev.sh) -- the BEV
# owns the camera devices, so camera images are only in the bag while run_bev.sh is running.
# Start run_bev.sh (any order) and check for "Subscribed to topic '/bev/camera/middle/compressed'".
# Adds roughly 2-3 MB/s (JPEG, 3 x 640x480 @ ~20 fps).
#   ./record_bag.sh              -> rosbag2_<date-time> in this folder
#   ./record_bag.sh extra/topic  -> extra topics are appended
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd "$(dirname "$0")"
# Record DBW (row 1), ouster lidar and imu (row 2), xsens gps, pose, imu, 3 direction velocity (row 3), 3 roof cameras (row 4).
exec ros2 bag record \
  /dbw/accel_cmd /dbw/brake_cmd /dbw/status /dbw/state /dbw/engaged /dbw/steering_cmd /dbw/steering_meas /dbw/ads_brake_v /dbw/ads_steer_v /dbw/brake_meas /speed_pid/u /speed_pid/speed_meas \
  /ouster/points /ouster/imu \
  /gnss /gnss_pose /imu/data /filter/velocity /filter/positionlla \
  /bev/camera/left/compressed /bev/camera/middle/compressed /bev/camera/right/compressed /bev/path_obstacle \
  /rosout   "$@"
