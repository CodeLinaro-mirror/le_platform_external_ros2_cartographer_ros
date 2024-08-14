# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

while true
do
echo "
==================================================
Please Enter the corresponding number or exit
0) START_MAPPING
1) FINISH_MAPPING
2) SAVE_MAP
3) LOAD_MAP
4) START_LOCALIZATION
5) VALIDATE_RELOCALIZATION
q) QUIT
=================================================="
read choose
case $choose in
    0) ros2 service call /qrb_slam_command qrb_ros_slam_msgs/srv/SlamCommand "{command_id: 0}";;
    1) ros2 service call /qrb_slam_command qrb_ros_slam_msgs/srv/SlamCommand "{command_id: 1}";;
    2) ros2 service call /qrb_slam_command qrb_ros_slam_msgs/srv/SlamCommand "{command_id: 2}";;
    3) ros2 service call /qrb_slam_command qrb_ros_slam_msgs/srv/SlamCommand "{command_id: 3}";;
    4) ros2 service call /qrb_slam_command qrb_ros_slam_msgs/srv/SlamCommand "{command_id: 4}";;
    5) ros2 service call /qrb_slam_command qrb_ros_slam_msgs/srv/SlamCommand "{command_id: 5}";;
    q) break;;
esac
done