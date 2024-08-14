# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

#!/bin/bash

ws_dir=$(dirname $(dirname $(pwd)))
echo "Workspace DIR: $ws_dir"

source $ws_dir/install/setup.sh

map_dir="$ws_dir/install/cartographer_ros/share/cartographer_ros/map"
map_name="demo_map"
echo "Map DIR: $map_dir"

if [ ! -d "$map_dir" ];then
  echo "Folder does not exist, creating folder ...."
  mkdir -p $map_dir
fi


# finish slam
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"

# make pbstream
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '$map_dir/$map_name.pbstream'}"

# pbstream to map
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
-pbstream_filename=$map_dir/$map_name.pbstream \
-map_filestem=$map_dir/$map_name \
-resolution=0.05



