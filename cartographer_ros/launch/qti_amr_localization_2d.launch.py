# Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause-Clear

import os
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    package_share_amr_carto = FindPackageShare(package='cartographer_ros').find('cartographer_ros')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    resolution = LaunchConfiguration('resolution', default='0.05')

    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')

    configuration_directory = LaunchConfiguration('configuration_directory',default= os.path.join(package_share_amr_carto, 'configuration_files') )

    configuration_basename = LaunchConfiguration('configuration_basename', default='qti_amr_localization_2d.lua')
    
    # pbstream file
    load_state_filename = LaunchConfiguration('load_state_filename', default= os.path.join(package_share_amr_carto, 'map', 'demo_map.pbstream'))


    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', configuration_directory,
                   '-configuration_basename', configuration_basename,
                   '-load_state_filename', load_state_filename],
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', resolution, 
                   '-publish_period_sec', publish_period_sec,
                #    '-include_unfrozen_submaps', false,
                #    '-include_frozen_submaps', true,
                   ]
    )

    ld = LaunchDescription()
    ld.add_action(cartographer_node)
    ld.add_action(occupancy_grid_node)


    return ld