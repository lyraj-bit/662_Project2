#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os
import time
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,ExecuteProcess,RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    # Get Gazebo ROS interface package
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Get the location for empty world
    # world = os.path.join(
    #     get_package_share_directory('assem'),
    #     'worlds',
    #     'empty_world.world'
    # )

    pkg_assem = get_package_share_directory('assem')
    with open(os.path.join(pkg_assem, 'worlds', 'empty_world.world')) as f:
        text = f.read().replace('@MATERIALS_DIR@', os.path.join(pkg_assem, 'materials'))

    world = os.path.join(tempfile.gettempdir(), 'assem_world.world')
    
    with open(world, 'w') as f:
        f.write(text)

    # Launch Description to run Gazebo Server
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world, 'verbose' : 'true'}.items()
    )
    # Launch Description to run Gazebo Client
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    # Get the package directory 
    pkg_assem_gazebo = get_package_share_directory('assem')

   

    # Launch Decription to Spawn Robot Model 
    spawn_robot_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_assem_gazebo, 'launch',
                         'spawn_robot_ros2.launch.py'),
        )
    )    

    # Launch Description 
    return LaunchDescription([
        gzserver_cmd,
        TimerAction(period=3.0, actions=[gzclient_cmd]), # wait for 3 seconds before launching gzclient
        spawn_robot_world
    ])