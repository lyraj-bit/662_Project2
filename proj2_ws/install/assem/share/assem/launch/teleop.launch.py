from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # The keyboard node is NOT launched here: it needs its own terminal (real TTY).
    return LaunchDescription([
        Node(
            package='assem',
            executable='teleop_ik_node.py',
            name='teleop_ik_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                # 'tool_length': 0.10,     # pen tip beyond tool0 [m]
                # 'limit_z_down': 0.20,    # how far below HOME the canvas surface is [m]
            }],
        ),
    ])