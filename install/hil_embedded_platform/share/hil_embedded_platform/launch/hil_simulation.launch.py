#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('hil_embedded_platform')
    
    # Simple robot URDF for HIL testing
    robot_urdf = os.path.join(pkg_dir, 'worlds', 'simple_robot.urdf')
    
    return LaunchDescription([
        # Start Gazebo with ROS factory plugin
        ExecuteProcess(
            cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),
        
        # Spawn robot
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', 'hil_robot', '-file', robot_urdf],
            output='screen'
        ),
        
        # UDP Bridge node
        Node(
            package='hil_embedded_platform',
            executable='udp_bridge',
            name='udp_bridge',
            parameters=[{
                'esp_ip': '192.168.4.1',
                'esp_port': 8888,
                'pc_port': 8889,
                'timeout_ms': 100.0
            }],
            output='screen'
        ),
        
        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            arguments=[robot_urdf]
        ),
        
        # Teleop for manual control
        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            output='screen',
            prefix='xterm -e'
        )
    ])
