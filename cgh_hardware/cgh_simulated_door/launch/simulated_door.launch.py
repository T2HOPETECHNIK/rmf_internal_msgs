#!/usr/bin/env python3
"""
Launch file for CGH Simulated Door Package

This launch file starts the simulated door system with optional
configuration and monitoring tools.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():
    """Generate the launch description."""
    
    # Launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='',
        description='Path to configuration file for simulated doors'
    )
    
    simulation_rate_arg = DeclareLaunchArgument(
        'simulation_rate',
        default_value='10.0',
        description='Simulation update rate in Hz'
    )
    
    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='1.0',
        description='State publishing rate in Hz'
    )
    
    enable_monitor_arg = DeclareLaunchArgument(
        'enable_monitor',
        default_value='false',
        description='Enable door state monitoring'
    )
    
    enable_controller_arg = DeclareLaunchArgument(
        'enable_controller',
        default_value='false',
        description='Enable interactive door controller'
    )
    
    test_mode_arg = DeclareLaunchArgument(
        'test_mode',
        default_value='false',
        description='Run in test mode with sample doors'
    )
    
    # Get package share directory
    pkg_share = FindPackageShare('cgh_simulated_door')
    
    # Main simulated door node
    simulated_door_node = Node(
        package='cgh_simulated_door',
        executable='simulated_door_node.py',
        name='cgh_simulated_door',
        output='screen',
        parameters=[{
            'config_file': LaunchConfiguration('config_file'),
            'simulation_rate': LaunchConfiguration('simulation_rate'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'test_mode': LaunchConfiguration('test_mode')
        }],
        arguments=[
            '--simulation-rate', LaunchConfiguration('simulation_rate'),
            '--publish-rate', LaunchConfiguration('publish_rate')
        ]
    )
    
    # Door monitor node (optional)
    door_monitor_node = Node(
        package='cgh_simulated_door',
        executable='door_monitor.py',
        name='door_monitor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_monitor')),
        arguments=['--mode', 'table', '--interval', '1.0']
    )
    
    # Door controller node (optional)
    door_controller_node = Node(
        package='cgh_simulated_door',
        executable='door_controller.py',
        name='door_controller',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_controller'))
    )
    
    # Log info about the launch
    launch_info = LogInfo(
        msg=[
            "Launching CGH Simulated Door System with:",
            "  - Config file: ", LaunchConfiguration('config_file'), "\n",
            "  - Simulation rate: ", LaunchConfiguration('simulation_rate'), " Hz\n",
            "  - Publish rate: ", LaunchConfiguration('publish_rate'), " Hz\n",
            "  - Test mode: ", LaunchConfiguration('test_mode'), "\n",
            "  - Monitor enabled: ", LaunchConfiguration('enable_monitor'), "\n",
            "  - Controller enabled: ", LaunchConfiguration('enable_controller'), "\n"
        ]
    )
    
    return LaunchDescription([
        # Launch arguments
        config_file_arg,
        simulation_rate_arg,
        publish_rate_arg,
        enable_monitor_arg,
        enable_controller_arg,
        test_mode_arg,
        
        # Log launch information
        launch_info,
        
        # Nodes
        simulated_door_node,
        door_monitor_node,
        door_controller_node,
    ])
