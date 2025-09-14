#!/usr/bin/env python3
"""
Simulated Door Node Script

This script provides the main entry point for running the CGH simulated door
system as a ROS2 node. It can be configured via command line arguments or
configuration files.
"""

import sys
import argparse
import signal
import time
from pathlib import Path

import rclpy
from rclpy.utilities import remove_ros_args

from cgh_simulated_door.door_simulator import DoorSimulator


def signal_handler(signum, frame):
    """Handle shutdown signals gracefully."""
    print(f"\nReceived signal {signum}, shutting down...")
    sys.exit(0)


def main(argv=sys.argv):
    """Main function for the simulated door node."""
    # Set up signal handlers
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    # Initialize ROS2
    rclpy.init(args=argv)
    
    # Parse command line arguments
    args_without_ros = remove_ros_args(argv)
    parser = argparse.ArgumentParser(
        prog="simulated_door_node",
        description="CGH Simulated Door Node - Provides simulated door functionality for RMF system"
    )
    
    parser.add_argument(
        "-c", "--config", 
        type=str, 
        help="Path to configuration file (YAML format)"
    )
    
    parser.add_argument(
        "--simulation-rate", 
        type=float, 
        default=10.0,
        help="Simulation update rate in Hz (default: 10.0)"
    )
    
    parser.add_argument(
        "--publish-rate", 
        type=float, 
        default=1.0,
        help="State publishing rate in Hz (default: 1.0)"
    )
    
    parser.add_argument(
        "--verbose", 
        action="store_true",
        help="Enable verbose logging"
    )
    
    parser.add_argument(
        "--test-mode", 
        action="store_true",
        help="Run in test mode with sample doors"
    )
    
    args = parser.parse_args(args_without_ros[1:])
    
    try:
        # Create and configure the door simulator
        simulator = DoorSimulator(config_file=args.config)
        
        # Override configuration if specified
        if args.simulation_rate != 10.0:
            simulator.simulation_rate = args.simulation_rate
            simulator.door_controller.update_rate = args.simulation_rate
            simulator.door_controller.update_interval = 1.0 / args.simulation_rate
            
        if args.publish_rate != 1.0:
            simulator.publish_rate = args.publish_rate
        
        # Add test doors if in test mode
        if args.test_mode:
            from cgh_simulated_door.door_model import SimulatedDoor, DoorType, DoorGeometry
            
            # Create a test door
            test_geometry = DoorGeometry(
                v1_x=0.0, v1_y=0.0,
                v2_x=2.0, v2_y=0.0,
                height=2.2, thickness=0.03
            )
            
            test_door = SimulatedDoor(
                name="test_door",
                door_type=DoorType.SINGLE_SLIDING,
                geometry=test_geometry,
                open_duration=2.0,
                close_duration=2.0
            )
            
            simulator.add_door(test_door)
            print("Added test door: test_door")
        
        print(f"Simulated Door Node started with:")
        print(f"  - Configuration file: {args.config or 'default'}")
        print(f"  - Simulation rate: {simulator.simulation_rate} Hz")
        print(f"  - Publish rate: {simulator.publish_rate} Hz")
        print(f"  - Total doors: {len(simulator.doors)}")
        print(f"  - Door names: {list(simulator.doors.keys())}")
        
        # Spin the node
        rclpy.spin(simulator)
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"Error in simulated door node: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Clean up
        if 'simulator' in locals():
            simulator.destroy_node()
        rclpy.shutdown()
        print("Simulated Door Node shutdown complete")


if __name__ == '__main__':
    main(sys.argv)
