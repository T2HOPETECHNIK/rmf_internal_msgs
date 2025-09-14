#!/usr/bin/env python3
"""
Door Controller Script for CGH Simulated Doors

This script provides an interactive interface for controlling simulated doors
via ROS2 topics. It can be used for testing and demonstration purposes.
"""

import sys
import time
import argparse
import signal
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.qos import QoSProfile, ReliabilityPolicy

from rmf_door_msgs.msg import DoorRequest, DoorState, DoorMode
from std_msgs.msg import String


class DoorControllerScript(Node):
    """
    Interactive door controller for simulated doors.
    
    This node provides a command-line interface for controlling doors
    and monitoring their states.
    """
    
    def __init__(self):
        """Initialize the door controller script."""
        super().__init__('door_controller_script')
        
        # Door state tracking
        self.door_states: Dict[str, DoorState] = {}
        self.door_info: Dict[str, dict] = {}
        
        # Set up ROS2 communication
        self._setup_ros2()
        
        # Command processing
        self.running = True
        self.command_handlers = {
            'help': self._cmd_help,
            'list': self._cmd_list,
            'open': self._cmd_open,
            'close': self._cmd_close,
            'status': self._cmd_status,
            'info': self._cmd_info,
            'monitor': self._cmd_monitor,
            'quit': self._cmd_quit,
            'exit': self._cmd_quit
        }
        
        print("CGH Simulated Door Controller")
        print("Type 'help' for available commands")
        print("Type 'quit' or 'exit' to exit")
        print()
    
    def _setup_ros2(self):
        """Set up ROS2 publishers and subscribers."""
        # Publisher for door requests
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            depth=10
        )
        
        self.door_request_pub = self.create_publisher(
            DoorRequest, 'door_requests', qos)
        
        # Subscriber for door states
        self.door_states_sub = self.create_subscription(
            DoorState, 'door_states', self._door_state_callback, qos)
        
        # Subscriber for door info
        self.door_info_sub = self.create_subscription(
            String, 'door_info', self._door_info_callback, qos)
        
        self.get_logger().info("ROS2 communication set up")
    
    def _door_state_callback(self, msg: DoorState):
        """Handle door state messages."""
        self.door_states[msg.door_name] = msg
        
        # Print state change if monitoring
        if hasattr(self, '_monitoring') and self._monitoring:
            state_name = self._get_state_name(msg.current_mode.value)
            print(f"[{time.strftime('%H:%M:%S')}] {msg.door_name}: {state_name}")
    
    def _door_info_callback(self, msg: String):
        """Handle door info messages."""
        try:
            import ast
            info = ast.literal_eval(msg.data)
            self.door_info.update(info)
        except Exception as e:
            self.get_logger().warning(f"Failed to parse door info: {e}")
    
    def _get_state_name(self, state_value: int) -> str:
        """Convert state value to human-readable name."""
        state_names = {
            DoorMode.MODE_CLOSED: "CLOSED",
            DoorMode.MODE_MOVING: "MOVING",
            DoorMode.MODE_OPEN: "OPEN",
            DoorMode.MODE_OFFLINE: "OFFLINE",
            DoorMode.MODE_UNKNOWN: "UNKNOWN"
        }
        return state_names.get(state_value, f"UNKNOWN({state_value})")
    
    def run(self):
        """Main run loop for the controller."""
        while self.running:
            try:
                # Get user input
                command = input("door> ").strip().lower()
                
                if not command:
                    continue
                
                # Parse and execute command
                parts = command.split()
                cmd = parts[0]
                args = parts[1:] if len(parts) > 1 else []
                
                if cmd in self.command_handlers:
                    self.command_handlers[cmd](args)
                else:
                    print(f"Unknown command: {cmd}")
                    print("Type 'help' for available commands")
                    
            except KeyboardInterrupt:
                print("\nUse 'quit' or 'exit' to exit")
            except EOFError:
                break
            except Exception as e:
                print(f"Error: {e}")
    
    def _cmd_help(self, args):
        """Show help information."""
        print("Available commands:")
        print("  help                    - Show this help")
        print("  list                    - List all available doors")
        print("  open <door_name>        - Open a door")
        print("  close <door_name>       - Close a door")
        print("  status [door_name]      - Show door status")
        print("  info [door_name]        - Show detailed door information")
        print("  monitor                 - Monitor door state changes")
        print("  quit, exit              - Exit the controller")
        print()
        print("Examples:")
        print("  open sim_door_001")
        print("  close sim_door_002")
        print("  status")
        print("  status sim_door_001")
    
    def _cmd_list(self, args):
        """List all available doors."""
        if not self.door_states:
            print("No doors available")
            return
        
        print("Available doors:")
        for door_name in sorted(self.door_states.keys()):
            state = self.door_states[door_name]
            state_name = self._get_state_name(state.current_mode.value)
            print(f"  {door_name}: {state_name}")
    
    def _cmd_open(self, args):
        """Open a door."""
        if not args:
            print("Usage: open <door_name>")
            return
        
        door_name = args[0]
        if door_name not in self.door_states:
            print(f"Door '{door_name}' not found")
            return
        
        # Create and publish door request
        request = DoorRequest()
        request.request_time = self.get_clock().now().to_msg()
        request.requester_id = "door_controller_script"
        request.door_name = door_name
        request.requested_mode.value = DoorMode.MODE_OPEN
        
        self.door_request_pub.publish(request)
        print(f"Requested to open door: {door_name}")
    
    def _cmd_close(self, args):
        """Close a door."""
        if not args:
            print("Usage: close <door_name>")
            return
        
        door_name = args[0]
        if door_name not in self.door_states:
            print(f"Door '{door_name}' not found")
            return
        
        # Create and publish door request
        request = DoorRequest()
        request.request_time = self.get_clock().now().to_msg()
        request.requester_id = "door_controller_script"
        request.door_name = door_name
        request.requested_mode.value = DoorMode.MODE_CLOSED
        
        self.door_request_pub.publish(request)
        print(f"Requested to close door: {door_name}")
    
    def _cmd_status(self, args):
        """Show door status."""
        if not self.door_states:
            print("No doors available")
            return
        
        if args:
            # Show status for specific door
            door_name = args[0]
            if door_name not in self.door_states:
                print(f"Door '{door_name}' not found")
                return
            
            state = self.door_states[door_name]
            state_name = self._get_state_name(state.current_mode.value)
            print(f"Door: {door_name}")
            print(f"  State: {state_name}")
            print(f"  Time: {state.door_time.sec}.{state.door_time.nanosec:09d}")
        else:
            # Show status for all doors
            print("Door Status:")
            for door_name in sorted(self.door_states.keys()):
                state = self.door_states[door_name]
                state_name = self._get_state_name(state.current_mode.value)
                print(f"  {door_name}: {state_name}")
    
    def _cmd_info(self, args):
        """Show detailed door information."""
        if not self.door_info:
            print("No door information available")
            return
        
        if args:
            # Show info for specific door
            door_name = args[0]
            if door_name not in self.door_info:
                print(f"Door '{door_name}' not found in info")
                return
            
            info = self.door_info[door_name]
            print(f"Door Info: {door_name}")
            for key, value in info.items():
                print(f"  {key}: {value}")
        else:
            # Show general info
            print("Door System Information:")
            for key, value in self.door_info.items():
                print(f"  {key}: {value}")
    
    def _cmd_monitor(self, args):
        """Monitor door state changes."""
        if hasattr(self, '_monitoring') and self._monitoring:
            self._monitoring = False
            print("Stopped monitoring door states")
        else:
            self._monitoring = True
            print("Started monitoring door states (press Enter to stop)")
            print("Press Enter to stop monitoring...")
            try:
                input()
                self._monitoring = False
                print("Stopped monitoring door states")
            except KeyboardInterrupt:
                self._monitoring = False
                print("\nStopped monitoring door states")
    
    def _cmd_quit(self, args):
        """Exit the controller."""
        print("Exiting door controller...")
        self.running = False
    
    def destroy_node(self):
        """Clean up the node."""
        super().destroy_node()


def main(argv=sys.argv):
    """Main function for the door controller script."""
    # Set up signal handlers
    def signal_handler(signum, frame):
        print(f"\nReceived signal {signum}, shutting down...")
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    # Initialize ROS2
    rclpy.init(args=argv)
    
    try:
        # Create and run the controller
        controller = DoorControllerScript()
        controller.run()
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"Error in door controller: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Clean up
        if 'controller' in locals():
            controller.destroy_node()
        rclpy.shutdown()
        print("Door Controller shutdown complete")


if __name__ == '__main__':
    main(sys.argv)
