#!/usr/bin/env python3
"""
Door Monitor Script for CGH Simulated Doors

This script provides real-time monitoring of simulated door states and
can be used for debugging and system monitoring.
"""

import sys
import time
import argparse
import signal
from typing import Dict, Optional
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from rclpy.qos import QoSProfile, ReliabilityPolicy

from rmf_door_msgs.msg import DoorState, DoorMode
from std_msgs.msg import String


class DoorMonitor(Node):
    """
    Real-time door state monitor for simulated doors.
    
    This node continuously monitors door states and provides
    real-time updates and statistics.
    """
    
    def __init__(self, display_mode: str = 'simple'):
        """
        Initialize the door monitor.
        
        Args:
            display_mode: Display mode ('simple', 'detailed', 'table')
        """
        super().__init__('door_monitor')
        
        self.display_mode = display_mode
        self.door_states: Dict[str, DoorState] = {}
        self.door_info: Dict[str, dict] = {}
        self.state_history: Dict[str, list] = {}
        self.max_history = 100
        
        # Statistics
        self.start_time = time.time()
        self.total_state_changes = 0
        
        # Set up ROS2 communication
        self._setup_ros2()
        
        # Display setup
        self.last_display_time = 0
        self.display_interval = 1.0  # seconds
        
        print(f"CGH Simulated Door Monitor (Mode: {display_mode})")
        print("Press Ctrl+C to exit")
        print()
    
    def _setup_ros2(self):
        """Set up ROS2 subscribers."""
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            depth=10
        )
        
        # Subscribe to door states
        self.door_states_sub = self.create_subscription(
            DoorState, 'door_states', self._door_state_callback, qos)
        
        # Subscribe to door info
        self.door_info_sub = self.create_subscription(
            String, 'door_info', self._door_info_callback, qos)
        
        self.get_logger().info("Door monitor initialized")
    
    def _door_state_callback(self, msg: DoorState):
        """Handle door state messages."""
        door_name = msg.door_name
        old_state = self.door_states.get(door_name)
        
        # Update current state
        self.door_states[door_name] = msg
        
        # Track state changes
        if old_state is None or old_state.current_mode.value != msg.current_mode.value:
            self.total_state_changes += 1
            
            # Add to history
            if door_name not in self.state_history:
                self.state_history[door_name] = []
            
            history_entry = {
                'timestamp': time.time(),
                'old_state': old_state.current_mode.value if old_state else None,
                'new_state': msg.current_mode.value,
                'time': msg.door_time
            }
            
            self.state_history[door_name].append(history_entry)
            
            # Keep history size manageable
            if len(self.state_history[door_name]) > self.max_history:
                self.state_history[door_name].pop(0)
            
            # Print state change immediately
            self._print_state_change(door_name, old_state, msg)
    
    def _door_info_callback(self, msg: String):
        """Handle door info messages."""
        try:
            import ast
            info = ast.literal_eval(msg.data)
            self.door_info.update(info)
        except Exception as e:
            self.get_logger().warning(f"Failed to parse door info: {e}")
    
    def _print_state_change(self, door_name: str, old_state: Optional[DoorState], new_state: DoorState):
        """Print a door state change."""
        if old_state is None:
            old_state_name = "UNKNOWN"
        else:
            old_state_name = self._get_state_name(old_state.current_mode.value)
        
        new_state_name = self._get_state_name(new_state.current_mode.value)
        timestamp = datetime.now().strftime("%H:%M:%S")
        
        print(f"[{timestamp}] {door_name}: {old_state_name} -> {new_state_name}")
    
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
    
    def _get_state_color(self, state_value: int) -> str:
        """Get color code for state display."""
        colors = {
            DoorMode.MODE_CLOSED: "\033[91m",    # Red
            DoorMode.MODE_MOVING: "\033[93m",    # Yellow
            DoorMode.MODE_OPEN: "\033[92m",      # Green
            DoorMode.MODE_OFFLINE: "\033[90m",   # Gray
            DoorMode.MODE_UNKNOWN: "\033[95m"    # Magenta
        }
        return colors.get(state_value, "\033[0m")
    
    def display_status(self):
        """Display current door status."""
        current_time = time.time()
        
        # Check if it's time to display
        if current_time - self.last_display_time < self.display_interval:
            return
        
        self.last_display_time = current_time
        
        # Clear screen (simple approach)
        print("\033[2J\033[H")  # Clear screen and move cursor to top
        
        # Display header
        uptime = current_time - self.start_time
        print(f"CGH Simulated Door Monitor - Uptime: {uptime:.1f}s")
        print(f"Total State Changes: {self.total_state_changes}")
        print(f"Active Doors: {len(self.door_states)}")
        print(f"Display Mode: {self.display_mode}")
        print("-" * 80)
        
        if not self.door_states:
            print("No doors available")
            return
        
        # Display based on mode
        if self.display_mode == 'simple':
            self._display_simple()
        elif self.display_mode == 'detailed':
            self._display_detailed()
        elif self.display_mode == 'table':
            self._display_table()
        
        # Display footer
        print("-" * 80)
        print(f"Last Update: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        print("Press Ctrl+C to exit")
    
    def _display_simple(self):
        """Display simple door status."""
        for door_name in sorted(self.door_states.keys()):
            state = self.door_states[door_name]
            state_name = self._get_state_name(state.current_mode.value)
            color = self._get_state_color(state.current_mode.value)
            reset_color = "\033[0m"
            
            print(f"{door_name}: {color}{state_name}{reset_color}")
    
    def _display_detailed(self):
        """Display detailed door information."""
        for door_name in sorted(self.door_states.keys()):
            state = self.door_states[door_name]
            state_name = self._get_state_name(state.current_mode.value)
            color = self._get_state_color(state.current_mode.value)
            reset_color = "\033[0m"
            
            print(f"Door: {door_name}")
            print(f"  State: {color}{state_name}{reset_color}")
            print(f"  Time: {state.door_time.sec}.{state.door_time.nanosec:09d}")
            
            # Show history
            if door_name in self.state_history:
                recent_changes = self.state_history[door_name][-5:]  # Last 5 changes
                if recent_changes:
                    print("  Recent Changes:")
                    for change in recent_changes:
                        change_time = datetime.fromtimestamp(change['timestamp']).strftime("%H:%M:%S")
                        old_state = self._get_state_name(change['old_state']) if change['old_state'] is not None else "UNKNOWN"
                        new_state = self._get_state_name(change['new_state'])
                        print(f"    {change_time}: {old_state} -> {new_state}")
            
            print()
    
    def _display_table(self):
        """Display door status in table format."""
        # Table header
        print(f"{'Door Name':<20} {'State':<10} {'Last Update':<20} {'Changes':<8}")
        print("-" * 80)
        
        for door_name in sorted(self.door_states.keys()):
            state = self.door_states[door_name]
            state_name = self._get_state_name(state.current_mode.value)
            color = self._get_state_color(state.current_mode.value)
            reset_color = "\033[0m"
            
            # Format time
            time_str = f"{state.door_time.sec}.{state.door_time.nanosec:09d}"
            
            # Count changes
            change_count = len(self.state_history.get(door_name, []))
            
            print(f"{door_name:<20} {color}{state_name:<10}{reset_color} {time_str:<20} {change_count:<8}")
    
    def get_statistics(self) -> dict:
        """Get monitoring statistics."""
        stats = {
            'uptime': time.time() - self.start_time,
            'total_doors': len(self.door_states),
            'total_state_changes': self.total_state_changes,
            'door_states': {},
            'state_distribution': {}
        }
        
        # Door-specific stats
        for door_name, state in self.door_states.items():
            stats['door_states'][door_name] = {
                'current_state': self._get_state_name(state.current_mode.value),
                'change_count': len(self.state_history.get(door_name, [])),
                'last_change': self.state_history.get(door_name, [{}])[-1] if self.state_history.get(door_name) else None
            }
        
        # State distribution
        state_counts = {}
        for state in self.door_states.values():
            state_name = self._get_state_name(state.current_mode.value)
            state_counts[state_name] = state_counts.get(state_name, 0) + 1
        
        stats['state_distribution'] = state_counts
        
        return stats
    
    def run(self):
        """Main run loop for the monitor."""
        try:
            while True:
                # Display status
                self.display_status()
                
                # Sleep briefly
                time.sleep(0.1)
                
        except KeyboardInterrupt:
            print("\nShutting down door monitor...")
        except Exception as e:
            print(f"Error in door monitor: {e}")
            import traceback
            traceback.print_exc()
    
    def destroy_node(self):
        """Clean up the node."""
        # Print final statistics
        stats = self.get_statistics()
        print("\nFinal Statistics:")
        print(f"  Uptime: {stats['uptime']:.1f} seconds")
        print(f"  Total Doors: {stats['total_doors']}")
        print(f"  Total State Changes: {stats['total_state_changes']}")
        print(f"  State Distribution: {stats['state_distribution']}")
        
        super().destroy_node()


def main(argv=sys.argv):
    """Main function for the door monitor script."""
    # Parse command line arguments
    args_without_ros = remove_ros_args(argv)
    parser = argparse.ArgumentParser(
        prog="door_monitor",
        description="Monitor simulated door states in real-time"
    )
    
    parser.add_argument(
        "--mode", 
        choices=['simple', 'detailed', 'table'],
        default='simple',
        help="Display mode (default: simple)"
    )
    
    parser.add_argument(
        "--interval", 
        type=float,
        default=1.0,
        help="Display update interval in seconds (default: 1.0)"
    )
    
    args = parser.parse_args(args_without_ros[1:])
    
    # Set up signal handlers
    def signal_handler(signum, frame):
        print(f"\nReceived signal {signum}, shutting down...")
        sys.exit(0)
    
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    
    # Initialize ROS2
    rclpy.init(args=argv)
    
    try:
        # Create and run the monitor
        monitor = DoorMonitor(display_mode=args.mode)
        monitor.display_interval = args.interval
        monitor.run()
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        print(f"Error in door monitor: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # Clean up
        if 'monitor' in locals():
            monitor.destroy_node()
        rclpy.shutdown()
        print("Door Monitor shutdown complete")


if __name__ == '__main__':
    main(sys.argv)
