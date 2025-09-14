"""
Door Simulator Module for CGH Simulated Door

This module provides the main simulation interface and ROS2 integration
for the simulated door system.
"""

import time
import yaml
import threading
from typing import Dict, List, Optional, Any
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock

from rmf_door_msgs.msg import DoorRequest, DoorState, DoorMode
from rmf_building_map_msgs.msg import BuildingMap, Level, Door as BuildingDoor
from std_msgs.msg import String
from geometry_msgs.msg import Pose2D

from .door_model import SimulatedDoor, DoorType, DoorGeometry
from .door_controller import DoorController, DoorCommand


class DoorSimulator(Node):
    """
    Main door simulator node for the CGH RMF system.
    
    This class provides ROS2 integration for the simulated door system,
    including message publishing/subscribing, configuration management,
    and simulation control.
    """
    
    def __init__(self, config_file: Optional[str] = None):
        """
        Initialize the door simulator.
        
        Args:
            config_file: Path to configuration file (optional)
        """
        super().__init__('cgh_simulated_door')
        
        self.get_logger().info('Starting CGH Simulated Door Simulator...')
        
        # Configuration
        self.config = self._load_config(config_file)
        self.simulation_rate = self.config.get('simulation_rate', 10.0)
        self.publish_rate = self.config.get('publish_rate', 1.0)
        
        # Door management
        self.door_controller = DoorController(update_rate=self.simulation_rate)
        self.doors: Dict[str, SimulatedDoor] = {}
        self.door_groups: Dict[str, List[str]] = {}
        
        # ROS2 setup
        self._setup_ros2()
        
        # Simulation state
        self.is_simulating = False
        self.simulation_thread: Optional[threading.Thread] = None
        self.last_simulation_time = 0.0
        
        # Initialize doors from configuration
        self._initialize_doors()
        
        # Start simulation
        self.start_simulation()
        
        self.get_logger().info('CGH Simulated Door Simulator started successfully')
    
    def _load_config(self, config_file: Optional[str]) -> dict:
        """Load configuration from file or use defaults."""
        if config_file and Path(config_file).exists():
            try:
                with open(config_file, 'r') as f:
                    config = yaml.safe_load(f)
                self.get_logger().info(f'Loaded configuration from {config_file}')
                return config
            except Exception as e:
                self.get_logger().warning(f'Failed to load config file: {e}')
        
        # Default configuration
        default_config = {
            'simulation_rate': 10.0,
            'publish_rate': 1.0,
            'doors': {
                'sim_door_001': {
                    'type': 'SINGLE_SLIDING',
                    'geometry': {
                        'v1_x': 10.0,
                        'v1_y': 5.0,
                        'v2_x': 12.0,
                        'v2_y': 5.0,
                        'height': 2.2,
                        'thickness': 0.03
                    },
                    'motion_direction': 1,
                    'motion_range': 0.0,
                    'open_duration': 3.0,
                    'close_duration': 3.0
                },
                'sim_door_002': {
                    'type': 'DOUBLE_SLIDING',
                    'geometry': {
                        'v1_x': 15.0,
                        'v1_y': 5.0,
                        'v2_x': 18.0,
                        'v2_y': 5.0,
                        'height': 2.2,
                        'thickness': 0.03
                    },
                    'motion_direction': 1,
                    'motion_range': 0.0,
                    'open_duration': 4.0,
                    'close_duration': 4.0
                }
            },
            'door_groups': {
                'main_entrance': ['sim_door_001', 'sim_door_002']
            }
        }
        
        self.get_logger().info('Using default configuration')
        return default_config
    
    def _setup_ros2(self):
        """Set up ROS2 publishers, subscribers, and services."""
        # Publishers
        self.door_states_pub = self.create_publisher(
            DoorState, 'door_states', 100)
        
        self.door_info_pub = self.create_publisher(
            String, 'door_info', 100)
        
        # Subscribers
        self.door_requests_sub = self.create_subscription(
            DoorRequest, 'door_requests', self._door_request_callback, 100)
        
        # Timers
        self.simulation_timer = self.create_timer(
            1.0 / self.simulation_rate, self._simulation_timer_callback)
        
        self.publish_timer = self.create_timer(
            1.0 / self.publish_rate, self._publish_timer_callback)
        
        # Services (if needed in the future)
        # self.get_door_info_srv = self.create_service(
        #     GetDoorInfo, 'get_door_info', self._get_door_info_callback)
    
    def _initialize_doors(self):
        """Initialize doors from configuration."""
        doors_config = self.config.get('doors', {})
        
        for door_name, door_config in doors_config.items():
            try:
                door = self._create_door_from_config(door_name, door_config)
                if door:
                    self.doors[door_name] = door
                    self.door_controller.add_door(door)
                    self.get_logger().info(f'Initialized door: {door_name}')
            except Exception as e:
                self.get_logger().error(f'Failed to initialize door {door_name}: {e}')
        
        # Create door groups
        groups_config = self.config.get('door_groups', {})
        for group_name, door_names in groups_config.items():
            if self.door_controller.create_door_group(group_name, door_names):
                self.door_groups[group_name] = door_names
                self.get_logger().info(f'Created door group: {group_name}')
        
        # Set up callbacks
        self.door_controller.add_state_change_callback(self._on_door_state_change)
        self.door_controller.add_command_executed_callback(self._on_command_executed)
    
    def _create_door_from_config(self, door_name: str, door_config: dict) -> Optional[SimulatedDoor]:
        """Create a SimulatedDoor instance from configuration."""
        try:
            # Parse door type
            door_type_str = door_config.get('type', 'SINGLE_SLIDING')
            door_type = getattr(DoorType, door_type_str.upper(), DoorType.SINGLE_SLIDING)
            
            # Parse geometry
            geom_config = door_config.get('geometry', {})
            geometry = DoorGeometry(
                v1_x=geom_config.get('v1_x', 0.0),
                v1_y=geom_config.get('v1_y', 0.0),
                v2_x=geom_config.get('v2_x', 1.0),
                v2_y=geom_config.get('v2_y', 0.0),
                height=geom_config.get('height', 2.2),
                thickness=geom_config.get('thickness', 0.03)
            )
            
            # Create door
            door = SimulatedDoor(
                name=door_name,
                door_type=door_type,
                geometry=geometry,
                motion_direction=door_config.get('motion_direction', 1),
                motion_range=door_config.get('motion_range', 0.0),
                open_duration=door_config.get('open_duration', 3.0),
                close_duration=door_config.get('close_duration', 3.0)
            )
            
            # Set additional properties
            door.auto_close_enabled = door_config.get('auto_close_enabled', True)
            door.auto_close_delay = door_config.get('auto_close_delay', 10.0)
            
            return door
            
        except Exception as e:
            self.get_logger().error(f'Error creating door {door_name}: {e}')
            return None
    
    def start_simulation(self):
        """Start the door simulation."""
        if self.is_simulating:
            return
            
        self.is_simulating = True
        self.door_controller.start()
        self.last_simulation_time = time.time()
        
        self.get_logger().info('Door simulation started')
    
    def stop_simulation(self):
        """Stop the door simulation."""
        if not self.is_simulating:
            return
            
        self.is_simulating = False
        self.door_controller.stop()
        
        self.get_logger().info('Door simulation stopped')
    
    def _simulation_timer_callback(self):
        """Simulation timer callback."""
        if not self.is_simulating:
            return
            
        current_time = time.time()
        dt = current_time - self.last_simulation_time
        self.last_simulation_time = current_time
        
        # Update door controller
        self.door_controller._update_doors(current_time)
    
    def _publish_timer_callback(self):
        """Publish timer callback."""
        if not self.is_simulating:
            return
            
        # Publish door states
        for door_name, door in self.doors.items():
            self._publish_door_state(door)
        
        # Publish door info periodically
        self._publish_door_info()
    
    def _publish_door_state(self, door: SimulatedDoor):
        """Publish the state of a specific door."""
        try:
            state_msg = DoorState()
            state_msg.door_time = self.get_clock().now().to_msg()
            state_msg.door_name = door.name
            state_msg.current_mode = door.get_rmf_door_mode()
            
            self.door_states_pub.publish(state_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing door state for {door.name}: {e}')
    
    def _publish_door_info(self):
        """Publish general door information."""
        try:
            door_info = {
                'total_doors': len(self.doors),
                'door_names': list(self.doors.keys()),
                'door_groups': self.door_groups,
                'simulation_active': self.is_simulating
            }
            
            info_msg = String()
            info_msg.data = str(door_info)
            
            self.door_info_pub.publish(info_msg)
            
        except Exception as e:
            self.get_logger().error(f'Error publishing door info: {e}')
    
    def _door_request_callback(self, msg: DoorRequest):
        """Handle door request messages."""
        try:
            door_name = msg.door_name
            requester_id = msg.requester_id
            requested_mode = msg.requested_mode.value
            
            self.get_logger().info(
                f'Door request: {door_name} -> {requested_mode} by {requester_id}')
            
            if door_name not in self.doors:
                self.get_logger().warning(f'Unknown door: {door_name}')
                return
            
            # Create command
            if requested_mode == DoorMode.MODE_OPEN:
                command = DoorCommand(
                    door_name=door_name,
                    command='open',
                    requester_id=requester_id,
                    timestamp=time.time(),
                    priority=0
                )
            elif requested_mode == DoorMode.MODE_CLOSED:
                command = DoorCommand(
                    door_name=door_name,
                    command='close',
                    requester_id=requester_id,
                    timestamp=time.time(),
                    priority=0
                )
            else:
                self.get_logger().warning(f'Unsupported door mode: {requested_mode}')
                return
            
            # Queue command
            if self.door_controller.queue_command(command):
                self.get_logger().info(f'Command queued for door {door_name}')
            else:
                self.get_logger().error(f'Failed to queue command for door {door_name}')
                
        except Exception as e:
            self.get_logger().error(f'Error handling door request: {e}')
    
    def _on_door_state_change(self, door_name: str, new_state):
        """Callback for door state changes."""
        self.get_logger().info(f'Door {door_name} state changed to {new_state}')
        
        # Publish state immediately
        if door_name in self.doors:
            self._publish_door_state(self.doors[door_name])
    
    def _on_command_executed(self, command: DoorCommand, success: bool):
        """Callback for command execution results."""
        status = "successfully" if success else "failed to"
        self.get_logger().info(
            f'Command {command.command} {status} execute on door {command.door_name}')
    
    def get_door_state(self, door_name: str) -> Optional[DoorState]:
        """Get the current state of a door."""
        if door_name not in self.doors:
            return None
        return self.doors[door_name].current_state
    
    def get_all_door_states(self) -> Dict[str, DoorState]:
        """Get the current state of all doors."""
        return {name: door.current_state for name, door in self.doors.items()}
    
    def add_door(self, door: SimulatedDoor) -> bool:
        """Add a new door to the simulator."""
        if self.door_controller.add_door(door):
            self.doors[door.name] = door
            self.get_logger().info(f'Added door: {door.name}')
            return True
        return False
    
    def remove_door(self, door_name: str) -> bool:
        """Remove a door from the simulator."""
        if self.door_controller.remove_door(door_name):
            if door_name in self.doors:
                del self.doors[door_name]
            self.get_logger().info(f'Removed door: {door_name}')
            return True
        return False
    
    def emergency_stop_all(self):
        """Emergency stop all doors."""
        self.door_controller.emergency_stop_all()
        self.get_logger().warning('Emergency stop activated for all doors')
    
    def get_simulation_status(self) -> dict:
        """Get the current simulation status."""
        return {
            'is_simulating': self.is_simulating,
            'total_doors': len(self.doors),
            'active_doors': len([d for d in self.doors.values() if d.is_moving]),
            'simulation_rate': self.simulation_rate,
            'publish_rate': self.publish_rate
        }
    
    def destroy_node(self):
        """Clean up the node."""
        self.stop_simulation()
        super().destroy_node()
