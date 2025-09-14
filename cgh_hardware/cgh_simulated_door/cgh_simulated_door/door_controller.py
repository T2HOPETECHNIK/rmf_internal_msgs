"""
Door Controller Module for CGH Simulated Door

This module provides the door controller that manages door operations,
state transitions, and coordination between multiple doors.
"""

import time
import threading
from typing import Dict, List, Optional, Callable
from dataclasses import dataclass
from .door_model import SimulatedDoor, DoorState, DoorType, DoorGeometry


@dataclass
class DoorCommand:
    """Represents a door command."""
    door_name: str
    command: str  # 'open', 'close', 'stop', 'emergency_stop'
    requester_id: str
    timestamp: float
    priority: int = 0  # Higher priority commands are processed first
    
    def __lt__(self, other):
        """Compare commands by priority and timestamp."""
        if self.priority != other.priority:
            return self.priority > other.priority
        return self.timestamp < other.timestamp


class DoorController:
    """
    Controller for managing multiple simulated doors.
    
    This class provides centralized control over door operations,
    handles command queuing, and manages door coordination.
    """
    
    def __init__(self, update_rate: float = 10.0):
        """
        Initialize the door controller.
        
        Args:
            update_rate: Update rate in Hz for door simulation
        """
        self.update_rate = update_rate
        self.update_interval = 1.0 / update_rate
        
        # Door management
        self.doors: Dict[str, SimulatedDoor] = {}
        self.door_groups: Dict[str, List[str]] = {}
        
        # Command management
        self.command_queue: List[DoorCommand] = []
        self.command_lock = threading.Lock()
        
        # Control state
        self.is_running = False
        self.control_thread: Optional[threading.Thread] = None
        self.last_update_time = 0.0
        
        # Callbacks
        self.state_change_callbacks: List[Callable[[str, DoorState], None]] = []
        self.command_executed_callbacks: List[Callable[[DoorCommand, bool], None]] = []
        
        # Configuration
        self.auto_close_enabled = True
        self.auto_close_delay = 10.0  # seconds
        self.emergency_stop_all_on_obstruction = True
        self.coordinate_adjacent_doors = True
        
    def add_door(self, door: SimulatedDoor) -> bool:
        """
        Add a door to the controller.
        
        Args:
            door: The door to add
            
        Returns:
            True if door was added successfully, False otherwise
        """
        if door.name in self.doors:
            return False
            
        self.doors[door.name] = door
        return True
    
    def remove_door(self, door_name: str) -> bool:
        """
        Remove a door from the controller.
        
        Args:
            door_name: Name of the door to remove
            
        Returns:
            True if door was removed successfully, False otherwise
        """
        if door_name not in self.doors:
            return False
            
        del self.doors[door_name]
        
        # Remove from groups
        for group_name, door_list in self.door_groups.items():
            if door_name in door_list:
                door_list.remove(door_name)
                
        return True
    
    def create_door_group(self, group_name: str, door_names: List[str]) -> bool:
        """
        Create a group of doors that operate together.
        
        Args:
            group_name: Name of the door group
            door_names: List of door names in the group
            
        Returns:
            True if group was created successfully, False otherwise
        """
        # Verify all doors exist
        for door_name in door_names:
            if door_name not in self.doors:
                return False
                
        self.door_groups[group_name] = door_names.copy()
        return True
    
    def queue_command(self, command: DoorCommand) -> bool:
        """
        Queue a door command for execution.
        
        Args:
            command: The door command to queue
            
        Returns:
            True if command was queued successfully, False otherwise
        """
        if command.door_name not in self.doors:
            return False
            
        with self.command_lock:
            self.command_queue.append(command)
            # Sort by priority and timestamp
            self.command_queue.sort()
            
        return True
    
    def execute_command(self, command: DoorCommand) -> bool:
        """
        Execute a door command immediately.
        
        Args:
            command: The door command to execute
            
        Returns:
            True if command was executed successfully, False otherwise
        """
        if command.door_name not in self.doors:
            return False
            
        door = self.doors[command.door_name]
        success = False
        
        try:
            if command.command == 'open':
                success = door.request_open()
            elif command.command == 'close':
                success = door.request_close()
            elif command.command == 'stop':
                door.emergency_stop()
                success = True
            elif command.command == 'emergency_stop':
                door.emergency_stop()
                success = True
            else:
                return False
                
            # Notify callbacks
            self._notify_command_executed(command, success)
            
            # Handle door coordination if enabled
            if success and self.coordinate_adjacent_doors:
                self._coordinate_adjacent_doors(command)
                
        except Exception as e:
            print(f"Error executing command {command.command} on door {command.door_name}: {e}")
            success = False
            
        return success
    
    def start(self):
        """Start the door controller."""
        if self.is_running:
            return
            
        self.is_running = True
        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        
    def stop(self):
        """Stop the door controller."""
        self.is_running = False
        if self.control_thread:
            self.control_thread.join()
            self.control_thread = None
    
    def emergency_stop_all(self):
        """Emergency stop all doors."""
        for door in self.doors.values():
            door.emergency_stop()
    
    def get_door_state(self, door_name: str) -> Optional[DoorState]:
        """Get the current state of a door."""
        if door_name not in self.doors:
            return None
        return self.doors[door_name].current_state
    
    def get_all_door_states(self) -> Dict[str, DoorState]:
        """Get the current state of all doors."""
        return {name: door.current_state for name, door in self.doors.items()}
    
    def add_state_change_callback(self, callback: Callable[[str, DoorState], None]):
        """Add a callback for door state changes."""
        self.state_change_callbacks.append(callback)
    
    def add_command_executed_callback(self, callback: Callable[[DoorCommand, bool], None]):
        """Add a callback for command execution results."""
        self.command_executed_callbacks.append(callback)
    
    def _control_loop(self):
        """Main control loop for updating doors and processing commands."""
        while self.is_running:
            current_time = time.time()
            
            # Update all doors
            self._update_doors(current_time)
            
            # Process command queue
            self._process_command_queue()
            
            # Handle auto-close
            if self.auto_close_enabled:
                self._handle_auto_close(current_time)
            
            # Sleep until next update
            time.sleep(self.update_interval)
    
    def _update_doors(self, current_time: float):
        """Update all doors."""
        for door_name, door in self.doors.items():
            old_state = door.current_state
            door.update(current_time)
            
            # Check for state changes
            if door.current_state != old_state:
                self._notify_state_change(door_name, door.current_state)
    
    def _process_command_queue(self):
        """Process the command queue."""
        with self.command_lock:
            if not self.command_queue:
                return
                
            # Process commands in priority order
            while self.command_queue:
                command = self.command_queue.pop(0)
                self.execute_command(command)
    
    def _handle_auto_close(self, current_time: float):
        """Handle automatic door closing."""
        for door in self.doors.values():
            if (door.is_open and 
                door.auto_close_enabled and 
                not door.is_moving and
                not door.is_obstructed):
                
                # Check if auto-close delay has passed
                if hasattr(door, '_open_start_time'):
                    if current_time - door._open_start_time >= door.auto_close_delay:
                        door.request_close()
                else:
                    # Set open start time
                    door._open_start_time = current_time
    
    def _coordinate_adjacent_doors(self, command: DoorCommand):
        """Coordinate adjacent doors for coordinated operations."""
        if command.command != 'open':
            return
            
        # Find doors in the same group
        for group_name, door_names in self.door_groups.items():
            if command.door_name in door_names:
                # Open all doors in the group
                for door_name in door_names:
                    if door_name != command.door_name:
                        door = self.doors.get(door_name)
                        if door and door.is_closed:
                            door.request_open()
                break
    
    def _notify_state_change(self, door_name: str, new_state: DoorState):
        """Notify state change callbacks."""
        for callback in self.state_change_callbacks:
            try:
                callback(door_name, new_state)
            except Exception as e:
                print(f"Error in state change callback: {e}")
    
    def _notify_command_executed(self, command: DoorCommand, success: bool):
        """Notify command executed callbacks."""
        for callback in self.command_executed_callbacks:
            try:
                callback(command, success)
            except Exception as e:
                print(f"Error in command executed callback: {e}")
    
    def get_door_info(self, door_name: str) -> Optional[dict]:
        """Get detailed information about a door."""
        if door_name not in self.doors:
            return None
        return self.doors[door_name].to_dict()
    
    def get_all_door_info(self) -> Dict[str, dict]:
        """Get detailed information about all doors."""
        return {name: door.to_dict() for name, door in self.doors.items()}
    
    def set_door_property(self, door_name: str, property_name: str, value) -> bool:
        """Set a property of a specific door."""
        if door_name not in self.doors:
            return False
            
        door = self.doors[door_name]
        
        if hasattr(door, property_name):
            setattr(door, property_name, value)
            return True
            
        return False
    
    def get_door_property(self, door_name: str, property_name: str):
        """Get a property of a specific door."""
        if door_name not in self.doors:
            return None
            
        door = self.doors[door_name]
        
        if hasattr(door, property_name):
            return getattr(door, property_name)
            
        return None
