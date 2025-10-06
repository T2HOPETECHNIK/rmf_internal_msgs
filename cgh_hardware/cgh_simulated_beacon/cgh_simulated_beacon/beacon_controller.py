"""
Beacon Controller Module for CGH Simulated Beacon

This module provides the beacon controller that manages beacon operations,
state transitions, and coordination between multiple beacons.
"""

import time
import threading
from typing import Dict, List, Optional, Callable, Any
from dataclasses import dataclass
from .beacon_model import SimulatedBeacon, BeaconState, BeaconType, BeaconGeometry


@dataclass
class BeaconCommand:
    """Represents a beacon command."""
    beacon_name: str
    command: str  # 'activate', 'deactivate', 'toggle', 'blink', 'pulse', 'offline', 'online'
    requester_id: str
    timestamp: float
    priority: int = 0  # Higher priority commands are processed first
    
    def __lt__(self, other):
        """Compare commands by priority and timestamp."""
        if self.priority != other.priority:
            return self.priority > other.priority
        return self.timestamp < other.timestamp


class BeaconController:
    """
    Controller for managing multiple simulated beacons.
    
    This class provides centralized control over beacon operations,
    handles command queuing, and manages beacon coordination.
    """
    
    def __init__(self, update_rate: float = 10.0):
        """
        Initialize the beacon controller.
        
        Args:
            update_rate: Update rate in Hz for beacon simulation
        """
        self.update_rate = update_rate
        self.update_interval = 1.0 / update_rate
        
        # Beacon management
        self.beacons: Dict[str, SimulatedBeacon] = {}
        self.beacon_groups: Dict[str, List[str]] = {}
        
        # Command management
        self.command_queue: List[BeaconCommand] = []
        self.command_lock = threading.Lock()
        
        # Control state
        self.is_running = False
        self.control_thread: Optional[threading.Thread] = None
        self.last_update_time = 0.0
        
        # Callbacks
        self.state_change_callbacks: List[Callable[[str, BeaconState], None]] = []
        self.command_executed_callbacks: List[Callable[[BeaconCommand, bool], None]] = []
        
        # Configuration
        self.auto_deactivate_enabled = True
        self.auto_deactivate_delay = 30.0  # seconds
        self.coordinate_group_beacons = True
        
    def add_beacon(self, beacon: SimulatedBeacon) -> bool:
        """
        Add a beacon to the controller.
        
        Args:
            beacon: The beacon to add
            
        Returns:
            True if beacon was added successfully, False otherwise
        """
        if beacon.name in self.beacons:
            return False
            
        self.beacons[beacon.name] = beacon
        return True
    
    def remove_beacon(self, beacon_name: str) -> bool:
        """
        Remove a beacon from the controller.
        
        Args:
            beacon_name: Name of the beacon to remove
            
        Returns:
            True if beacon was removed successfully, False otherwise
        """
        if beacon_name not in self.beacons:
            return False
            
        del self.beacons[beacon_name]
        
        # Remove from groups
        for group_name, beacon_list in self.beacon_groups.items():
            if beacon_name in beacon_list:
                beacon_list.remove(beacon_name)
                
        return True
    
    def create_beacon_group(self, group_name: str, beacon_names: List[str]) -> bool:
        """
        Create a group of beacons that operate together.
        
        Args:
            group_name: Name of the beacon group
            beacon_names: List of beacon names in the group
            
        Returns:
            True if group was created successfully, False otherwise
        """
        # Verify all beacons exist
        for beacon_name in beacon_names:
            if beacon_name not in self.beacons:
                return False
                
        self.beacon_groups[group_name] = beacon_names.copy()
        return True
    
    def queue_command(self, command: BeaconCommand) -> bool:
        """
        Queue a beacon command for execution.
        
        Args:
            command: The beacon command to queue
            
        Returns:
            True if command was queued successfully, False otherwise
        """
        if command.beacon_name not in self.beacons:
            return False
            
        with self.command_lock:
            self.command_queue.append(command)
            # Sort by priority and timestamp
            self.command_queue.sort()
            
        return True
    
    def execute_command(self, command: BeaconCommand) -> bool:
        """
        Execute a beacon command immediately.
        
        Args:
            command: The beacon command to execute
            
        Returns:
            True if command was executed successfully, False otherwise
        """
        if command.beacon_name not in self.beacons:
            return False
            
        beacon = self.beacons[command.beacon_name]
        success = False
        
        try:
            if command.command == 'activate':
                success = beacon.activate()
            elif command.command == 'deactivate':
                success = beacon.deactivate()
            elif command.command == 'toggle':
                success = beacon.toggle()
            elif command.command == 'blink':
                success = beacon.set_blinking()
            elif command.command == 'pulse':
                success = beacon.set_pulsing()
            elif command.command == 'offline':
                beacon.set_offline()
                success = True
            elif command.command == 'online':
                beacon.set_online()
                success = True
            else:
                return False
                
            # Notify callbacks
            self._notify_command_executed(command, success)
            
            # Handle beacon coordination if enabled
            if success and self.coordinate_group_beacons:
                self._coordinate_group_beacons(command)
                
        except Exception as e:
            print(f"Error executing command {command.command} on beacon {command.beacon_name}: {e}")
            success = False
            
        return success
    
    def start(self):
        """Start the beacon controller."""
        if self.is_running:
            return
            
        self.is_running = True
        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        
    def stop(self):
        """Stop the beacon controller."""
        self.is_running = False
        if self.control_thread:
            self.control_thread.join()
            self.control_thread = None
    
    def emergency_deactivate_all(self):
        """Emergency deactivate all beacons."""
        for beacon in self.beacons.values():
            beacon.deactivate()
    
    def get_beacon_state(self, beacon_name: str) -> Optional[BeaconState]:
        """Get the current state of a beacon."""
        if beacon_name not in self.beacons:
            return None
        return self.beacons[beacon_name].current_state
    
    def get_all_beacon_states(self) -> Dict[str, BeaconState]:
        """Get the current state of all beacons."""
        return {name: beacon.current_state for name, beacon in self.beacons.items()}
    
    def add_state_change_callback(self, callback: Callable[[str, BeaconState], None]):
        """Add a callback for beacon state changes."""
        self.state_change_callbacks.append(callback)
    
    def add_command_executed_callback(self, callback: Callable[[BeaconCommand, bool], None]):
        """Add a callback for command execution results."""
        self.command_executed_callbacks.append(callback)
    
    def _control_loop(self):
        """Main control loop for updating beacons and processing commands."""
        while self.is_running:
            current_time = time.time()
            
            # Update all beacons
            self._update_beacons(current_time)
            
            # Process command queue
            self._process_command_queue()
            
            # Handle auto-deactivate
            if self.auto_deactivate_enabled:
                self._handle_auto_deactivate(current_time)
            
            # Sleep until next update
            time.sleep(self.update_interval)
    
    def _update_beacons(self, current_time: float):
        """Update all beacons."""
        for beacon_name, beacon in self.beacons.items():
            old_state = beacon.current_state
            beacon.update(current_time)
            
            # Check for state changes
            if beacon.current_state != old_state:
                self._notify_state_change(beacon_name, beacon.current_state)
    
    def _process_command_queue(self):
        """Process the command queue."""
        with self.command_lock:
            if not self.command_queue:
                return
                
            # Process commands in priority order
            while self.command_queue:
                command = self.command_queue.pop(0)
                self.execute_command(command)
    
    def _handle_auto_deactivate(self, current_time: float):
        """Handle automatic beacon deactivation."""
        for beacon in self.beacons.values():
            if (beacon.is_activated and 
                beacon.is_online and 
                beacon.last_activation_time is not None):
                
                # Check if auto-deactivate delay has passed
                if current_time - beacon.last_activation_time >= self.auto_deactivate_delay:
                    beacon.deactivate()
    
    def _coordinate_group_beacons(self, command: BeaconCommand):
        """Coordinate beacons in the same group."""
        if command.command not in ['activate', 'deactivate', 'toggle']:
            return
            
        # Find beacons in the same group
        for group_name, beacon_names in self.beacon_groups.items():
            if command.beacon_name in beacon_names:
                # Apply same command to all beacons in the group
                for beacon_name in beacon_names:
                    if beacon_name != command.beacon_name:
                        beacon = self.beacons.get(beacon_name)
                        if beacon and beacon.is_online:
                            if command.command == 'activate':
                                beacon.activate()
                            elif command.command == 'deactivate':
                                beacon.deactivate()
                            elif command.command == 'toggle':
                                beacon.toggle()
                break
    
    def _notify_state_change(self, beacon_name: str, new_state: BeaconState):
        """Notify state change callbacks."""
        for callback in self.state_change_callbacks:
            try:
                callback(beacon_name, new_state)
            except Exception as e:
                print(f"Error in state change callback: {e}")
    
    def _notify_command_executed(self, command: BeaconCommand, success: bool):
        """Notify command executed callbacks."""
        for callback in self.command_executed_callbacks:
            try:
                callback(command, success)
            except Exception as e:
                print(f"Error in command executed callback: {e}")
    
    def get_beacon_info(self, beacon_name: str) -> Optional[Dict[str, Any]]:
        """Get detailed information about a beacon."""
        if beacon_name not in self.beacons:
            return None
        return self.beacons[beacon_name].to_dict()
    
    def get_all_beacon_info(self) -> Dict[str, Dict[str, Any]]:
        """Get detailed information about all beacons."""
        return {name: beacon.to_dict() for name, beacon in self.beacons.items()}
    
    def set_beacon_property(self, beacon_name: str, property_name: str, value) -> bool:
        """Set a property of a specific beacon."""
        if beacon_name not in self.beacons:
            return False
            
        beacon = self.beacons[beacon_name]
        
        if hasattr(beacon, property_name):
            setattr(beacon, property_name, value)
            return True
            
        return False
    
    def get_beacon_property(self, beacon_name: str, property_name: str):
        """Get a property of a specific beacon."""
        if beacon_name not in self.beacons:
            return None
            
        beacon = self.beacons[beacon_name]
        
        if hasattr(beacon, property_name):
            return getattr(beacon, property_name)
            
        return None
