"""
Door Model Module for CGH Simulated Door

This module provides the core door model classes and enums for simulating
door behavior in the CGH RMF system.
"""

from enum import Enum
from typing import Optional, Tuple
from dataclasses import dataclass
from rmf_door_msgs.msg import DoorMode


class DoorType(Enum):
    """Enumeration of door types supported by the simulated door system."""
    SINGLE_SLIDING = 1
    DOUBLE_SLIDING = 2
    SINGLE_TELESCOPE = 3
    DOUBLE_TELESCOPE = 4
    SINGLE_SWING = 5
    DOUBLE_SWING = 6


class DoorState(Enum):
    """Enumeration of door states."""
    CLOSED = 0
    MOVING = 1
    OPEN = 2
    OFFLINE = 3
    UNKNOWN = 4


@dataclass
class DoorGeometry:
    """Represents the geometric properties of a door."""
    v1_x: float  # X coordinate of first vertex
    v1_y: float  # Y coordinate of first vertex
    v2_x: float  # X coordinate of second vertex
    v2_y: float  # Y coordinate of second vertex
    height: float = 2.2  # Door height in meters
    thickness: float = 0.03  # Door thickness in meters
    
    @property
    def center(self) -> Tuple[float, float]:
        """Calculate the center point of the door."""
        return ((self.v1_x + self.v2_x) / 2, (self.v1_y + self.v2_y) / 2)
    
    @property
    def width(self) -> float:
        """Calculate the width of the door."""
        return ((self.v2_x - self.v1_x) ** 2 + (self.v2_y - self.v1_y) ** 2) ** 0.5


class SimulatedDoor:
    """
    Represents a simulated door in the CGH RMF system.
    
    This class provides a complete simulation of door behavior including
    state management, movement simulation, and geometric properties.
    """
    
    def __init__(self, 
                 name: str,
                 door_type: DoorType,
                 geometry: DoorGeometry,
                 motion_direction: int = 1,
                 motion_range: float = 0.0,
                 open_duration: float = 5.0,
                 close_duration: float = 5.0):
        """
        Initialize a simulated door.
        
        Args:
            name: Unique identifier for the door
            door_type: Type of door (sliding, swing, etc.)
            geometry: Geometric properties of the door
            motion_direction: Direction of motion (+1 or -1)
            motion_range: Range of motion in radians (for swing doors)
            open_duration: Time to fully open in seconds
            close_duration: Time to fully close in seconds
        """
        self.name = name
        self.door_type = door_type
        self.geometry = geometry
        self.motion_direction = motion_direction
        self.motion_range = motion_range
        self.open_duration = open_duration
        self.close_duration = close_duration
        
        # State management
        self._current_state = DoorState.CLOSED
        self._target_state = DoorState.CLOSED
        self._state_transition_start_time: Optional[float] = None
        self._state_transition_duration: float = 0.0
        
        # Movement simulation
        self._current_position = 0.0  # 0.0 = closed, 1.0 = fully open
        self._target_position = 0.0
        self._last_update_time: Optional[float] = None
        
        # Door properties
        self.is_obstructed = False
        self.is_emergency_mode = False
        self.auto_close_enabled = True
        self.auto_close_delay = 10.0  # seconds
        
    @property
    def current_state(self) -> DoorState:
        """Get the current state of the door."""
        return self._current_state
    
    @property
    def current_position(self) -> float:
        """Get the current position of the door (0.0 = closed, 1.0 = open)."""
        return self._current_position
    
    @property
    def is_moving(self) -> bool:
        """Check if the door is currently moving."""
        return self._current_state == DoorState.MOVING
    
    @property
    def is_open(self) -> bool:
        """Check if the door is open."""
        return self._current_state == DoorState.OPEN
    
    @property
    def is_closed(self) -> bool:
        """Check if the door is closed."""
        return self._current_state == DoorState.CLOSED
    
    def get_rmf_door_mode(self) -> DoorMode:
        """Convert internal door state to RMF DoorMode message."""
        mode = DoorMode()
        if self._current_state == DoorState.CLOSED:
            mode.value = DoorMode.MODE_CLOSED
        elif self._current_state == DoorState.MOVING:
            mode.value = DoorMode.MODE_MOVING
        elif self._current_state == DoorState.OPEN:
            mode.value = DoorMode.MODE_OPEN
        elif self._current_state == DoorState.OFFLINE:
            mode.value = DoorMode.MODE_OFFLINE
        else:
            mode.value = DoorMode.MODE_UNKNOWN
        return mode
    
    def request_open(self) -> bool:
        """
        Request the door to open.
        
        Returns:
            True if the request was accepted, False otherwise
        """
        if self.is_obstructed or self.is_emergency_mode:
            return False
            
        if self._current_state == DoorState.CLOSED:
            self._target_state = DoorState.OPEN
            self._target_position = 1.0
            self._start_state_transition(self.open_duration)
            return True
            
        return False
    
    def request_close(self) -> bool:
        """
        Request the door to close.
        
        Returns:
            True if the request was accepted, False otherwise
        """
        if self.is_obstructed or self.is_emergency_mode:
            return False
            
        if self._current_state == DoorState.OPEN:
            self._target_state = DoorState.CLOSED
            self._target_position = 0.0
            self._start_state_transition(self.close_duration)
            return True
            
        return False
    
    def emergency_stop(self):
        """Emergency stop the door movement."""
        self._current_state = DoorState.CLOSED
        self._target_state = DoorState.CLOSED
        self._current_position = 0.0
        self._target_position = 0.0
        self._state_transition_start_time = None
        self._state_transition_duration = 0.0
        self.is_emergency_mode = True
    
    def clear_emergency(self):
        """Clear emergency mode."""
        self.is_emergency_mode = False
    
    def set_obstruction(self, obstructed: bool):
        """Set or clear door obstruction."""
        self.is_obstructed = obstructed
        if obstructed and self.is_moving:
            self.emergency_stop()
    
    def update(self, current_time: float):
        """
        Update the door state and position.
        
        Args:
            current_time: Current simulation time in seconds
        """
        if self._last_update_time is None:
            self._last_update_time = current_time
            return
            
        dt = current_time - self._last_update_time
        self._last_update_time = current_time
        
        if self._current_state == DoorState.MOVING:
            self._update_movement(dt)
    
    def _start_state_transition(self, duration: float):
        """Start a state transition."""
        self._current_state = DoorState.MOVING
        self._state_transition_start_time = self._last_update_time or 0.0
        self._state_transition_duration = duration
    
    def _update_movement(self, dt: float):
        """Update door movement during state transition."""
        if self._state_transition_start_time is None:
            return
            
        elapsed = (self._last_update_time or 0.0) - self._state_transition_start_time
        progress = min(elapsed / self._state_transition_duration, 1.0)
        
        # Smooth movement using ease-in-out curve
        if progress < 0.5:
            t = 2 * progress * progress
        else:
            t = 1 - 2 * (1 - progress) * (1 - progress)
        
        self._current_position = self._current_position + (self._target_position - self._current_position) * t
        
        if progress >= 1.0:
            # Transition complete
            self._current_state = self._target_state
            self._current_position = self._target_position
            self._state_transition_start_time = None
            self._state_transition_duration = 0.0
    
    def to_dict(self) -> dict:
        """Convert door to dictionary representation."""
        return {
            'name': self.name,
            'door_type': self.door_type.value,
            'geometry': {
                'v1_x': self.geometry.v1_x,
                'v1_y': self.geometry.v1_y,
                'v2_x': self.geometry.v2_x,
                'v2_y': self.geometry.v2_y,
                'height': self.geometry.height,
                'thickness': self.geometry.thickness
            },
            'motion_direction': self.motion_direction,
            'motion_range': self.motion_range,
            'current_state': self._current_state.value,
            'current_position': self._current_position,
            'is_obstructed': self.is_obstructed,
            'is_emergency_mode': self.is_emergency_mode
        }
    
    @classmethod
    def from_dict(cls, data: dict) -> 'SimulatedDoor':
        """Create a SimulatedDoor instance from dictionary data."""
        geometry = DoorGeometry(
            v1_x=data['geometry']['v1_x'],
            v1_y=data['geometry']['v1_y'],
            v2_x=data['geometry']['v2_x'],
            v2_y=data['geometry']['v2_y'],
            height=data['geometry'].get('height', 2.2),
            thickness=data['geometry'].get('thickness', 0.03)
        )
        
        door = cls(
            name=data['name'],
            door_type=DoorType(data['door_type']),
            geometry=geometry,
            motion_direction=data.get('motion_direction', 1),
            motion_range=data.get('motion_range', 0.0)
        )
        
        # Restore state if present
        if 'current_state' in data:
            door._current_state = DoorState(data['current_state'])
        if 'current_position' in data:
            door._current_position = data['current_position']
        if 'is_obstructed' in data:
            door.is_obstructed = data['is_obstructed']
        if 'is_emergency_mode' in data:
            door.is_emergency_mode = data['is_emergency_mode']
            
        return door
