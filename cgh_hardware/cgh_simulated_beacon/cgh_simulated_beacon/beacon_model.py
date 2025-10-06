"""
Beacon Model Module for CGH Simulated Beacon

This module provides the core beacon model classes and enums for simulating
beacon behavior in the CGH RMF system.
"""

from enum import Enum
from typing import Optional, Dict, Any
from dataclasses import dataclass
import time


class BeaconType(Enum):
    """Enumeration of beacon types supported by the simulated beacon system."""
    VISUAL = 1
    AUDIO = 2
    VISUAL_AUDIO = 3
    EMERGENCY = 4
    NAVIGATION = 5


class BeaconState(Enum):
    """Enumeration of beacon states."""
    OFF = 0
    ON = 1
    BLINKING = 2
    PULSING = 3
    OFFLINE = 4
    ERROR = 5


@dataclass
class BeaconGeometry:
    """Represents the geometric properties of a beacon."""
    x: float  # X coordinate
    y: float  # Y coordinate
    z: float  # Z coordinate (height)
    radius: float = 0.1  # Beacon radius in meters
    
    @property
    def position(self) -> tuple:
        """Get the position as a tuple."""
        return (self.x, self.y, self.z)


class SimulatedBeacon:
    """
    Represents a simulated beacon in the CGH RMF system.
    
    This class provides a complete simulation of beacon behavior including
    state management, visual effects, and status reporting.
    """
    
    def __init__(self, 
                 name: str,
                 beacon_type: BeaconType,
                 geometry: BeaconGeometry,
                 level: int = 1,
                 blink_rate: float = 1.0,
                 pulse_rate: float = 2.0,
                 brightness: float = 1.0):
        """
        Initialize a simulated beacon.
        
        Args:
            name: Unique identifier for the beacon
            beacon_type: Type of beacon (visual, audio, etc.)
            geometry: Geometric properties of the beacon
            level: Floor level where beacon is located
            blink_rate: Blinking rate in Hz
            pulse_rate: Pulsing rate in Hz
            brightness: Brightness level (0.0 to 1.0)
        """
        self.name = name
        self.beacon_type = beacon_type
        self.geometry = geometry
        self.level = level
        self.blink_rate = blink_rate
        self.pulse_rate = pulse_rate
        self.brightness = brightness
        
        # State management
        self._current_state = BeaconState.OFF
        self._target_state = BeaconState.OFF
        self._last_update_time: Optional[float] = None
        
        # Visual effects
        self._blink_phase = 0.0  # 0.0 to 1.0
        self._pulse_phase = 0.0  # 0.0 to 1.0
        self._current_brightness = 0.0
        
        # Status
        self.is_online = True
        self.is_activated = False
        self.category = "visual"
        self.last_activation_time: Optional[float] = None
        
    @property
    def current_state(self) -> BeaconState:
        """Get the current state of the beacon."""
        return self._current_state
    
    @property
    def current_brightness(self) -> float:
        """Get the current brightness level (0.0 to 1.0)."""
        return self._current_brightness
    
    @property
    def is_on(self) -> bool:
        """Check if the beacon is currently on (any active state)."""
        return self._current_state in [BeaconState.ON, BeaconState.BLINKING, BeaconState.PULSING]
    
    @property
    def is_off(self) -> bool:
        """Check if the beacon is off."""
        return self._current_state == BeaconState.OFF
    
    def activate(self) -> bool:
        """
        Activate the beacon (turn on).
        
        Returns:
            True if the beacon was activated, False otherwise
        """
        if not self.is_online:
            return False
            
        self._target_state = BeaconState.ON
        self._current_state = BeaconState.ON
        self.is_activated = True
        self.last_activation_time = time.time()
        self._current_brightness = self.brightness
        return True
    
    def deactivate(self) -> bool:
        """
        Deactivate the beacon (turn off).
        
        Returns:
            True if the beacon was deactivated, False otherwise
        """
        self._target_state = BeaconState.OFF
        self._current_state = BeaconState.OFF
        self.is_activated = False
        self._current_brightness = 0.0
        return True
    
    def set_blinking(self) -> bool:
        """
        Set the beacon to blinking mode.
        
        Returns:
            True if the beacon was set to blinking, False otherwise
        """
        if not self.is_online:
            return False
            
        self._target_state = BeaconState.BLINKING
        self._current_state = BeaconState.BLINKING
        self.is_activated = True
        self.last_activation_time = time.time()
        return True
    
    def set_pulsing(self) -> bool:
        """
        Set the beacon to pulsing mode.
        
        Returns:
            True if the beacon was set to pulsing, False otherwise
        """
        if not self.is_online:
            return False
            
        self._target_state = BeaconState.PULSING
        self._current_state = BeaconState.PULSING
        self.is_activated = True
        self.last_activation_time = time.time()
        return True
    
    def set_offline(self):
        """Set the beacon to offline state."""
        self._current_state = BeaconState.OFFLINE
        self._target_state = BeaconState.OFFLINE
        self.is_online = False
        self.is_activated = False
        self._current_brightness = 0.0
    
    def set_online(self):
        """Set the beacon to online state."""
        self.is_online = True
        if self.is_activated:
            self._current_state = BeaconState.ON
            self._target_state = BeaconState.ON
        else:
            self._current_state = BeaconState.OFF
            self._target_state = BeaconState.OFF
    
    def toggle(self) -> bool:
        """
        Toggle the beacon state.
        
        Returns:
            True if the beacon was toggled, False otherwise
        """
        if self.is_off:
            return self.activate()
        else:
            return self.deactivate()
    
    def update(self, current_time: float):
        """
        Update the beacon state and visual effects.
        
        Args:
            current_time: Current simulation time in seconds
        """
        if self._last_update_time is None:
            self._last_update_time = current_time
            return
            
        dt = current_time - self._last_update_time
        self._last_update_time = current_time
        
        if self._current_state == BeaconState.BLINKING:
            self._update_blinking(dt)
        elif self._current_state == BeaconState.PULSING:
            self._update_pulsing(dt)
        elif self._current_state == BeaconState.ON:
            self._current_brightness = self.brightness
        elif self._current_state == BeaconState.OFF:
            self._current_brightness = 0.0
    
    def _update_blinking(self, dt: float):
        """Update blinking effect."""
        self._blink_phase += dt * self.blink_rate
        if self._blink_phase >= 1.0:
            self._blink_phase = 0.0
        
        # Square wave for blinking
        if self._blink_phase < 0.5:
            self._current_brightness = self.brightness
        else:
            self._current_brightness = 0.0
    
    def _update_pulsing(self, dt: float):
        """Update pulsing effect."""
        self._pulse_phase += dt * self.pulse_rate
        if self._pulse_phase >= 1.0:
            self._pulse_phase = 0.0
        
        # Sine wave for pulsing
        import math
        self._current_brightness = self.brightness * (0.5 + 0.5 * math.sin(2 * math.pi * self._pulse_phase))
    
    def get_status_data(self) -> Dict[str, Any]:
        """
        Get beacon status data compatible with hardware interface.
        
        Returns:
            Dictionary with beacon status information
        """
        return {
            'id': self.name,
            'data': {
                'online': self.is_online,
                'category': self.category,
                'activated': self.is_activated,
                'level': self.level,
                'state': self._current_state.name,
                'brightness': self._current_brightness,
                'type': self.beacon_type.name,
                'position': self.geometry.position,
                'last_activation': self.last_activation_time
            }
        }
    
    def to_dict(self) -> Dict[str, Any]:
        """Convert beacon to dictionary representation."""
        return {
            'name': self.name,
            'beacon_type': self.beacon_type.value,
            'geometry': {
                'x': self.geometry.x,
                'y': self.geometry.y,
                'z': self.geometry.z,
                'radius': self.geometry.radius
            },
            'level': self.level,
            'blink_rate': self.blink_rate,
            'pulse_rate': self.pulse_rate,
            'brightness': self.brightness,
            'current_state': self._current_state.value,
            'is_online': self.is_online,
            'is_activated': self.is_activated,
            'category': self.category
        }
    
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> 'SimulatedBeacon':
        """Create a SimulatedBeacon instance from dictionary data."""
        geometry = BeaconGeometry(
            x=data['geometry']['x'],
            y=data['geometry']['y'],
            z=data['geometry']['z'],
            radius=data['geometry'].get('radius', 0.1)
        )
        
        beacon = cls(
            name=data['name'],
            beacon_type=BeaconType(data['beacon_type']),
            geometry=geometry,
            level=data.get('level', 1),
            blink_rate=data.get('blink_rate', 1.0),
            pulse_rate=data.get('pulse_rate', 2.0),
            brightness=data.get('brightness', 1.0)
        )
        
        # Restore state if present
        if 'current_state' in data:
            beacon._current_state = BeaconState(data['current_state'])
        if 'is_online' in data:
            beacon.is_online = data['is_online']
        if 'is_activated' in data:
            beacon.is_activated = data['is_activated']
        if 'category' in data:
            beacon.category = data['category']
            
        return beacon
