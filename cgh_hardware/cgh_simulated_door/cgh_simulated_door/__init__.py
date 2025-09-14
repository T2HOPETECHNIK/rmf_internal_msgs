"""
CGH Simulated Door Package

This package provides simulated door functionality for the CGH RMF system.
It includes door models, controllers, and utilities for testing and development.
"""

__version__ = "1.0.0"
__author__ = "CGH Development Team"
__email__ = "admin@cgh.com.sg"

from .door_model import SimulatedDoor, DoorState, DoorType
from .door_controller import DoorController
from .door_simulator import DoorSimulator

__all__ = [
    "SimulatedDoor",
    "DoorState", 
    "DoorType",
    "DoorController",
    "DoorSimulator",
]
