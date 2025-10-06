"""
CGH Simulated Beacon Package

This package provides simulated beacon functionality for the CGH RMF system.
It includes beacon models, controllers, and utilities for testing and development.
"""

__version__ = "1.0.0"
__author__ = "CGH Development Team"
__email__ = "admin@cgh.com.sg"

from .beacon_model import SimulatedBeacon, BeaconState, BeaconType, BeaconGeometry
from .beacon_controller import BeaconController, BeaconCommand
from .mqtt_beacon_simulator import MQTTBeaconSimulator

__all__ = [
    "SimulatedBeacon",
    "BeaconState", 
    "BeaconType",
    "BeaconGeometry",
    "BeaconController",
    "BeaconCommand",
    "MQTTBeaconSimulator",
]
