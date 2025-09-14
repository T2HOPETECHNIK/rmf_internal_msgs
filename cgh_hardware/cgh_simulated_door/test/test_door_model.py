#!/usr/bin/env python3
"""
Test file for the door model module.

This file contains basic tests to verify the functionality
of the SimulatedDoor class and related components.
"""

import unittest
import time
from cgh_simulated_door.door_model import (
    SimulatedDoor, DoorType, DoorState, DoorGeometry
)


class TestDoorGeometry(unittest.TestCase):
    """Test cases for DoorGeometry class."""
    
    def test_geometry_creation(self):
        """Test creating a door geometry."""
        geom = DoorGeometry(v1_x=0.0, v1_y=0.0, v2_x=2.0, v2_y=0.0)
        
        self.assertEqual(geom.v1_x, 0.0)
        self.assertEqual(geom.v1_y, 0.0)
        self.assertEqual(geom.v2_x, 2.0)
        self.assertEqual(geom.v2_y, 0.0)
        self.assertEqual(geom.height, 2.2)
        self.assertEqual(geom.thickness, 0.03)
    
    def test_center_calculation(self):
        """Test center point calculation."""
        geom = DoorGeometry(v1_x=0.0, v1_y=0.0, v2_x=4.0, v2_y=0.0)
        center = geom.center
        
        self.assertEqual(center[0], 2.0)
        self.assertEqual(center[1], 0.0)
    
    def test_width_calculation(self):
        """Test width calculation."""
        geom = DoorGeometry(v1_x=0.0, v1_y=0.0, v2_x=3.0, v2_y=4.0)
        width = geom.width
        
        self.assertAlmostEqual(width, 5.0, places=5)


class TestSimulatedDoor(unittest.TestCase):
    """Test cases for SimulatedDoor class."""
    
    def setUp(self):
        """Set up test fixtures."""
        geometry = DoorGeometry(v1_x=0.0, v1_y=0.0, v2_x=2.0, v2_y=0.0)
        self.door = SimulatedDoor(
            name="test_door",
            door_type=DoorType.SINGLE_SLIDING,
            geometry=geometry,
            open_duration=2.0,
            close_duration=2.0
        )
    
    def test_door_creation(self):
        """Test creating a simulated door."""
        self.assertEqual(self.door.name, "test_door")
        self.assertEqual(self.door.door_type, DoorType.SINGLE_SLIDING)
        self.assertEqual(self.door.current_state, DoorState.CLOSED)
        self.assertEqual(self.door.current_position, 0.0)
        self.assertFalse(self.door.is_moving)
        self.assertTrue(self.door.is_closed)
        self.assertFalse(self.door.is_open)
    
    def test_door_open_request(self):
        """Test door open request."""
        # Door should start closed
        self.assertTrue(self.door.is_closed)
        
        # Request to open
        success = self.door.request_open()
        self.assertTrue(success)
        
        # Door should now be moving
        self.assertTrue(self.door.is_moving)
        self.assertFalse(self.door.is_closed)
        self.assertFalse(self.door.is_open)
    
    def test_door_close_request(self):
        """Test door close request."""
        # Open the door first
        self.door.request_open()
        time.sleep(0.1)  # Small delay
        
        # Request to close
        success = self.door.request_close()
        self.assertTrue(success)
        
        # Door should be moving
        self.assertTrue(self.door.is_moving)
    
    def test_emergency_stop(self):
        """Test emergency stop functionality."""
        # Start opening the door
        self.door.request_open()
        time.sleep(0.1)
        
        # Emergency stop
        self.door.emergency_stop()
        
        # Door should be closed and in emergency mode
        self.assertTrue(self.door.is_closed)
        self.assertTrue(self.door.is_emergency_mode)
        self.assertEqual(self.door.current_position, 0.0)
    
    def test_obstruction_handling(self):
        """Test obstruction detection."""
        # Set obstruction
        self.door.set_obstruction(True)
        self.assertTrue(self.door.is_obstructed)
        
        # Try to open door with obstruction
        success = self.door.request_open()
        self.assertFalse(success)
        
        # Clear obstruction
        self.door.set_obstruction(False)
        self.assertFalse(self.door.is_obstructed)
        
        # Now should be able to open
        success = self.door.request_open()
        self.assertTrue(success)
    
    def test_door_update(self):
        """Test door update functionality."""
        # Start opening
        self.door.request_open()
        
        # Update door
        current_time = time.time()
        self.door.update(current_time)
        
        # Door should be in motion
        self.assertTrue(self.door.is_moving)
    
    def test_rmf_door_mode_conversion(self):
        """Test conversion to RMF door mode."""
        # Test closed state
        mode = self.door.get_rmf_door_mode()
        self.assertEqual(mode.value, 0)  # MODE_CLOSED
        
        # Test moving state
        self.door.request_open()
        mode = self.door.get_rmf_door_mode()
        self.assertEqual(mode.value, 1)  # MODE_MOVING
    
    def test_door_serialization(self):
        """Test door serialization to/from dictionary."""
        # Convert to dictionary
        door_dict = self.door.to_dict()
        
        # Verify key fields
        self.assertEqual(door_dict['name'], 'test_door')
        self.assertEqual(door_dict['door_type'], 1)  # SINGLE_SLIDING
        self.assertEqual(door_dict['current_state'], 0)  # CLOSED
        
        # Create new door from dictionary
        new_door = SimulatedDoor.from_dict(door_dict)
        
        # Verify it's the same
        self.assertEqual(new_door.name, self.door.name)
        self.assertEqual(new_door.door_type, self.door.door_type)
        self.assertEqual(new_door.current_state, self.door.current_state)


class TestDoorType(unittest.TestCase):
    """Test cases for DoorType enum."""
    
    def test_door_type_values(self):
        """Test door type enum values."""
        self.assertEqual(DoorType.SINGLE_SLIDING.value, 1)
        self.assertEqual(DoorType.DOUBLE_SLIDING.value, 2)
        self.assertEqual(DoorType.SINGLE_TELESCOPE.value, 3)
        self.assertEqual(DoorType.DOUBLE_TELESCOPE.value, 4)
        self.assertEqual(DoorType.SINGLE_SWING.value, 5)
        self.assertEqual(DoorType.DOUBLE_SWING.value, 6)


class TestDoorState(unittest.TestCase):
    """Test cases for DoorState enum."""
    
    def test_door_state_values(self):
        """Test door state enum values."""
        self.assertEqual(DoorState.CLOSED.value, 0)
        self.assertEqual(DoorState.MOVING.value, 1)
        self.assertEqual(DoorState.OPEN.value, 2)
        self.assertEqual(DoorState.OFFLINE.value, 3)
        self.assertEqual(DoorState.UNKNOWN.value, 4)


if __name__ == '__main__':
    # Run the tests
    unittest.main()
