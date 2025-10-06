"""
MQTT Beacon Simulator Module for CGH Simulated Beacon

This module provides MQTT-based beacon simulation that follows the same interface
as the hardware beacon_mqtt_server.py but uses sophisticated beacon models instead
of simple GPIO control.
"""

import sys
import argparse
import json
import yaml
import time
import threading
from typing import Dict, Optional, Any
from pathlib import Path

import paho.mqtt.client as mqtt

from .beacon_model import SimulatedBeacon, BeaconState, BeaconType, BeaconGeometry
from .beacon_controller import BeaconController, BeaconCommand


class MQTTBeaconSimulator:
    """
    MQTT-based beacon simulator that follows the same interface as beacon_mqtt_server.py
    but uses sophisticated beacon simulation models.
    """
    
    def __init__(self, config: dict):
        """
        Initialize the MQTT beacon simulator.
        
        Args:
            config: Configuration dictionary containing MQTT and beacon settings
        """
        mqtt_config = config['mqtt']
        self.id = config['name']
        self.timeout = 5  # seconds
        self.debug = config.get('debug', False)
        self.connected = False
        self.dry_run = config.get('dry_run', True)  # Always dry run for simulation
        self.level = config.get('level', 1)
        
        # Beacon simulation setup
        self.beacon_controller = BeaconController(update_rate=10.0)
        self.beacons: Dict[str, SimulatedBeacon] = {}
        self.beacon_groups: Dict[str, list] = {}
        
        # Initialize beacons from configuration
        self._initialize_beacons(config)
        
        # Set up MQTT
        self.beacon_request_topic = mqtt_config['beacon_request_topic']
        self.beacon_response_topic = mqtt_config['beacon_response_topic']
        
        # MQTT client setup
        self.mqtt_client = mqtt.Client(f'{self.id}_mqtt_simulator')
        self.mqtt_client.username_pw_set(mqtt_config['user'], mqtt_config['password'])
        self.mqtt_client.on_connect = self._on_connect
        self.mqtt_client.on_message = self._on_message
        self.mqtt_client.on_disconnect = self._on_disconnect
        
        # Start beacon controller
        self.beacon_controller.start()
        
        # Set up callbacks
        self.beacon_controller.add_state_change_callback(self._on_beacon_state_change)
        self.beacon_controller.add_command_executed_callback(self._on_command_executed)
        
        # Status publishing thread
        self.status_thread = threading.Thread(target=self._status_publisher_loop, daemon=True)
        self.status_thread.start()
    
    def _initialize_beacons(self, config: dict):
        """Initialize beacons from configuration."""
        beacons_config = config.get('beacons', {})
        
        for beacon_name, beacon_config in beacons_config.items():
            try:
                beacon = self._create_beacon_from_config(beacon_name, beacon_config)
                if beacon:
                    self.beacons[beacon_name] = beacon
                    self.beacon_controller.add_beacon(beacon)
                    if self.debug:
                        print(f'Initialized beacon: {beacon_name}')
            except Exception as e:
                print(f'Failed to initialize beacon {beacon_name}: {e}')
        
        # Create beacon groups
        groups_config = config.get('beacon_groups', {})
        for group_name, beacon_names in groups_config.items():
            if self.beacon_controller.create_beacon_group(group_name, beacon_names):
                self.beacon_groups[group_name] = beacon_names
                if self.debug:
                    print(f'Created beacon group: {group_name}')
    
    def _create_beacon_from_config(self, beacon_name: str, beacon_config: dict) -> Optional[SimulatedBeacon]:
        """Create a SimulatedBeacon instance from configuration."""
        try:
            # Parse beacon type
            beacon_type_str = beacon_config.get('type', 'VISUAL')
            beacon_type = getattr(BeaconType, beacon_type_str.upper(), BeaconType.VISUAL)
            
            # Parse geometry
            geom_config = beacon_config.get('geometry', {})
            geometry = BeaconGeometry(
                x=geom_config.get('x', 0.0),
                y=geom_config.get('y', 0.0),
                z=geom_config.get('z', 2.0),
                radius=geom_config.get('radius', 0.1)
            )
            
            # Create beacon
            beacon = SimulatedBeacon(
                name=beacon_name,
                beacon_type=beacon_type,
                geometry=geometry,
                level=beacon_config.get('level', self.level),
                blink_rate=beacon_config.get('blink_rate', 1.0),
                pulse_rate=beacon_config.get('pulse_rate', 2.0),
                brightness=beacon_config.get('brightness', 1.0)
            )
            
            # Set additional properties
            beacon.category = beacon_config.get('category', 'visual')
            
            return beacon
            
        except Exception as e:
            print(f'Error creating beacon {beacon_name}: {e}')
            return None
    
    def _on_connect(self, client, userdata, flags, rc):
        """MQTT connection callback."""
        if rc == 0:
            print(f'Beacon Simulator [{self.id}] connected to MQTT broker!')
            self.connected = True
        else:
            print(f'Beacon Simulator [{self.id}] failed to connect, return code {rc}')
    
    def _on_disconnect(self, client, userdata, rc):
        """MQTT disconnection callback."""
        print(f'Disconnecting Beacon Simulator [{self.id}] due to {str(rc)}')
        self.connected = False
    
    def _on_message(self, client, user_data, msg):
        """MQTT message callback."""
        try:
            if msg.topic == self.beacon_request_topic:
                payload = json.loads(msg.payload.decode())
                
                # Handle toggle command (hardware compatible)
                if 'toggle' in payload:
                    toggle_value = payload['toggle']
                    beacon_name = payload.get('beacon_name', self.id)
                    self._handle_toggle_request(beacon_name, toggle_value)
                
                # Handle other commands
                elif 'command' in payload:
                    command = payload['command']
                    beacon_name = payload.get('beacon_name', self.id)
                    self._handle_command_request(beacon_name, command)
                    
        except Exception as e:
            print(f'Error handling MQTT message: {e}')
    
    def _handle_toggle_request(self, beacon_name: str, toggle_value: bool):
        """Handle beacon toggle request (hardware compatible)."""
        if beacon_name not in self.beacons:
            print(f'Unknown beacon: {beacon_name}')
            return
        
        beacon = self.beacons[beacon_name]
        
        if toggle_value:
            print(f'Received signal to turn beacon {beacon_name} on')
            self._toggle_beacon(beacon_name, 1)
        else:
            print(f'Received signal to turn beacon {beacon_name} off')
            self._toggle_beacon(beacon_name, 0)
    
    def _handle_command_request(self, beacon_name: str, command: str):
        """Handle beacon command request."""
        if beacon_name not in self.beacons:
            print(f'Unknown beacon: {beacon_name}')
            return
        
        print(f'Received command {command} for beacon {beacon_name}')
        
        # Create and queue command
        beacon_command = BeaconCommand(
            beacon_name=beacon_name,
            command=command,
            requester_id='mqtt_client',
            timestamp=time.time(),
            priority=0
        )
        
        success = self.beacon_controller.queue_command(beacon_command)
        if success:
            print(f'Command {command} queued for beacon {beacon_name}')
        else:
            print(f'Failed to queue command {command} for beacon {beacon_name}')
    
    def _toggle_beacon(self, beacon_name: str, value: int):
        """Toggle beacon state (hardware compatible interface)."""
        beacon = self.beacons[beacon_name]
        
        if value == 1:
            beacon.activate()
            print(f'Toggled beacon [{beacon_name}] value to [1] (ON)')
        else:
            beacon.deactivate()
            print(f'Toggled beacon [{beacon_name}] value to [0] (OFF)')
    
    def _on_beacon_state_change(self, beacon_name: str, new_state: BeaconState):
        """Callback for beacon state changes."""
        if self.debug:
            print(f'Beacon {beacon_name} state changed to {new_state.name}')
        
        # Publish status immediately on state change
        if beacon_name in self.beacons:
            self._publish_beacon_status(beacon_name, self.beacons[beacon_name])
    
    def _on_command_executed(self, command: BeaconCommand, success: bool):
        """Callback for command execution results."""
        status = "successfully" if success else "failed to"
        print(f'Command {command.command} {status} execute on beacon {command.beacon_name}')
        
        # Publish status after command execution
        if command.beacon_name in self.beacons:
            self._publish_beacon_status(command.beacon_name, self.beacons[command.beacon_name])
    
    def _publish_beacon_status(self, beacon_name: str, beacon: SimulatedBeacon):
        """Publish beacon status via MQTT."""
        try:
            # Get status data
            status_data = beacon.get_status_data()
            
            # Publish the status
            json_msg = json.dumps(status_data)
            self.mqtt_client.publish(self.beacon_response_topic, json_msg)
            
            if self.debug:
                print(f'Posted data to beacon adapter: {status_data}')
                
        except Exception as e:
            print(f'Error publishing beacon status for {beacon_name}: {e}')
    
    def _status_publisher_loop(self):
        """Background thread to periodically publish beacon status."""
        while True:
            try:
                if self.connected:
                    # Publish status for all beacons every 5 seconds
                    for beacon_name, beacon in self.beacons.items():
                        self._publish_beacon_status(beacon_name, beacon)
                time.sleep(5.0)
            except Exception as e:
                print(f'Error in status publisher loop: {e}')
                time.sleep(1.0)
    
    def connect(self, server_url: str, port: int = 1883):
        """Connect to MQTT broker."""
        try:
            self.mqtt_client.connect(server_url, port)
            self.mqtt_client.subscribe(self.beacon_request_topic)
            self.mqtt_client.loop_start()
            
            # Wait for connection
            count = 0
            while not self.connected and count < self.timeout:
                print('Connecting to MQTT broker...')
                count += 1
                time.sleep(1)
            
            if not self.connected:
                print('Unable to connect to MQTT broker.')
                return False
                
            return True
            
        except Exception as e:
            print(f'Error connecting to MQTT broker: {e}')
            return False
    
    def run(self):
        """Main run loop."""
        try:
            while self.connected:
                time.sleep(1)
            # Exit while loop because of disconnect
            print('MQTT connection lost, exiting...')
            sys.exit(1)
        except KeyboardInterrupt:
            print('Shutting down beacon simulator...')
            self.mqtt_client.loop_stop()
            self.connected = False
            self.beacon_controller.stop()
    
    def get_beacon_state(self, beacon_name: str) -> Optional[BeaconState]:
        """Get the current state of a beacon."""
        if beacon_name not in self.beacons:
            return None
        return self.beacons[beacon_name].current_state
    
    def get_all_beacon_states(self) -> Dict[str, BeaconState]:
        """Get the current state of all beacons."""
        return {name: beacon.current_state for name, beacon in self.beacons.items()}
    
    def emergency_deactivate_all(self):
        """Emergency deactivate all beacons."""
        self.beacon_controller.emergency_deactivate_all()
        print('Emergency deactivate activated for all beacons')
    
    def get_simulation_status(self) -> dict:
        """Get the current simulation status."""
        return {
            'simulator_id': self.id,
            'total_beacons': len(self.beacons),
            'active_beacons': len([b for b in self.beacons.values() if b.is_activated]),
            'beacon_names': list(self.beacons.keys()),
            'beacon_groups': self.beacon_groups,
            'connected': self.connected
        }


def main(argv=sys.argv):
    """Main function."""
    parser = argparse.ArgumentParser(
        prog="cgh_mqtt_beacon_simulator",
        description="MQTT-based beacon simulator for CGH RMF system")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    args = parser.parse_args(argv[1:])
    
    print("Starting MQTT beacon simulator...")
    
    try:
        with open(args.config_file, "r") as f:
            config = yaml.safe_load(f)
        
        # Create simulator
        simulator = MQTTBeaconSimulator(config['beacon'])
        
        # Connect to MQTT broker
        mqtt_config = config['beacon']['mqtt']
        port = mqtt_config.get('port', 1883)
        if not simulator.connect(mqtt_config['server_url'], port):
            print("Failed to connect to MQTT broker")
            sys.exit(1)
        
        # Run simulator
        simulator.run()
        
    except Exception as e:
        print(f"Error running beacon simulator: {e}")
        sys.exit(1)


if __name__ == '__main__':
    main(sys.argv)
