#!/usr/bin/env python3

# Copyright 2022 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import time
import sys
import uuid
import json
from yaml import YAMLObject
from typing import Optional
import paho.mqtt.client as mqtt
from rmf_lift_msgs.msg import LiftState
from rclpy.impl.rcutils_logger import RcutilsLogger


'''
    The LiftAPI class is a wrapper for API calls to the lift. Here users are
    expected to fill up the implementations of functions which will be used by
    the LiftAdapter. For example, if your lift has a REST API, you will need to
    make http request calls to the appropriate endpints within these functions.
'''
class LiftAPI:
    # The constructor accepts a safe loaded YAMLObject, which should
    # contain all information that is required to run any of these API calls.
    def __init__(self, config: YAMLObject, logger: RcutilsLogger):
        self.name = config['lift']['name']
        self.config = config
        self.logger = logger
        self.timeout = 10.0
        self.debug = False
        self.connected = False

        self.lift_status = None
        self.lift_request_id = None
        self.session_id = None
        self.last_update_time = time.time()

        # Set up MQTT
        mqtt_config = config['mqtt']
        self.lift_request_topic = mqtt_config['topic']['fleet_manager']
        self.lift_response_topic = mqtt_config['topic']['state_machine_response']
        self.lift_response = {}

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            if msg.topic == self.lift_response_topic:
                payload = json.loads(msg.payload.decode())
                if 'response' in payload and 'robot' in payload:
                    if payload['robot'] != self.session_id:
                        return
                    # Response for control request
                    if payload['response'] == 'control':
                        self.lift_response['control'] = payload['success']
                    # Response for floor request
                    elif payload['response'] == self.lift_request_id:
                        self.lift_response['command'] = payload['success']
                # Lift update
                elif 'update' in payload:
                    self.lift_status = payload['data']

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'[{self.name}] connected to MQTT broker!')
                self.connected = True
                self.mqtt_client.subscribe(self.lift_response_topic)
            else:
                print(f'[{self.name}] failed to connect, return code {rc}')

        def _on_disconnect(client, userdata, rc):
            print(f'[{self.name}] disconnected from MQTT broker, return code {rc}')
            self.connected = False

        self.mqtt_client = mqtt.Client(self.name)
        self.mqtt_client.username_pw_set(mqtt_config['connect']['username'],
                                         mqtt_config['connect']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_disconnect = _on_disconnect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['connect']['server_url'], 1883, 60)
        self.mqtt_client.loop_start()

        # Test initial connectivity
        self.logger.info('Checking connectivity.')
        count = 0
        while not self.check_connection():
            if count >= self.timeout:
                print('Unable to connect to lift client API.')
                break
            else:
                print('Unable to connect to lift client API. Attempting to reconnect...')
                count += 1
            time.sleep(1)
        if not self.check_connection():
            self.logger.error('Failed to establish connection with lift API')
            sys.exit(1)

        self.all_floors = self.available_floors()

    def check_connection(self) -> bool:
        ''' Return True if connection to the lift is successful'''
        if not self.connected:
            return False
        if self.data() is None:
            return False
        return True

    def available_floors(self) -> Optional[list[str]]:
        ''' Returns the available floors for this lift, or None the query
            failed'''
        if self.data() is not None:
            lift_status = self.data()
            return lift_status['available_floors']
        return None

    def current_floor(self) -> Optional[str]:
        ''' Returns the current floor of this lift, or None the query failed'''
        if self.data() is not None:
            lift_status = self.data()
            current_floor = lift_status['current_floor']
            return self.all_floors[current_floor]
        return None

    def destination_floor(self) -> Optional[str]:
        ''' Returns the destination floor of this lift, or None the query
            failed'''
        if self.data() is not None:
            lift_status = self.data()
            destination = lift_status['destination_floor']
            if destination is not None:
                self.last_update_time = time.time()
                return self.all_floors[destination]
            else:
                return 'n/a'  # no destination
        return None

    def lift_door_state(self) -> Optional[int]:
        ''' Returns the state of the lift door, based on the static enum
            LiftState.DOOR_*, or None the query failed'''
        # If we don't have control of the lift, set the door to closed
        if not self.session_id:
            return LiftState.DOOR_CLOSED
        if self.data() is not None:
            lift_status = self.data()
            # No DOOR_MOVING for Orio state machine
            if lift_status['front_door'] == 0:
                return LiftState.DOOR_CLOSED
            elif lift_status['front_door'] == 1:
                return LiftState.DOOR_OPEN
        return None

    def lift_motion_state(self) -> Optional[int]:
        ''' Returns the lift cabin motion state, based on the static enum
            LiftState.MOTION_*, or None the query failed'''
        if self.data() is not None:
            lift_status = self.data()
            if lift_status['direction'] == 0:
                return LiftState.MOTION_UP
            elif lift_status['direction'] == 1:
                return LiftState.MOTION_DOWN
            elif lift_status['direction'] == 2:
                return LiftState.MOTION_STOPPED
            else:
                return LiftState.MOTION_UNKNOWN
        return None

    def current_mode(self) -> Optional[int]:
        ''' Returns the lift current mode'''
        if self.data() is not None:
            lift_status = self.data()
            # 0: normal
            # 1: out of service
            # 2: fire
            # 3: emergency
            # 4: agv
            # 5: offline
            if lift_status['current_mode'] == 0 or lift_status['current_mode'] == 5:
                # Return human mode if lift is indicated to be in human mode or offline
                # because Fujitec doesn't provide lift state when lift is not in AGV Mode
                return LiftState.MODE_HUMAN
            elif lift_status['current_mode'] == 1:
                return LiftState.MODE_OFFLINE
            elif lift_status['current_mode'] == 2:
                return LiftState.MODE_FIRE
            elif lift_status['current_mode'] == 3:
                return LiftState.MODE_EMERGENCY
            elif lift_status['current_mode'] == 4:
                return LiftState.MODE_AGV
        return LiftState.MODE_UNKNOWN

    def control_lift(self, session_id: str, request: bool) -> bool:
        self.session_id = session_id
        msg = {
            'robot': session_id,
            'request': 'control',
            'data': request
        }
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.lift_request_topic, json_msg)

        # If robot releases control, we reset the door mode
        if not request:
            self.last_update_time = time.time()

        now = time.time()
        while time.time() < now + self.timeout:
            if self.lift_response is not None and 'control' in self.lift_response:
                control = self.lift_response['control']
                del self.lift_response['control']
                if not control:
                    self.session_id = None
                return control
            time.sleep(0.1)
        self.logger.info(f'Failed to submit control request to lift')
        self.session_id = None
        return False

    def command_lift(self, floor: str) -> bool:
        ''' Sends the lift cabin to a specific floor and opens all available
            doors for that floor. Returns True if the request was sent out
            successfully, False otherwise'''
        if floor == '':
            self.logger.info(f'Received empty floor request, returning False')
            return False
        floor_idx = self.available_floors().index(floor)
        lift_request_id = 'floor_request_' + str(uuid.uuid4())
        msg = {
            'robot': self.session_id,
            'request': lift_request_id,
            'destination': floor_idx
        }
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.lift_request_topic, json_msg)
        self.lift_request_id = lift_request_id

        now = time.time()
        while time.time() < now + self.timeout:
            if self.lift_response is not None and 'command' in self.lift_response:
                success = self.lift_response['command']
                del self.lift_response['command']
                return success
            time.sleep(0.1)
        self.logger.info(f'Failed to command lift')
        return False

    def data(self):
        return self.lift_status
