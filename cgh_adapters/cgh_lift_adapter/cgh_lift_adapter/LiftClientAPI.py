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
import enum
from yaml import YAMLObject
from typing import Optional
import paho.mqtt.client as mqtt
from rmf_lift_msgs.msg import LiftState
from rclpy.impl.rcutils_logger import RcutilsLogger

import requests
from urllib.error import HTTPError


class RobotState(enum.IntEnum):
    WAITING = 0  # Robot is waiting outside the lift
    BOARDING = 1  # Robot is boarding the lift
    IDLE = 2   # Robot has not made a lift request
    OFFLINE = 3  # No connection to robot
    EXITING = 4  # Robot is exiting the lift
    BOARDED = 5  # Robo is inside the lift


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
        self.name = 'cgh_lift_adapter'
        self.fleet_name = config['fleet']['name']
        self.config = config
        self.logger = logger
        self.timeout = 10.0
        self.debug = False
        self.connected = False

        self.lift_status = None
        self.lift_request_id = None
        self.robot_state = RobotState.OFFLINE

        # Set up MQTT
        mqtt_config = config['mqtt']
        self.lift_request_topic = mqtt_config['topic']['fleet_manager']
        self.lift_response_topic = mqtt_config['topic']['state_machine_response']
        self.lift_response = {}

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            if msg.topic == self.lift_response_topic:
                payload = json.loads(msg.payload.decode())
                if 'response' in payload and 'fleet' in payload:
                    if payload['fleet'] != self.fleet_name:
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
            else:
                print(f'[{self.name}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client(self.name)
        self.mqtt_client.username_pw_set(mqtt_config['connect']['username'],
                                         mqtt_config['connect']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['connect']['server_url'])
        self.mqtt_client.subscribe(self.lift_response_topic)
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
                return self.all_floors[destination]
            else:
                return '99'  # no destination
        return None

    def lift_door_state(self) -> Optional[int]:
        ''' Returns the state of the lift door, based on the static enum
            LiftState.DOOR_*, or None the query failed'''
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

    def control_lift(self, request: bool) -> bool:
        msg = {
            'fleet': self.fleet_name,
            'request': 'control',
            'data': request
        }
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.lift_request_topic, json_msg)

        now = time.time()
        while time.time() < now + self.timeout:
            if self.lift_response is not None and 'control' in self.lift_response:
                success = self.lift_response['control']
                if success:
                    if request and self.robot_state == RobotState.OFFLINE:
                        self.robot_state = RobotState.IDLE
                        self.logger.info(f'Successfully gained control of the lift.')
                    elif not request:
                        self.logger.info(f'Successfully released control of the lift.')
                        self.robot_state = RobotState.OFFLINE
                del self.lift_response['control']
                return request

            time.sleep(0.1)
        self.logger.info(f'Failed to submit control request to lift')

        if not request:
            self.robot_state = RobotState.OFFLINE
        # We return False regardless: if lift does not grant control, we should stick to control = False
        # If lift does not release control, RMF will not repeat this release control request,
        # so we also just set it to False
        return False

    def robot_transiting(self) -> bool:
        if self.robot_state == RobotState.WAITING:
            self.robot_state = RobotState.BOARDING
        elif self.robot_state == RobotState.BOARDED:
            self.robot_state = RobotState.EXITING
        else:
            return False
        return True

    def command_lift(self, floor: str) -> bool:
        ''' Sends the lift cabin to a specific floor and opens all available
            doors for that floor. Returns True if the request was sent out
            successfully, False otherwise'''
        floor_idx = self.available_floors().index(floor)
        lift_request_id = 'floor_request_' + str(uuid.uuid4())
        msg = {
            'fleet': self.fleet_name,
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
                if success and self.robot_state == RobotState.IDLE:
                    self.robot_state = RobotState.WAITING
                elif success and self.robot_state == RobotState.BOARDING:
                    self.robot_state = RobotState.BOARDED
                del self.lift_response['command']
                return success
            time.sleep(0.1)
        self.logger.info(f'Failed to command lift')

    def update_robot_state(self):
        msg = {
            'fleet': self.fleet_name,
            'state': self.robot_state
        }
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.lift_request_topic, json_msg)

    def data(self):
        # data() is being called repeatedly, we can update the lift with our robot state here
        self.update_robot_state()
        return self.lift_status
