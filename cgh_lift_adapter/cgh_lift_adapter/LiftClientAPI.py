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

from __future__ import annotations

import sys
import enum
from yaml import YAMLObject
from typing import Optional
from rmf_lift_msgs.msg import LiftState
from rclpy.impl.rcutils_logger import RcutilsLogger

import requests
from urllib.error import HTTPError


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
        self.config = config
        self.logger = logger
        self.timeout = 10.0
        self.debug = False

        self.prefix = config['lift']['base_url'] + '/orio/rest/server'

        self.lift_request = None

        # Test initial connectivity
        self.logger.info('Checking connectivity.')
        if not self.check_connection():
            self.logger.error('Failed to establish connection with lift API')
            sys.exit(1)

        self.all_floors = self.available_floors()

    def check_connection(self) -> bool:
        ''' Return True if connection to the lift is successful'''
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
        url = self.prefix + f'/request_control?request={request}'
        try:
            response = requests.post(url, timeout=self.timeout)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return response.json()
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return False

    def robot_transiting(self, request: bool) -> bool:
        # For Orio, the way to indicate that the robot is boarding is to
        # request for door open.
        url = self.prefix + f'/request_door?request={request}'
        try:
            response = requests.post(url, timeout=self.timeout)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return response.json()
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return False

    def command_lift(self, floor: str) -> bool:
        ''' Sends the lift cabin to a specific floor and opens all available
            doors for that floor. Returns True if the request was sent out
            successfully, False otherwise'''
        floor_idx = self.available_floors().index(floor)
        url = self.prefix + f'/request_floor?floor={floor_idx}'
        try:
            response = requests.post(url, timeout=self.timeout)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return response.json()
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return False

    def data(self):
        url = self.prefix + '/get_lift_status/'
        try:
            response = requests.get(url, timeout=self.timeout)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return response.json()
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return None
