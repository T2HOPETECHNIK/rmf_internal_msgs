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

import argparse
import sys
import yaml
import time
from typing import Optional
from yaml import YAMLObject

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSReliabilityPolicy as Reliability
from rmf_lift_msgs.msg import LiftState, LiftRequest
from rmf_fleet_msgs.msg import EmergencySignal
from std_msgs.msg import Bool

from .LiftClientAPI import LiftAPI


class CGHLiftAdapter(Node):
    def __init__(self, args, config: YAMLObject):
        node_name = f'ttsh_lift_adapter_{args.name}'.replace("-", "_")
        super().__init__(node_name)

        self.lift_name = args.name
        self.lift_config = config
        self.lift_api = LiftAPI(self.lift_config, self.get_logger())
        self.lift_state = None
        self.lift_request = None

        self.control_toggle = False
        self.fire_alarm_toggle = False

        # Number of times to retry request
        self.retries = config['fleet'].get('retries', 0)

        # Set start time for lift adapter to receive lift requests
        start_gap = config['fleet'].get('start_gap', 5)  # minutes
        # Fleets using the lift  
        self.fleet_names = config['fleet'].get('names', [])
        self.start_gap_sec = start_gap * 60  # seconds

        # Initialize status
        self.get_logger().info('Initializing with status.')
        self.lift_state = self._lift_state()
        if self.lift_state is None:
            self.get_logger().error('Failed initilize lift status.')
            sys.exit(1)
        print(f'Initial state: {self.lift_state}')

        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=100,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL)

        self.lift_state_pub = self.create_publisher(
            LiftState,
            'lift_states',
            qos_profile=qos_profile_system_default)
        self.lift_request_sub = self.create_subscription(
            LiftRequest,
            'lift_requests',
            self.lift_request_callback,
            qos_profile=transient_qos)
        self.fire_alarm_pub = self.create_publisher(
            Bool,
            'fire_alarm_trigger',
            qos_profile=qos_profile_system_default)
        self.emergency_pub = self.create_publisher(
            EmergencySignal,
            'emergency_signal',
            qos_profile=qos_profile_system_default)
        self.get_logger().info(f'Initializing with .{self.fire_alarm_pub}')
        self.update_timer = self.create_timer(0.5, self.update_callback)
        self.pub_state_timer = self.create_timer(1.0, self.publish_state)
        self.get_logger().info('Running CGHLiftAdapter')

    def update_callback(self):
        new_state = self._lift_state()
        if new_state is None:
            self.get_logger().error(
                f'Unable to get new state from lift {self.lift_name}')
            return
        self.lift_state = new_state

        # No request to consider
        if self.lift_request is None:
            return
        
    def publich_emergency_signal(self, is_emergency: bool):
        if is_emergency != self.fire_alarm_toggle:
            self.get_logger().info(
                f'Fire alarm toggle changed to {is_emergency} for lift {self.lift_name}')

        if len(self.fleet_names) > 0:
            alarm_msg = EmergencySignal()
            alarm_msg.fleet_names = self.fleet_names
            alarm_msg.is_emergency = is_emergency
            self.emergency_pub.publish(alarm_msg)
        else:
            # For backward compatibility, if no fleet names are provided
            alarm_msg = Bool()
            alarm_msg.data = is_emergency
            self.fire_alarm_pub.publish(alarm_msg)
        self.fire_alarm_toggle = is_emergency

    def _lift_state(self) -> Optional[LiftState]:
        new_state = LiftState()
        new_state.lift_time = self.get_clock().now().to_msg()
        new_state.lift_name = self.lift_name

        def _retrieve_fail_error(value_name: str):
            self.get_logger().error(f'Unable to retrieve {value_name}')
            return None

        available_floors = self.lift_api.available_floors()
        if available_floors is None:
            return _retrieve_fail_error('available_floors')
        new_state.available_floors = [f for f in available_floors]

        current_floor = self.lift_api.current_floor()
        if current_floor is None:
            return _retrieve_fail_error('current_floor')
        new_state.current_floor = current_floor

        destination_floor = self.lift_api.destination_floor()
        if destination_floor is None:
            return _retrieve_fail_error('destination_floor')
        new_state.destination_floor = destination_floor

        door_state = self.lift_api.lift_door_state()
        if door_state is None:
            return _retrieve_fail_error('door_state')
        new_state.door_state = door_state

        motion_state = self.lift_api.lift_motion_state()
        if motion_state is None:
            return _retrieve_fail_error('motion_state')
        new_state.motion_state = motion_state

        new_state.available_modes = [LiftState.MODE_UNKNOWN,
                                     LiftState.MODE_HUMAN,
                                     LiftState.MODE_AGV,
                                     LiftState.MODE_FIRE,
                                     LiftState.MODE_OFFLINE,
                                     LiftState.MODE_EMERGENCY]
        current_mode = self.lift_api.current_mode()
        new_state.current_mode = current_mode
        
        # Fire alarm toggle
        if current_mode == LiftState.MODE_EMERGENCY or current_mode == LiftState.MODE_FIRE:
            self.publich_emergency_signal(is_emergency=True)  
        elif self.fire_alarm_toggle:
            # If the lift is not in emergency mode, we can reset the fire alarm toggle
            self.publich_emergency_signal(is_emergency=False)
       
        if self.lift_request is not None:
            if self.lift_request.request_type == \
                    LiftRequest.REQUEST_END_SESSION:
                new_state.session_id = ''
            else:
                new_state.session_id = self.lift_request.session_id
        return new_state

    def publish_state(self):
        if self.lift_state is None:
            self.get_logger().info('No lift state received.')
            return
        self.lift_state_pub.publish(self.lift_state)

    def lift_request_callback(self, msg):
        if msg.lift_name != self.lift_name:
            return

        self.lift_request = msg

        # As long as an end session request comes in, we'll release control
        if msg.request_type == LiftRequest.REQUEST_END_SESSION:
            self.lift_api.control_lift(msg.session_id, False)
            if self.control_toggle:
                self.get_logger().info(
                    f'Lift request ended, lift adapter released control of '
                    f'lift [{self.lift_name}]')
            self.control_toggle = False
            return

        # We don't entertain lift requests received until after a time gap after initializing
        seconds, nanoseconds = self.get_clock().now().seconds_nanoseconds()
        if msg.request_time.sec + self.start_gap_sec < seconds:
            self.get_logger().info(f'Ignoring outdated lift request messages')
            return

        # Request for lift control
        if not self.lift_api.control_lift(msg.session_id, True):
            self.get_logger().info(
                f'Failed to request control for lift [{self.lift_name}]')
            return
        self.get_logger().debug(
            f'Lift adapter is now in control of lift [{self.lift_name}] with session id [{msg.session_id}]')
        self.control_toggle = True
        time.sleep(0.1)

        # Check if this is a repeated request
        if self.lift_request is not None:
            if (msg.destination_floor == self.lift_state.destination_floor and
                    msg.destination_floor == self.lift_request.destination_floor):
                return

        retry_count = 0
        while retry_count <= self.retries and \
                not self.lift_api.command_lift(msg.destination_floor):
            self.get_logger().warn(
                f'Unable to send lift to {msg.destination_floor}, retrying...')
            retry_count += 1
            if retry_count == self.retries:
                self.get_logger().error(
                    f'Failed to send lift to {msg.destination_floor}.')
                return
            time.sleep(0.5)

        self.get_logger().info(f'Requested lift to {msg.destination_floor} with session id [{msg.session_id}].')


def main(argv=sys.argv):
    args_without_ros = rclpy.utilities.remove_ros_args(argv)
    parser = argparse.ArgumentParser(
        prog='cgh_lift_adapter',
        description='CGH Lift Adapter')
    parser.add_argument('-n', '--name', required=True, type=str)
    parser.add_argument('-c', '--config', required=True, type=str)
    args = parser.parse_args(args_without_ros[1:])

    with open(args.config, 'r') as f:
        config = yaml.safe_load(f)

    rclpy.init()
    node = CGHLiftAdapter(args, config)
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()