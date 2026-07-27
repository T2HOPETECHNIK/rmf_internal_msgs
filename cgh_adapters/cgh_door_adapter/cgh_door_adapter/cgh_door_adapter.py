import sys
import yaml
import argparse

import time
import threading

import rclpy
from .DoorClientAPI import DoorClientAPI
from rclpy.node import Node
from rclpy.time import Time
from rmf_door_msgs.msg import DoorRequest, DoorState, DoorMode


class Door:
    def __init__(self, id, door_close_feature, door_signal_period):
        self.id = id
        self.door_mode = DoorMode.MODE_CLOSED
        self.open_door = False
        self.check_status = False
        self.door_close_feature = door_close_feature
        self.door_signal_period = door_signal_period

###############################################################################

class DoorAdapter(Node):
    def __init__(self, config_yaml):
        super().__init__('door_adapter')
        self.get_logger().info('Starting door adapter...')

        # Get value from config file
        self.door_state_publish_period = config_yaml['door_publisher']['door_state_publish_period']

        door_pub = config_yaml['door_publisher']
        door_sub = config_yaml['door_subscriber']
        self.mock_adapter = config_yaml.get('mock', False)
        self._door_cfg = config_yaml.get('doors', {})

        if not self.mock_adapter:
            self.api = DoorClientAPI(self, config_yaml)

            assert self.api.connected, "Unable to establish connection with door"

            # Keep track of doors
            self.doors = {}
            for door_id, door_data in config_yaml['doors'].items():
                self.doors[door_id] = Door(door_id,
                                        door_data['door_close_feature'],
                                        door_data['door_signal_period'])

        self.door_states_pub = self.create_publisher(
            DoorState, door_pub['topic_name'], 100)

        self.door_request_sub = self.create_subscription(
            DoorRequest, door_sub['topic_name'], self.door_request_cb, 100)

        self.periodic_timer = self.create_timer(
            self.door_state_publish_period, self.time_cb)

    def door_open_command_request(self, door_data: Door):
        # assume API doesn't have close door API
        # Once the door command is posted to the door API,
        # the door will be opened and then close after 5 secs
        while door_data.open_door:
            success = self.api.open_door(door_data.id)
            if success:
                self.get_logger().info(f"Request to open door [{door_data.id}] is successful")
            else:
                self.get_logger().warning(f"Request to open door [{door_data.id}] is unsuccessful")
            time.sleep(door_data.door_signal_period)

    def time_cb(self):
        if self.mock_adapter:
            return
        for door_id, door_data in self.doors.items():
            door_data.door_mode = self.api.get_mode(door_id)
            state_msg = DoorState()
            state_msg.door_time = self.get_clock().now().to_msg()

            # publish states of the door
            state_msg.door_name = door_id
            state_msg.current_mode.value = door_data.door_mode
            self.door_states_pub.publish(state_msg)

    def _publish_mock_door_state(self, door_name: str, mode_value: int):
        state_msg = DoorState()
        state_msg.door_time = self.get_clock().now().to_msg()
        state_msg.door_name = door_name
        state_msg.current_mode.value = mode_value
        self.door_states_pub.publish(state_msg)

    def _mock_auto_close_door(self, door_name: str, delay_sec: float):
        time.sleep(max(0.5, delay_sec))
        self._publish_mock_door_state(door_name, DoorMode.MODE_CLOSED)

    def door_request_cb(self, msg: DoorRequest):
        # Agree to every request automatically if this is a mock adapter
        if self.mock_adapter:
            self.get_logger().info(
                f"[{msg.door_name}] mock door mode [{msg.requested_mode.value}] "
                f"for {msg.requester_id}")
            self._publish_mock_door_state(msg.door_name, msg.requested_mode.value)
            if msg.requested_mode.value == DoorMode.MODE_OPEN:
                period = 1.0
                door_cfg = self._door_cfg.get(msg.door_name, {})
                if isinstance(door_cfg, dict):
                    period = float(door_cfg.get('door_signal_period', period))
                threading.Thread(
                    target=self._mock_auto_close_door,
                    args=(msg.door_name, period),
                    daemon=True,
                ).start()
            return

        door_data = self.doors.get(msg.door_name)
        if door_data is None:
            return

        # when door node receive open request, the door adapter will send open command to API
        # If door node receive close request, the door adapter will stop sending open command to API
        # check DoorRequest msg whether the door name of the request is same as the current door. If not, ignore the request
        self.get_logger().info(f"[{msg.door_name}] Door mode [{msg.requested_mode.value}] requested by {msg.requester_id}")
        if msg.requested_mode.value == DoorMode.MODE_OPEN:
            # open door implementation
            door_data.open_door = True
            if door_data.door_close_feature:
                self.api.open_door(msg.door_name)
            else:
                t = threading.Thread(target = self.door_open_command_request,
                                     args=(door_data,))
                t.start()
        elif msg.requested_mode.value == DoorMode.MODE_CLOSED:
            # close door implementation
            door_data.open_door = False
            self.get_logger().info(f'[{msg.door_name}] Close Command to door received')
            if door_data.door_close_feature:
                self.api.close_door(msg.door_name)
        else:
            self.get_logger().error('Invalid door mode requested. Ignoring...')

###############################################################################

def main(argv=sys.argv):
    rclpy.init(args=argv)

    args_without_ros = rclpy.utilities.remove_ros_args(argv)
    parser = argparse.ArgumentParser(
        prog="door_adapter",
        description="Configure and spin up door adapter for door ")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file for this door adapter")
    args = parser.parse_args(args_without_ros[1:])
    config_path = args.config_file

    # Load config and nav graph yamls
    with open(config_path, "r") as f:
        config_yaml = yaml.safe_load(f)

    door_adapter = DoorAdapter(config_yaml['door_adapter'])
    rclpy.spin(door_adapter)

    door_adapter.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)

