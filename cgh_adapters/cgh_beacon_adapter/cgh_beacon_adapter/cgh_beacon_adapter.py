import sys
import yaml
import argparse

import time
import threading

import rclpy
from .BeaconClientAPI import BeaconClientAPI
from rclpy.node import Node
from rclpy.time import Time

from rmf_fleet_msgs.msg import BeaconState, FleetState, Location

###############################################################################

class BeaconAdapter(Node):
    def __init__(self, config_yaml):
        super().__init__('beacon_adapter')
        self.get_logger().info('Starting beacon adapter...')

        # Get value from config file
        self.fleet_states_topic = config_yaml['robot_pos_sub']['topic']

        # Publisher for beacon updates, used in the client API
        update_pub = self.create_publisher(BeaconState, '/beacon_state', 10)

        # Set up beacon API
        self.api = BeaconClientAPI(config_yaml, update_pub)

        assert self.api.connected, "Unable to establish connection with beacon"

        self.fleet_states_sub = self.create_subscription(
            FleetState,
            self.fleet_states_topic,
            self.fleet_states_cb,
            10)

    def fleet_states_cb(self, msg: FleetState):
        for robot in msg.robots:
            robot_pos = [robot.location.x, robot.location.y]
            self.api.update_beacon(robot.name, robot_pos)

###############################################################################

def main(argv=sys.argv):
    rclpy.init(args=argv)

    args_without_ros = rclpy.utilities.remove_ros_args(argv)
    parser = argparse.ArgumentParser(
        prog="beacon_adapter",
        description="Configure and spin up beacon adapter for beacon")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file for this beacon adapter")
    args = parser.parse_args(args_without_ros[1:])
    config_path = args.config_file

    # Load config and nav graph yamls
    with open(config_path, "r") as f:
        config_yaml = yaml.safe_load(f)

    beacon_adapter = BeaconAdapter(config_yaml['beacon_adapter'])
    rclpy.spin(beacon_adapter)

    beacon_adapter.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
