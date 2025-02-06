import sys
import argparse
import yaml
import math
import threading
import json
import time
import nudged
import numpy as np
import paho.mqtt.client as mqtt

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

import rmf_adapter
from rmf_adapter import Transformation
import rmf_adapter.easy_full_control as rmf_easy

from rmf_fleet_msgs.msg import FleetState, RobotState, Location

from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSReliabilityPolicy as Reliability


class FleetDriver(Node):
    def __init__(self, config):
        self.fleet_name = config['rmf_fleet']['fleet_name']
        super().__init__(f'{self.fleet_name}_fleet_driver')
        self.map_name = config['rmf_fleet']['map_name']

        # Set up map conversions
        self.rmf_to_robot_map = {}
        self.robot_to_rmf_map = {}
        for rmf_map, robot_map in config['conversions']['map'].items():
            if not isinstance(robot_map, str):
                robot_map = str(robot_map)
            self.robot_to_rmf_map[robot_map] = rmf_map
            self.rmf_to_robot_map[rmf_map] = robot_map

        # Set up transforms for each level
        self.transforms = {}
        for level, coords in config['conversions']['reference_coordinates'].items():
            # These are robot to RMF transforms
            self.transforms[level] = self.compute_transforms(level, coords)

        volatile_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=100,
            reliability=Reliability.RELIABLE,
            durability=Durability.VOLATILE)

        self.fleet_state_pub = self.create_publisher(
            FleetState,
            'fleet_states',
            qos_profile=volatile_qos)

        # Set up MQTT to receive robot states
        self.timeout = 10.0
        self.connected = False
        self.start_mqtt_client(config['mqtt'])

    def start_mqtt_client(self, mqtt_config):
        fleet_mqtt_topic = mqtt_config['topic']['fleet_manager']
        mqtt_sub_topics = []
        mqtt_sub_topics.append((fleet_mqtt_topic, 0))

        def _on_message(client, user_data, msg):
            if msg.topic == fleet_mqtt_topic:
                payload = json.loads(msg.payload.decode())
                if 'robots' in payload:
                    self.update_robot_state(payload)

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'[{self.fleet_name}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'[{self.fleet_name}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client(self.fleet_name)
        self.mqtt_client.username_pw_set(mqtt_config['connect']['username'],
                                         mqtt_config['connect']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['connect']['server_url'])
        self.mqtt_client.subscribe(mqtt_sub_topics)
        self.mqtt_client.loop_start()

        # Test initial connectivity
        self.get_logger().info('Checking connectivity.')
        count = 0
        while not self.check_connection():
            if count >= self.timeout:
                print('Unable to connect to robot API.')
                break
            else:
                print('Unable to connect to robot API. Attempting to reconnect...')
                count += 1
            time.sleep(1)
        if not self.check_connection():
            self.get_logger().error('Failed to establish connection with robot API')
            sys.exit(1)

    def check_connection(self) -> bool:
        if not self.connected:
            return False
        return True

    def update_robot_state(self, robot_states):
        payload_robots = robot_states['robots']

        fleet_state_msg = FleetState()
        robots = []

        for robot in payload_robots:
            # Robot current pose
            current_pose = robot['currentPose']
            current_robot_map = current_pose['level']
            # Filter out robot states that are not on the configured maps
            current_robot_map = str(current_robot_map)
            if current_robot_map not in self.robot_to_rmf_map:
                continue
            current_rmf_map = self.robot_to_rmf_map[current_robot_map]
            # Transform from robot coords to RMF coords
            robot_pose = np.array(
                [current_pose['x'],
                 current_pose['y'],
                 current_pose['orientation']*math.pi/180]  # if sim, no need to convert from deg->rad
            )
            map_transform = self.transforms[current_rmf_map]
            rmf_pose = map_transform.apply(robot_pose)
            # Create RobotState
            robot_state = RobotState()
            robot_state.name = str(robot['id'])  # if sim, this name needs to be 'deliveryBot_1'
            robot_state.battery_percent = float(robot['batteryLevel'])
            location = Location()
            location.t = self.get_clock().now().to_msg()
            location.x = rmf_pose[0]
            location.y = rmf_pose[1]
            location.yaw = rmf_pose[2]
            location.level_name = current_rmf_map
            robot_state.location = location

            # Robot path
            robot_state.path = []
            checkpoints = robot['checkpoints']
            for pt in checkpoints:
                pt_robot_map = str(pt['level'])
                if pt_robot_map not in self.robot_to_rmf_map:
                    # If one of the checkpoints do not belong to a configured
                    # map, we take it as the robot has ended its trajectory and
                    # the rest of the checkpoints can be ignored.
                    break
                pt_rmf_map = self.robot_to_rmf_map[pt_robot_map]
                pt_pose = np.array(
                    [pt['x'],
                     pt['y'],
                     pt['orientation']*math.pi/180]  # if sim, no need to convert from deg->rad
                )
                rmf_pt_pose = map_transform.apply(pt_pose)
                pt_loc = Location()
                pt_loc.x = rmf_pt_pose[0]
                pt_loc.y = rmf_pt_pose[1]
                pt_loc.yaw = rmf_pt_pose[2]
                pt_loc.level_name = pt_rmf_map

                robot_state.path.append(pt_loc)

            robots.append(robot_state)

        # Publish fleet state
        fleet_state_msg.name = self.fleet_name
        fleet_state_msg.robots = robots
        self.fleet_state_pub.publish(fleet_state_msg)

    def compute_transforms(self, level, coords):
        rotation = None
        scale = None
        translation = None
        if 'rmf' in coords:
            rmf_coords = coords['rmf']
            robot_coords = coords[self.fleet_name]
            # Robot to RMF transform
            tf = nudged.estimate(robot_coords, rmf_coords)
            mse = nudged.estimate_error(tf, robot_coords, rmf_coords)
            self.get_logger().info(
                f"Transformation error estimate for {level}: {mse}"
            )
            rotation = tf.get_rotation()
            scale = tf.get_scale()
            translation = tf.get_translation()
        elif 'rotation' in coords:
            rotation = coords['rotation']
            scale = coords['scale']
            translation = coords['translation']
        else:
            return None

        return Transformation(
            rotation,
            scale,
            translation
        )


def compute_transforms(level, coords, node=None):
    """Get transforms between RMF and MIR coordinates."""
    rotation = None
    scale = None
    translation = None
    if 'rmf' in coords:
        rmf_coords = coords['rmf']
        mir_coords = coords['read_only_bots']
        tf = nudged.estimate(rmf_coords, mir_coords)
        if node:
            mse = nudged.estimate_error(tf, rmf_coords, mir_coords)
            node.get_logger().info(
                f"Transformation error estimate for {level}: {mse}"
            )
        rotation = tf.get_rotation()
        scale = tf.get_scale()
        translation = tf.get_translation()
    elif 'rotation' in coords:
        rotation = coords['rotation']
        scale = coords['scale']
        translation = coords['translation']
    else:
        return None

    return Transformation(
        rotation,
        scale,
        translation
    )

def CreateAdapter(config_path, server_uri, nav_graph_path):
    fleet_config = rmf_easy.FleetConfiguration.from_config_files(
        config_path, nav_graph_path
    )

    print(fleet_config)
    with open(config_path, 'r') as f:
        config = yaml.safe_load(f)

    """Create RMF Adapter and fleet handle"""
    for level, coords in config['conversions']['reference_coordinates'].items():
        tf = compute_transforms(level, coords)
        fleet_config.add_robot_coordinates_transformation(level, tf)

    # RMF_CORE Fleet Adapter: Manages delivery or loop requests
    adapter = rmf_adapter.Adapter.make(config['node_names']['rmf_fleet_adapter'])
    assert adapter, ("Adapter could not be init! "
                     "Ensure a ROS2 scheduler node is running")

    fleet_config.server_uri = server_uri
    fleet_handle = adapter.add_easy_fleet(fleet_config)

def main(argv=sys.argv):
    # Init rclpy
    rclpy.init(args=argv)
    rmf_adapter.init_rclcpp()


    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog="rmf_read_only_driver",
        description="Configure and spin up the fleet driver")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    parser.add_argument("-sim", "--use_sim_time", action="store_true",
                        help='Use sim time, default: false')
    parser.add_argument("-uri", "--server-uri", type=str)
    parser.add_argument("-nav", "--nav-graph", type=str)

    args = parser.parse_args(args_without_ros[1:])
    print(f"Starting fleet driver...")
    print(args)

    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    fleet_driver = FleetDriver(config)
    # Enable sim time for testing offline
    if args.use_sim_time:
        param = Parameter("use_sim_time", Parameter.Type.BOOL, True)
        fleet_driver.set_parameters([param])

    print(args)
    CreateAdapter(args.config_file, args.server_uri, args.nav_graph)

    spin_thread = threading.Thread(target=rclpy.spin, args=(fleet_driver,))
    spin_thread.start()


if __name__ == '__main__':
    main(sys.argv)