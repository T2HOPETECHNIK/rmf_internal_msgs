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
from rclpy.duration import Duration

import rmf_adapter
from rmf_adapter import Transformation
import rmf_adapter.easy_full_control as rmf_easy

from rmf_fleet_msgs.msg import FleetState, RobotState, Location
from rmf_building_map_msgs.msg import Graph, GraphNode, GraphEdge, Param

from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSReliabilityPolicy as Reliability


class FleetDriver(Node):
    def __init__(self, config, nav_path=None):
        self.fleet_name = config['rmf_fleet']['fleet_name']
        super().__init__(f'{self.fleet_name}_fleet_driver')
        self.map_name = config['rmf_fleet']['map_name']
        self.speed = config['rmf_fleet']['speed']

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

        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=1,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL)

        self.fleet_state_pub = self.create_publisher(
            FleetState,
            'fleet_states',
            qos_profile=volatile_qos)

        # Publish nav graph for visualization
        self.nav_graph_pub = self.create_publisher(
            Graph,
            'nav_graphs',
            qos_profile=transient_qos)

        if nav_path:
            self._publish_nav_graph(nav_path)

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

    def euclidean_distance(self, x1, y1, x2, y2):
        return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)

    def update_robot_state(self, robot_states):
        payload_robots = robot_states['robots']

        fleet_state_msg = FleetState()
        robots = []

        for robot in payload_robots:
            if 'cgh-romi-swisslog-IB' not in str(robot['id']):
                continue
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
            robot_time = self.get_clock().now()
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

                estimate_t = self.euclidean_distance(pt_loc.x, pt_loc.y, location.x, location.y)/self.speed
                pt_time = robot_time + Duration(seconds=estimate_t)
                pt_loc.t = pt_time.to_msg()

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

    def _publish_nav_graph(self, nav_graph_path):
        """Load and publish the nav graph for visualization"""
        import os
        if not nav_graph_path or not os.path.exists(nav_graph_path):
            self.get_logger().info(f"Skipping nav graph publishing (path: {nav_graph_path})")
            return

        self.get_logger().info(f"Loading nav graph from: {nav_graph_path}")
        try:
            # Parse YAML directly
            with open(nav_graph_path, 'r') as f:
                yaml_data = yaml.safe_load(f)

            if not yaml_data or 'levels' not in yaml_data:
                self.get_logger().error(f"Invalid nav graph format in {nav_graph_path}")
                return

            # Create graph message
            graph_msg = Graph()
            graph_msg.name = self.fleet_name

            # Build vertex index mapping: (level_name, vertex_idx) -> global_idx
            vertex_map = {}
            global_vertex_idx = 0

            # Process all vertices from all levels
            for level_name, level_data in yaml_data['levels'].items():
                if 'vertices' not in level_data:
                    continue

                for local_idx, vertex in enumerate(level_data['vertices']):
                    node = GraphNode()
                    node.x = float(vertex[0])
                    node.y = float(vertex[1])
                    node.name = vertex[2].get('name', f"{level_name}_wp_{local_idx}") if len(vertex) >= 3 and isinstance(vertex[2], dict) else f"{level_name}_wp_{local_idx}"

                    # Add map name parameter
                    map_param = Param()
                    map_param.name = "map_name"
                    map_param.type = 1  # STRING type
                    map_param.value_string = level_name
                    node.params.append(map_param)

                    # Add holding point parameter if present
                    if len(vertex) >= 3 and isinstance(vertex[2], dict):
                        if 'is_holding_point' in vertex[2]:
                            holding_param = Param()
                            holding_param.name = "is_holding_point"
                            holding_param.type = 4  # BOOL type
                            holding_param.value_bool = vertex[2]['is_holding_point']
                            node.params.append(holding_param)

                        # Add mutex parameter if present
                        if 'mutex' in vertex[2]:
                            mutex_param = Param()
                            mutex_param.name = "mutex"
                            mutex_param.type = 1  # STRING type
                            mutex_param.value_string = vertex[2]['mutex']
                            node.params.append(mutex_param)

                    graph_msg.vertices.append(node)
                    vertex_map[(level_name, local_idx)] = global_vertex_idx
                    global_vertex_idx += 1

            # Process all lanes from all levels
            for level_name, level_data in yaml_data['levels'].items():
                if 'lanes' not in level_data:
                    continue

                for lane_data in level_data['lanes']:
                    v1_local = lane_data[0]
                    v2_local = lane_data[1]

                    # Get global indices
                    v1_global = vertex_map.get((level_name, v1_local))
                    v2_global = vertex_map.get((level_name, v2_local))

                    if v1_global is None or v2_global is None:
                        self.get_logger().warn(f"Skipping lane with invalid vertex indices: {v1_local} -> {v2_local}")
                        continue

                    edge_msg = GraphEdge()
                    edge_msg.v1_idx = v1_global
                    edge_msg.v2_idx = v2_global
                    edge_msg.edge_type = 0  # Regular edge

                    # Add mutex parameter for lane if present
                    if len(lane_data) >= 3 and isinstance(lane_data[2], dict):
                        if 'mutex' in lane_data[2]:
                            mutex_param = Param()
                            mutex_param.name = "mutex"
                            mutex_param.type = 1  # STRING type
                            mutex_param.value_string = lane_data[2]['mutex']
                            edge_msg.params.append(mutex_param)

                    graph_msg.edges.append(edge_msg)

            # Publish the nav graph
            self.nav_graph_pub.publish(graph_msg)
            self.get_logger().info(
                f"Published nav graph '{graph_msg.name}' with "
                f"{len(graph_msg.vertices)} vertices and {len(graph_msg.edges)} edges")

        except Exception as e:
            self.get_logger().error(f"Failed to publish nav graph: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())


def main(argv=sys.argv):
    # Init rclpy
    rclpy.init(args=argv)
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog="rmf_read_only_driver",
        description="Configure and spin up the fleet driver")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    parser.add_argument("-n", "--nav_graph", type=str, required=False,
                        help="Path to the nav_graph for this fleet adapter")
    parser.add_argument("-sim", "--use_sim_time", action="store_true",
                        help='Use sim time, default: false')
    args = parser.parse_args(args_without_ros[1:])
    print(f"Starting fleet driver...")

    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    fleet_driver = FleetDriver(config, args.nav_graph)
    # Enable sim time for testing offline
    if args.use_sim_time:
        param = Parameter("use_sim_time", Parameter.Type.BOOL, True)
        fleet_driver.set_parameters([param])

    spin_thread = threading.Thread(target=rclpy.spin, args=(fleet_driver,))
    spin_thread.start()


if __name__ == '__main__':
    main(sys.argv)