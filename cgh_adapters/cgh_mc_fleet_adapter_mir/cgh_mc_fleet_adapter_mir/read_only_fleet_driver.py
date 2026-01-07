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

from rmf_fleet_msgs.msg import SwisslogRenalArea

from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSReliabilityPolicy as Reliability

# Define the waypoints for eastward checking, 
# first waypoint is the start of the corridor, 
# and the last waypoint is the end of the corridor
sw_waypoints_eastward = [
    "WPDB51_ToMC_2",
    "ToMC_3",
    "ToMC_4",
    "ToMC_5",
    "ToMC_6",
    "ToMC_7",
    "ToMC_8",
    "ToMC_9",
    "ToMC_10",
    "ToMC_11",
    "ML.WPDB52_ToMC_12",
    "ToMC_13",
    "ToMC_14",
    "ToMC_15",
    "ToMC_16",
    "ToMC_17",
    "ToMC_18",
    "ToMC_19",
    "ToMC_20",
    "ToMC_21",
    "ToMC_22",
    "ToMC_23",
    "ToMC_24",
    "ToMC_25",
    "ToMC_26",
    "ToMC_27",
    "ToMC_28",
    "ToMC_29",
    "ToMC_30",
    "ToMC_31",
    "ToMC_32",
    "ToMC_33",
]

# Define the waypoints for westward checking,
# first waypoint is the start of the corridor,
# and the last waypoint is the end of the corridor
sw_waypoints_westward = [
    "FromMC_51",
    "FromMC_52",
    "FromMC_53",
    "FromMC_54",
    "FromMC_55",
    "FromMC_56",
    "FromMC_57",
    "FromMC_58",
    "FromMC_59",
    "FromMC_60",
    "FromMC_61",
    "FromMC_62",
    "FromMC_63",
    "FromMC_64",
    "FromMC_65",
    "FromMC_66",
    "FromMC_67",
    "FromMC_68",
    "FromMC_69",
    "FromMC_70",
    "FromMC_71",
    "WPFromMC_72",
    "FromMC_73",
    "FromMC_74",
    "FromMC_75",
    "FromMC_76",
    "FromMC_77",
    "FromMC_78",
    "FromMC_79",
    "FromMC_80",
    "FromMC_81",
    "FromMC_82"
]

sw_waypoints_3_lift = [
    "WPDB51_ToMC_1",
    "WPDB51_ToMC_2"
]

MAX_DIRECTION_NOT_DETECTED = 30

class SwisslogAlertState:
    def __init__(self, node, countdown=60):
        self.node = node
        self.is_eastward = False
        self.is_westward = False
        self.is_3Lift = False
        self.location = ""
        self.robot_id_renal = None
        self.robot_id_3Lift = None
        self.timer = 0
        self.countdown = countdown
        self._ros_timer = None  # ✅ initialize so it's always defined

    def set_is_eastward(self, location: str):
        self.is_eastward = True
        self.is_westward = False
        self.location = location
        self.reset_timer()
        self.start_timer()

    def set_is_westward(self, location: str):
        self.is_westward = True
        self.is_eastward = False
        self.location = location
        self.reset_timer()
        self.start_timer()

    def reset(self):
        self.is_eastward = False
        self.is_westward = False
        self.is_3Lift = False
        self.location = ""
        self.robot_id_renal = None
        self.robot_id_3Lift = None
        self.stop_timer()  # ✅ stop background ticking when resetting
        self.countdown = 30

    # ---------- TIMER MANAGEMENT ----------
    def _tick(self):
        self.timer += 1
        self.node.get_logger().debug(f"[renal] tick {self.timer}/{self.countdown}")
        if self.timer >= self.countdown:
            self.node.get_logger().warn("[renal] direction timed out; clearing state")
            self.reset()  # ✅ will also stop the timer

    def start_timer(self):
        if self._ros_timer is None:
            self.node.get_logger().debug("[renal] starting countdown timer")
            self._ros_timer = self.node.create_timer(1.0, self._tick)

    def reset_timer(self):
        self.node.get_logger().debug("[renal] resetting countdown timer")
        self.timer = 0

    def stop_timer(self):
        if self._ros_timer is not None:
            self.node.get_logger().debug("[renal] stopping countdown timer")
            self._ros_timer.cancel()
            self._ros_timer = None
        self.timer = 0

class FleetDriver(Node):
    def __init__(self, config, nav_path=None):
        self.fleet_name = config['rmf_fleet']['fleet_name']
        super().__init__(f'{self.fleet_name}_fleet_driver')
        self.map_name = config['rmf_fleet']['map_name']
        self.speed = config['rmf_fleet']['speed']
        self.swisslog_state_msg = SwisslogRenalArea() 
        self.swisslog_state_msg.direction = ""
        self.swisslog_state_msg.is_in_area = False
        self.number_direction_not_detected = 0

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
            durability=Durability.TRANSIENT_LOCAL,
        )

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

        # Set up MQTT pub for renal area
        self.swisslog_area_pub = self.create_publisher(
            SwisslogRenalArea,
            'swisslog_renal_area_trigger',
            qos_profile=transient_qos
        )

        self.sw_state = SwisslogAlertState(node=self, countdown=60)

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

        if payload_robots.__len__() == 0 or payload_robots is None:
            self.get_logger().warn(
                f"No data recived from Swisslog."
            )
            return

        for robot in payload_robots:
            if 'cgh-romi-swisslog-MB' not in str(robot['id']):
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
            cp_node_list = []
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

                if (self.speed is None or self.speed <= 0):
                    self.get_logger().warn(
                        f"Speed is not set or set to {self.speed}, which is not valid. "
                        "Setting speed to 0.1 m/s."
                    )
                    self.speed = 0.1
                    #return
            
                estimate_t = self.euclidean_distance(pt_loc.x, pt_loc.y, location.x, location.y)/self.speed
                pt_time = robot_time + Duration(seconds=estimate_t)
                pt_loc.t = pt_time.to_msg()

                robot_state.path.append(pt_loc)
                
                try:
                    current_node = self.check_valid_node(robot['currentNode']['name'])
                except (KeyError, TypeError):
                    current_node = None
                
                # For detecting robot's direction in the renal area
                if  current_node is None:
                    continue
                
                in_area = self.check_node_in_list(pt['name'], sw_waypoints_3_lift)
                #cp_node_list.append(pt['name'])
                # First time we see a robot in the area, remember which one
                if self.sw_state.robot_id_3Lift is None and in_area:
                    self.sw_state.reset()
                    self.sw_state.robot_id_3Lift = robot['id']
                    self.sw_state.is_3Lift = True
                    self.get_logger().warn(
                        f"Found Swisslog robot [{robot['id']}], trajectory extends into Fire lift area, Current Node: [{current_node}]"
                    )

                # Filter out other robots once we know which robot is in the 3 lift area
                if self.sw_state.robot_id_3Lift is not None and self.sw_state.robot_id_3Lift != robot['id']:
                    continue
                
                if in_area:
                    if not self.sw_state.is_3Lift:
                        self.sw_state.is_3Lift = True
                        self.get_logger().info(
                            f"Swisslog robot [{robot['id']}] trajectory extends into Fire lift area, Current Node: [{current_node}]"
                        )
                else: # Swisslog is out of the 3 lift area
                    if self.sw_state.is_3Lift:
                        self.sw_state.is_3Lift = False
                        self.sw_state.robot_id_3Lift = None
                        self.get_logger().info(
                            f"Swisslog robot [{robot['id']}] trajectory has left Fire lift area, Current Node: [{current_node}]"
                        )

            # self.get_logger().warn(
            #         f"Robot with ID: [{robot['id']}], CP node list: [{cp_node_list}]"
            #     )
            # Add the point to the robot's path
            robots.append(robot_state)

            try:
                current_node = self.check_valid_node(robot['currentNode']['name'])
            except (KeyError, TypeError):
                current_node = None
              
            # For detecting robot's direction in the renal area
            if  current_node is None:
                continue
            
            # do this one time to get the robot id
            if self.sw_state.robot_id_renal is None:
                # if there is a direction detected, assign the robot id
                if self.swisslog_direction_update(current_node):
                    self.sw_state.robot_id_renal = robot['id']
                    self.get_logger().warn(
                        f"Found Swisslog robot with ID: [{robot['id']}] in Renal Area, Current Node: [{current_node}]"
                    )
                continue
            
            # once we know which robot is in the renal area, we only track that robot
            if self.sw_state.robot_id_renal is not None and self.sw_state.robot_id_renal != robot['id']:
                # Swisslog went missing, reset state
                continue

            self.get_logger().info(
                f"Swisslog robot [{robot['id']}] in Renal Area, Current Node: [{current_node}]"
            )

            if self.swisslog_direction_update(current_node) is False:
                # Robot is not in the renal area
                self.sw_state.reset()
                continue
    
        # Publish fleet state
        fleet_state_msg.name = self.fleet_name
        fleet_state_msg.robots = robots
        self.fleet_state_pub.publish(fleet_state_msg)
        # Create and publish the SwissLogAlert message

        if self.sw_state.is_eastward:
            self.swisslog_state_msg.direction = "Eastward" 
            self.swisslog_state_msg.is_in_area = True
            self.number_direction_not_detected = 0
        elif self.sw_state.is_westward:
            self.swisslog_state_msg.direction = "Westward" 
            self.swisslog_state_msg.is_in_area = True
            self.number_direction_not_detected = 0
        else:
            if self.number_direction_not_detected > MAX_DIRECTION_NOT_DETECTED:
                self.swisslog_state_msg.direction = ""
                self.swisslog_state_msg.is_in_area = False
                self.number_direction_not_detected = 0
            else: 
                self.number_direction_not_detected += 1

        self.swisslog_area_pub.publish(self.swisslog_state_msg)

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
    
    def swisslog_direction_update(self, current_node: str):
        
        eastward = self.check_node_in_list(current_node, sw_waypoints_eastward)
        westward = self.check_node_in_list(current_node, sw_waypoints_westward)
        
        # if we already know the direction, check if we have exited the renal area
        if self.sw_state.is_eastward:
            if self.check_last_node_in_list(current_node, sw_waypoints_eastward):
                self.get_logger().warn(f"Swisslog has exited Renal Area going EASTBOUND, Current Node: {current_node}")
                self.sw_state.stop_timer()
                self.sw_state.reset()
                return False
            if eastward:
                # reset timer if still in the area
                self.sw_state.reset_timer()
            self.get_logger().info(f"Direction detected: EASTBOUND from {current_node}, reset countdown: {self.sw_state.countdown - self.sw_state.timer}")
            return True
        
        elif self.sw_state.is_westward:
            if self.check_last_node_in_list(current_node, sw_waypoints_westward):
                self.get_logger().warn(f"Swisslog has exited Renal Area going WESTBOUND, Current Node: {current_node}")
                self.sw_state.stop_timer()
                self.sw_state.reset()
                return False           
            if westward:
                # reset timer if still in the area
                self.sw_state.reset_timer() 
            self.get_logger().info(f"Direction detected: WESTBOUND from {current_node}, reset countdown: {self.sw_state.countdown - self.sw_state.timer}")
            return True
                
        # if we don't know the direction yet, check if we can determine it
        if westward:
            self.get_logger().info(f"Swisslog has entered Renal Area going WESTBOUND, Current Node: {current_node}")
            self.sw_state.set_is_westward(current_node)
            return True
        # TODO: simple fix for now, if robot is in 3 lift area, we assume it is going westward, can extend the logic later with different rmf_msg for different areas 
        # e.g. 3 lift area vs renal area: is_in_3lift_area, is_in_renal_area, direction_3lift, direction_renal etc.
        elif eastward or self.sw_state.is_3Lift:
            self.get_logger().info(f"Swisslog has entered Renal Area going EASTBOUND, Current Node: {current_node}")
            self.sw_state.set_is_eastward(current_node)
            return True 
        # elif self.sw_state.is_3Lift:
        #     self.get_logger().info(f"Swisslog has entered Lift area Area going EASTBOUND, Current Node: {current_node}")
        #     self.sw_state.set_is_eastward(current_node)
        #     return True 
        
        self.get_logger().warn(f"Current node not in any lists, {current_node}")
        return False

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

    def check_node_in_list(self, node_name: str, wp_list: list) -> bool:
        if node_name is None or node_name == "":
            return False
        last_segment = node_name.split('.')[-1]  # get last segment after "."
        return last_segment in set(wp_list)

    def check_last_node_in_list(self, node_name: str, wp_list: list) -> bool:
        if node_name is None or node_name == "":
            return False
        last_segment = node_name.split('.')[-1]  # get last segment after "."
        return last_segment == wp_list[-1]
    
    def check_valid_node(self, node):
        try:
            current_node = node
        except (KeyError, TypeError):
            current_node = None
        return current_node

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