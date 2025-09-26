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
from rmf_fleet_msgs.msg import SwisslogRenalArea

from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSReliabilityPolicy as Reliability

# Define the waypoints for eastward checking, 
# first waypoint is the start of the corridor, 
# and the last waypoint is the end of the corridor
sw_waypoints_eastward = [
    "ToMC_2",
    "ToMC_3",
    "ToMC_4",
    "ToMC_5",
    "ToMC_6",
    "ToMC_7",
    "ToMC_8",
    "ToMC_9",
    "ToMC_10",
    "ToMC_11",
    "ToMC_12",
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
    "FromMC_72",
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
    "ToMC_1",
    "ToMC_2"
]

# 31 Aug 2025 tested
# sw_waypoints_eastward = [
#     "MB.B1.WL004.XL11.TG.toL12_7",
#     "MC.B1.WPDB51_ToMC_2",
#     "MC.B1.OW1.ML.ToMC_3",
#     "MC.B1.OWL.ML.ToMC_4",
#     "MC.B1.OW1.DB51.ToMC_5",
#     "MC.B1.OW1.DB51.ToMC_6",
#     "MC.B1.OW1.ML.ToMC_7",
#     "MC.B1.OW1.ML.ToMC_8",
#     "MC.B1.OW1.ML.ToMC_9",
#     "MC.B1.OW1.ML.ToMC_11",
#     "MC.B1.OW1.ML.WPDB52_ToMC_12",
#     "MC.B1.OW1.WL51.ToMC_14",
#     "MC.B1.OW1.WL51.ToMC_15",
#     "MC.B1.OW1.DB52.ToMC_16",
#     "MC.B1.OW1.DB52.ToMC_17",
#     "MC.B1.OW1.ML.ToMC_18",
#     "MC.B1.OW1.ML.ToMC_19",
#     "MC.B1.OW1.ML.ToMC_20",
#     "MC.B1.OW1.ML.ToMC_22",
#     "MC.B1.OW1.ML.ToMC_23",
#     "MC.B1.OW1.ML.ToMC_24",
#     "MC.B1.OW1.WL52.ToMC_26",
#     "MC.B1.OW1.WL52.ToMC_28",
#     "MC.B1.OW1.WL53.ToMC_30",
#     "MC.B1.OW1.WL53.ToMC_31",
#     "MC.B1.OW1.WL53.ToMC_32",
#     "MC.B1.ML.ToMC_33",
# ]
# 31 Aug 2025 Tested 
# sw_waypoints_westward = [
#     "MC.B1.OW1.ML.FromMC_51",
#     "MC.B1.OW1.WL53.FromMC_53",
#     "MC.B1.OW1.WL53.FromMC_54",
#     "MC.B1.OW1.ML.FromMC_55"
#     "MC.B1.OW1.ML.FromMC_56",
#     "MC.B1.OW1.WL52.FromMC_57",
#     "MC.B1.OW1.WL52.FromMC_59",
#     "MC.B1.OW1.WL52.FromMC_60",
#     "MC.B1.OW1.ML.FromMC_61",
#     "MC.B1.OW1.ML.FromMC_62",
#     "MC.B1.FromMC_63",
#     "MC.B1.OW1.ML.FromMC_64",
#     "MC.B1.OW1.ML.FromMC_65",
#     "MC.B1.OW1.DB52.FromMC_66",
#     "MC.B1.OW1.DB52.FromMC_67",
#     "MC.B1.OW1.DB52.FromMC_68",
#     "MC.B1.OW1.WL51.FromMC_70",
#     "MC.B1.OW1.WL51.FromMC_71",
#     "MC.B1.OW1.ML.WPFromMC_72",
#     "MC.B1.OW1.ML.FromMC_73",
#     "MC.B1.OW1.ML.FromMC_74",
#     "MC.B1.OW1.ML.FromMC_75",
#     "MC.B1.OW1.ML.FromMC_76",
#     "MC.B1.OW1.ML.FromMC_77",
#     "MC.B1.OW1.DB51.FromMC_80",
#     "MC.B1.OW1.ML.FromMC_81",
#     "MC.B1.OW1.WL51.FromMC_82",
# ]

class SwisslogAlertState:
    location: str | None
    is_eastward: bool | None
    is_westward: bool | None
    robot_id_renal: int | None
    robot_id_3Lift: int | None
    
    def __init__(self):
        self.is_eastward = False  # Direction
        self.is_westward = False  # Direction
        self.is_3Lift = False   # Location
        self.location = ""   # User-defined location
        self.robot_id_renal = None    # Robot ID
        self.robot_id_3Lift = None    # Robot ID of swisslog in 3 lift area
        
    def set_is_eastward(self, location: str):
        self.is_eastward = True
        self.is_westward = False
        self.location = location

    def set_is_westward(self, location: str):
        self.is_westward = True
        self.is_eastward = False
        self.location = location
        
    def reset(self):
        self.is_eastward = False
        self.is_westward = False
        self.is_3Lift = False
        self.location = ""
        self.robot_id_renal = None
        self.robot_id_3Lift = None

class FleetDriver(Node):
    def __init__(self, config):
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
            durability=Durability.TRANSIENT_LOCAL,
        )

        self.fleet_state_pub = self.create_publisher(
            FleetState,
            'fleet_states',
            qos_profile=volatile_qos)

        # Set up MQTT pub for renal area
        self.swisslog_area_pub = self.create_publisher(
            SwisslogRenalArea,
            'swisslog_renal_area_trigger',
            qos_profile=transient_qos
        )

        self.sw_state = SwisslogAlertState()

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
                self.mqtt_client.subscribe(mqtt_sub_topics)
            else:
                print(f'[{self.fleet_name}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client(self.fleet_name)
        self.mqtt_client.username_pw_set(mqtt_config['connect']['username'],
                                         mqtt_config['connect']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['connect']['server_url']) 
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

        swisslog_state_msg = SwisslogRenalArea()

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
            robot_time = self.get_clock().now()
            location.x = rmf_pose[0]
            location.y = rmf_pose[1]
            location.yaw = rmf_pose[2]
            location.level_name = current_rmf_map
            robot_state.location = location
            robot_list = []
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
                    current_node = robot['currentNode']['name']
                except (KeyError, TypeError):
                    current_node = None

                # For detecting robot's direction in the renal area
                if  current_node is None:
                    continue
                
                in_area = self.check_node_in_list(pt['name'], sw_waypoints_3_lift)

                # First time we see a robot in the area, remember which one
                if self.sw_state.robot_id_3Lift is None and in_area:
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
   
            # Add the point to the robot's path
            robots.append(robot_state)
              
            # since we only get data from current node we can ignore next node 
            try:
                current_node = robot['currentNode']['name']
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
    
            if self.sw_state.is_eastward:
                swisslog_state_msg.direction = "Eastward" 
                swisslog_state_msg.is_in_area = True
            elif self.sw_state.is_westward:
                swisslog_state_msg.direction = "Westward" 
                swisslog_state_msg.is_in_area = True
            else:
                swisslog_state_msg.direction = ""
                swisslog_state_msg.is_in_area = False

        # Publish fleet state
        fleet_state_msg.name = self.fleet_name
        fleet_state_msg.robots = robots
        self.fleet_state_pub.publish(fleet_state_msg)
        # Create and publish the SwissLogAlert message
        self.swisslog_area_pub.publish(swisslog_state_msg)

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
        if self.check_node_in_list(current_node, sw_waypoints_eastward):
            self.get_logger().info(f"Direction detected: EASTBOUND from {current_node}")
            self.sw_state.set_is_eastward(current_node)
            return True 
        # TODO: simple fix for now, if robot is in 3 lift area, we assume it is going westward, can extend the logic later with different rmf_msg for different areas 
        # e.g. 3 lift area vs renal area: is_in_3lift_area, is_in_renal_area, direction_3lift, direction_renal etc.
        elif self.check_node_in_list(current_node, sw_waypoints_westward) or self.sw_state.is_3Lift:
            self.get_logger().info(f"Direction detected: WESTBOUND from {current_node}")
            self.sw_state.set_is_westward(current_node)
            return True
        else:
            self.get_logger().warn(f"Current node not in any lists, {current_node}")
        
        return False

    def check_node_in_list(self, node_name: str, wp_list: list) -> bool:
        if node_name is None or node_name == "":
            return False
        last_segment = node_name.split('.')[-1]  # get last segment after "."
        return last_segment in set(wp_list)

def main(argv=sys.argv):
    # Init rclpy
    rclpy.init(args=argv)
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog="rmf_read_only_driver",
        description="Configure and spin up the fleet driver")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    parser.add_argument("-sim", "--use_sim_time", action="store_true",
                        help='Use sim time, default: false')
    args = parser.parse_args(args_without_ros[1:])
    print(f"Starting fleet driver...")

    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    fleet_driver = FleetDriver(config)
    # Enable sim time for testing offline
    if args.use_sim_time:
        param = Parameter("use_sim_time", Parameter.Type.BOOL, True)
        fleet_driver.set_parameters([param])

    spin_thread = threading.Thread(target=rclpy.spin, args=(fleet_driver,))
    spin_thread.start()


if __name__ == '__main__':
    main(sys.argv)