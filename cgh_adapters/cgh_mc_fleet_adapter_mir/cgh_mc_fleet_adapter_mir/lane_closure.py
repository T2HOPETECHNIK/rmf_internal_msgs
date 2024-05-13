import sys
import yaml
import math
import threading
import datetime
import argparse
from collections import OrderedDict
import bisect
from functools import total_ordering
from zoneinfo import ZoneInfo

from icecream import ic

import rclpy
from rclpy.node import Node, Publisher
from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability

import rmf_adapter
import rmf_adapter.easy_full_control as rmf_easy
from rmf_fleet_msgs.msg import FleetState
from rmf_fleet_msgs.msg import ClosedLanes
from rmf_fleet_msgs.msg import LaneRequest
from rmf_fleet_msgs.msg import ModeRequest
from rmf_fleet_msgs.msg import RobotMode

import numpy as np


class LaneTracker:
    def __init__(self,
                 target_map,
                 target_wp_pos,
                 target_lane,
                 threshold,
                 limit,
                 publisher,
                 fleet_name):
        self.target_map = target_map
        self.target_wp_pos = target_wp_pos
        self.target_lane = target_lane
        self.threshold = threshold
        self.robots_nearby = set()
        self.publisher = publisher
        self.limit = limit
        self.fleet_name = fleet_name

    def am_i_near(self, robot_name, map, pos):
        if map != self.target_map:
            return
        # Obtain location of target
        if self.dist(self.target_wp_pos, pos) <= self.threshold:
            self.i_am_near(robot_name)
        else:
            self.i_am_far(robot_name)

    def i_am_near(self, robot_name):
        if robot_name not in self.robots_nearby:
            self.robots_nearby.add(robot_name)
            if len(self.robots_nearby) >= self.limit:
                self.close_lane()

    def i_am_far(self, robot_name):
        if robot_name in self.robots_nearby:
            self.robots_nearby.remove(robot_name)
            if len(self.robots_nearby) < self.limit:
                self.open_lane()

    def close_lane(self):
        request_msg = LaneRequest()
        request_msg.fleet_name = self.fleet_name
        request_msg.close_lanes = [self.target_lane]
        self.publisher.publish(request_msg)

    def open_lane(self):
        request_msg = LaneRequest()
        request_msg.fleet_name = self.fleet_name
        request_msg.open_lanes = [self.target_lane]
        self.publisher.publish(request_msg)

    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)


class LaneClosure(Node):
    def __init__(self, fleet_name, graph, lane_closure_config):
        super().__init__(f'{fleet_name}_lane_closure_supervisor')
        self.fleet_name = fleet_name
        self.graph = graph
        self.config = lane_closure_config
        self.closed_lanes = set()

        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=1,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL,
        )
        self.lane_request_pub = self.create_publisher(
        LaneRequest,
        'lane_closure_requests',
        qos_profile=qos_profile_system_default,
    )

        # Track where the robots are
        fleet_states_sub = self.create_subscription(
            FleetState,
            'fleet_states',
            self.fleet_state_cb,
            qos_profile=qos_profile_system_default,
        )

        self.lane_trackers = self.create_lane_trackers()

    def create_lane_trackers(self):
        lane_trackers = []
        for closure_name, closure_data in self.config.items():
            lane_entry_wp = closure_data['lane_entry_wp']
            lane_exit_wp = closure_data['lane_exit_wp']
            threshold = closure_data['threshold']
            robot_limit = closure_data['robot_limit']
            target_map = closure_data['target_map']

            # Find the target lane index for each lane closure
            target_lane = None
            lane_entry_wp_idx = self.graph.find_waypoint(lane_entry_wp).index
            lane_exit_wp_idx = self.graph.find_waypoint(lane_exit_wp).index
            for i in range(self.graph.num_lanes):
                graph_lane = self.graph.get_lane(i)
                if graph_lane.entry.waypoint_index != lane_entry_wp_idx:
                    continue
                if graph_lane.exit.waypoint_index != lane_exit_wp_idx:
                    continue
                # We've got our lane
                target_lane = graph_lane.index
                self.get_logger().info(
                    f'Tracking target lane id [{target_lane}]')
                break
            assert target_lane is not None, (
                f'Unable to find target lane id!'
            )

            # Find the target waypoint position for each lane closure
            target_wp = closure_data['target_wp']
            target_wp_pos = self.graph.find_waypoint(target_wp).location
            assert target_wp_pos is not None, (
                f'Unable to find target waypoint mir pos!'
            )

            lane_trackers.append(LaneTracker(
                target_map,
                target_wp_pos,
                target_lane,
                threshold,
                robot_limit,
                self.lane_request_pub,
                self.fleet_name)
            )
        return lane_trackers

    def fleet_state_cb(self, msg):
        if msg.name != self.fleet_name:
            return
        if len(self.lane_trackers) < 1:
            return
        for robot in msg.robots:
            robot_pos = [robot.location.x, robot.location.y]
            for tracker in self.lane_trackers:
                tracker.am_i_near(robot.name,
                                  robot.location.level_name,
                                  robot_pos)


def main(argv=sys.argv):
    rclpy.init(args=argv)
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog='rmf_charging_schedule',
        description='Manage a fixed 24-hour charger schedule rotation',
    )
    parser.add_argument(
        '-c',
        '--config_file',
        type=str,
        required=True,
        help='Path to the config.yaml file',
    )
    parser.add_argument(
        '-n',
        '--nav_graph',
        type=str,
        required=True,
        help='Path to the nav_graph for this fleet adapter',
    )

    args = parser.parse_args(args_without_ros[1:])
    config_path = args.config_file
    nav_graph_path = args.nav_graph

    fleet_config = rmf_easy.FleetConfiguration.from_config_files(
        config_path, nav_graph_path
    )
    assert fleet_config, f'Failed to parse config file [{config_path}]'

    with open(config_path, 'r') as f:
        config_yaml = yaml.safe_load(f)

    fleet_name = fleet_config.fleet_name
    rmf_graph = fleet_config.graph
    assert rmf_graph is not None, f'RMF graph is none!!!'
    lane_closure_config = config_yaml['rmf_fleet'].get('lane_closures')
    assert lane_closure_config is not None, 'Lane closure config not found!'

    lane_closure_supervisor = LaneClosure(fleet_name,
                                          rmf_graph,
                                          lane_closure_config)

    spin_thread = threading.Thread(target=rclpy.spin,
                                   args=(lane_closure_supervisor,))
    spin_thread.start()


if __name__ == '__main__':
    main(sys.argv)
