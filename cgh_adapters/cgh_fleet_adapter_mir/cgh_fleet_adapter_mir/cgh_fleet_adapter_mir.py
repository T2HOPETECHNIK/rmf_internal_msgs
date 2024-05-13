import asyncio
import sys
import yaml
import json
import nudged
import argparse
import time
import threading
from pprint import pprint
from functools import partial

import rclpy
import rclpy.node
from rclpy.duration import Duration

from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability
from rmf_fleet_msgs.msg import ClosedLanes
from rmf_fleet_msgs.msg import LaneRequest

import rmf_adapter
import rmf_adapter.easy_full_control as rmf_easy
from rmf_adapter import Transformation
from icecream import ic
import numpy as np
from .robot_adapter_mir import RobotAdapterMiR, LotDispatcher, LanePolice

###############################################################################
# HELPER FUNCTIONS AND CLASSES
###############################################################################
def sanitise_dict(dictionary, inplace=False, recursive=False):
    """Remove dictionary Nones."""
    if type(dictionary) is not dict:
        return dictionary

    output = {}

    if inplace:
        del_keys = set()

        for key, val in dictionary.items():
            if val is None:
                del_keys.add(key)
            elif recursive:
                sanitise_dict(dictionary[key], True, True)

        for key in del_keys:
            del dictionary[key]

        output = dictionary
    else:
        for key, val in dictionary.items():
            if val is None:
                continue
            else:
                if recursive:
                    val = sanitise_dict(val, False, True)
                output[key] = val

    return output


def compute_transforms(level, coords, node=None):
    """Get transforms between RMF and MIR coordinates."""
    rmf_coords = coords['rmf']
    mir_coords = coords['mir']
    tf = nudged.estimate(rmf_coords, mir_coords)
    if node:
        mse = nudged.estimate_error(tf, rmf_coords, mir_coords)
        node.get_logger().info(
            f"Transformation error estimate for {level}: {mse}"
        )

    return Transformation(
        tf.get_rotation(),
        tf.get_scale(),
        tf.get_translation()
    )


class FleetAdapterMiR:
    def __init__(
        self,
        cmd_node,
        adapter,
        fleet_handle,
        robot_handles: list[RobotAdapterMiR],
        frequency,
        event_loop,
    ):
        self.event_loop = event_loop
        self.adapter = adapter
        self.fleet_handle = fleet_handle
        self.robot_handles: list[RobotAdapterMiR] = robot_handles
        self.node = cmd_node
        if frequency > 0.0:
            self.period = 1.0/frequency
        else:
            raise Exception(f'Invalid robot update frequency: {frequency}')
        self.robot_update_jobs = {}

    async def state_updates(self):
        robot_updaters = []
        for robot in self.robot_handles:
            robot_updaters.append(robot.update_loop(self.period))
        await asyncio.gather(*robot_updaters)
        
    def update_loop(self):
        asyncio.set_event_loop(self.event_loop)
        self.event_loop.run_until_complete(self.state_updates())

    def start(self):
        update_thread = threading.Thread(target=self.update_loop)
        update_thread.start()

        # Create the executor for the logger node
        rclpy_executor = rclpy.executors.SingleThreadedExecutor()
        rclpy_executor.add_node(self.node)

        self.adapter.start()
        rclpy_executor.spin()

        self.node.destroy_node()
        rclpy_executor.shutdown()
        rclpy.shutdown()


def create_fleet(fleet_config, config_yaml, cmd_node, rmf_missions, arg_server_uri) -> FleetAdapterMiR:
    """Create RMF Adapter and fleet handle"""
    for level, coords in config_yaml['conversions']['reference_coordinates'].items():
        tf = compute_transforms(level, coords, cmd_node)
        fleet_config.add_robot_coordinates_transformation(level, tf)

    # RMF_CORE Fleet Adapter: Manages delivery or loop requests
    adapter = rmf_adapter.Adapter.make(config_yaml['node_names']['rmf_fleet_adapter'])
    assert adapter, ("Adapter could not be init! "
                     "Ensure a ROS2 scheduler node is running")

    if arg_server_uri:
        server_uri = arg_server_uri
    else:
        cmd_node.declare_parameter('server_uri', '')
        server_uri = cmd_node.get_parameter(
            'server_uri'
        ).get_parameter_value().string_value
    if server_uri == '':
        server_uri = None

    fleet_config.server_uri = server_uri
    fleet_handle = adapter.add_easy_fleet(fleet_config)

    conversions = config_yaml['conversions']
    pickup_config = config_yaml['rmf_delivery']
    update_frequency = config_yaml['rmf_fleet']['robot_state_update_frequency']
    debug = config_yaml['rmf_fleet']['debug']
    task_replan_interval = config_yaml['rmf_fleet'].get('reassign_task_interval', 300)  # seconds

    dispatch_zones = pickup_config['zones']
    refresh_interval = pickup_config.get('lot_refresh_interval', 2)  # hours
    lot_dispatcher = LotDispatcher(dispatch_zones, refresh_interval)

    event_loop = asyncio.new_event_loop()

    # Add task replan to fleet adapter
    def _reassign_dispatched_tasks():
        fleet_handle.more().reassign_dispatched_tasks()
        cmd_node.get_logger().info(
            f'Fleet [{fleet_config.fleet_name}] trigger task reassignment!'
        )
    cmd_node.create_timer(task_replan_interval, _reassign_dispatched_tasks)

    # Create a lane request publisher
    closed_lanes = set()
    def lane_request_cb(msg):
        if (msg.fleet_name is None or
            msg.fleet_name != fleet_handle.more().fleet_name):
            return

        fleet_handle.more().open_lanes(msg.open_lanes)
        fleet_handle.more().close_lanes(msg.close_lanes)

        for lane_idx in msg.close_lanes:
            cmd_node.get_logger().debug(
                f'Fleet [{fleet_handle.more().fleet_name}]: '
                f'Closing lane index [{lane_idx}]')
            closed_lanes.add(lane_idx)

        for lane_idx in msg.open_lanes:
            cmd_node.get_logger().debug(
                f'Fleet [{fleet_handle.more().fleet_name}]: '
                f'Opening lane index [{lane_idx}]')
            closed_lanes.remove(lane_idx)

        state_msg = ClosedLanes()
        state_msg.fleet_name = fleet_handle.more().fleet_name
        state_msg.closed_lanes = list(closed_lanes)
        closed_lanes_pub.publish(state_msg)
    transient_qos = QoSProfile(
        history=History.KEEP_LAST,
        depth=1,
        reliability=Reliability.RELIABLE,
        durability=Durability.TRANSIENT_LOCAL,
    )
    closed_lanes_pub = cmd_node.create_publisher(
        ClosedLanes, 'closed_lanes', qos_profile=transient_qos
    )
    cmd_node.create_subscription(
        LaneRequest,
        'lane_closure_requests',
        lane_request_cb,
        qos_profile=qos_profile_system_default,
    )

    lane_closures = config_yaml['rmf_fleet'].get('lane_closures')
    lane_trackers = []
    if lane_closures is not None:
        transform = fleet_config.transformations_to_robot_coordinates
        for closure_name, closure_data in lane_closures.items():
            lane_entry_wp = closure_data['lane_entry_wp']
            lane_exit_wp = closure_data['lane_exit_wp']
            threshold = closure_data['threshold']
            robot_limit = closure_data['robot_limit']

            # Find the target lane index for each lane closure
            target_lane = None
            rmf_graph = fleet_config.graph
            lane_entry_wp_idx = rmf_graph.find_waypoint(lane_entry_wp).index
            lane_exit_wp_idx = rmf_graph.find_waypoint(lane_exit_wp).index
            for i in range(rmf_graph.num_lanes):
                graph_lane = rmf_graph.get_lane(i)
                if graph_lane.entry.waypoint_index != lane_entry_wp_idx:
                    continue
                if graph_lane.exit.waypoint_index != lane_exit_wp_idx:
                    continue
                # We've got our lane
                target_lane = graph_lane.index
                cmd_node.get_logger().info(
                    f'Tracking target lane id [{target_lane}]')
                break
            assert target_lane is not None, (
                f'Unable to find target lane id!'
            )

            # Find the target waypoint position for each lane closure
            target_wp_pos = None
            target_wp = closure_data['target_wp']
            target_wp_map = closure_data['target_wp_map']
            transform_current_map = transform.get(target_wp_map)
            rmf_pose = rmf_graph.find_waypoint(target_wp).location
            new_rmf_pose = np.array([rmf_pose[0], rmf_pose[1], 0.0])
            target_wp_pos = transform_current_map.apply(new_rmf_pose)
            assert target_wp_pos is not None, (
                f'Unable to find target waypoint mir pos!'
            )

            lane_trackers.append(LanePolice(
                target_wp,
                target_wp_pos,
                target_lane,
                threshold,
                robot_limit,
                closed_lanes_pub,
                fleet_handle,
                rmf_graph,
                closed_lanes)
            )

    robots_handles = []
    for robot_name, rmf_config in fleet_config.known_robot_configurations.items():
        mir_config = config_yaml['rmf_fleet']['robots'][robot_name]['mir_config']
        robots_handles.append(RobotAdapterMiR(
            robot_name,
            rmf_config,
            mir_config,
            pickup_config,
            conversions,
            rmf_missions,
            fleet_handle,
            fleet_config,
            cmd_node,
            event_loop,
            lot_dispatcher,
            lane_trackers,
            debug,
        ))

    return FleetAdapterMiR(cmd_node, adapter, fleet_handle, robots_handles, update_frequency, event_loop)


###############################################################################
# MAIN
###############################################################################
def main(argv=sys.argv):

    # INIT RCL ================================================================
    rclpy.init(args=argv)
    rmf_adapter.init_rclcpp()
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser(
        prog="cgh_fleet_adapter_mir",
        description="Configure and spin up fleet adapters for MiR 100 robots "
                    "that interface between the "
                    "MiR REST API, ROS2, and rmf_core!")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Input config.yaml file to process")
    parser.add_argument("-n", "--nav_graph", type=str, required=True,
                    help="Path to the nav_graph for this fleet adapter")
    parser.add_argument("-s", "--server_uri", type=str, required=False, default='',
                    help="Server uri")
    parser.add_argument("-a", "--actions", type=str, required=False, default='',
                    help="Path to the RMF mission actions to be created")
    parser.add_argument("-m", "--mock", action='store_true',
                        help="Init a mock adapter instead "
                             "(does not require a schedule node, "
                             "but can interface with the REST API)")
    parser.add_argument("-d", "--dry-run", action='store_true',
                        help="Run as dry run. For testing only. "
                             "Sets mock to True and disables all REST calls.")
    args = parser.parse_args(args_without_ros[1:])
    print(f"Starting mir fleet adapter...")

    config_path = args.config_file
    nav_graph_path = args.nav_graph
    actions_path = args.actions

    fleet_config = rmf_easy.FleetConfiguration.from_config_files(
        config_path, nav_graph_path
    )
    assert fleet_config, f'Failed to parse config file [{config_path}]'

    with open(config_path, 'r') as f:
        config_yaml = yaml.safe_load(f)

    if actions_path == '':
        rmf_missions = None
    else:
        with open(actions_path, 'r') as g:
            rmf_missions = json.load(g)

    dry_run = args.dry_run  # For testing
    server_uri = None
    if args.server_uri:
        server_uri = args.server_uri

    if dry_run:
        print('Dry run finished')
        # We don't have a mock adapter for the Easy API, so for now we should
        # just exit as long as the config was parsed without an error.
        # TODO(@mxgrey): Think of a meaningful way to do "dry runs" with the
        # Easy API.
        exit()

    sanitise_dict(config_yaml, inplace=True, recursive=True)

    print("\n== MiR Adapter Configuration ==")
    pprint(config_yaml)
    print()

    # Create a node to use inside of the Python code for logging
    cmd_node = rclpy.node.Node(config_yaml['node_names']['robot_command_handle'])

    # Create the fleet, including the robots that are in the config file
    fleet = create_fleet(fleet_config, config_yaml, cmd_node, rmf_missions, server_uri)

    # GO!
    fleet.start()


if __name__ == "__main__":
    main(sys.argv)
