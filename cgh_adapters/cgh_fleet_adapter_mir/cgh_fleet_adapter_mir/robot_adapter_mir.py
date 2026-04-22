import math
import numpy as np
from icecream import ic
import enum
import copy
import time
from typing import Any
from dataclasses import dataclass
import json
import datetime
from rmf_adapter.robot_update_handle import Tier
import rmf_adapter.easy_full_control as rmf_easy
from rmf_fleet_msgs.msg import DeliveryAlert
from rmf_fleet_msgs.msg import DeliveryAlertCategory
from rmf_fleet_msgs.msg import DeliveryAlertTier
from rmf_fleet_msgs.msg import DeliveryAlertAction
from rmf_fleet_msgs.msg import ClosedLanes
import rclpy
import rclpy.node as Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSReliabilityPolicy as Reliability
from .mir_api import MirAPI, MirStatus, MiRStateCode
from threading import Lock


class PickupState(enum.IntEnum):
    PICKUP_ALLOCATED = 0
    MOVE_REQUESTED = 1
    AT_PICKUP = 2
    DOCK_REQUESTED = 3
    DOCK_COMPLETED = 4
    PICKUP_REQUESTED = 5
    PICKUP_SUCCESS = 6
    WARNING_ALERT_PUBLISHED = 7
    TASK_CANCELLED = 8


@dataclass
class Pickup:
    state: PickupState
    type: str # indicates 1:1 or sequential or area pickup
    pickup_zone: str # name of the pickup area
    pickup_points: list[str] # contains a single or list of pickup points
    cart_id: str
    detected_id: None
    execution: Any
    mission_start_time: float
    mission_queue_id: str
    latching: bool
    alert: DeliveryAlert | None


@dataclass
class Dropoff:
    execution: Any
    mission_queue_id: str


class LotDispatcher:
    def __init__(self, dispatch_zones, refresh_interval):
        self.dispatch_zones = dispatch_zones
        self.refresh_interval = refresh_interval # hours
        self.last_dispatched_lot_index = {}
        self.pending_refresh = {}

    def get_dispatch_zones(self):
        return self.dispatch_zones

    def get_next_lot(self, zone):
        if zone not in self.dispatch_zones:
            return None
        if zone not in self.last_dispatched_lot_index:
            next_lot = self.dispatch_zones[zone][0]
            self.last_dispatched_lot_index[zone] = 0
            return next_lot
        new_index = 0
        zone_lots = self.dispatch_zones[zone]
        last_lot_idx = self.last_dispatched_lot_index[zone]
        if last_lot_idx < len(zone_lots) - 1:
            new_index = last_lot_idx + 1
        self.last_dispatched_lot_index[zone] = new_index
        return self.dispatch_zones[zone][new_index]

    def refresh(self):
        pass


class LanePolice:
    def __init__(self,
                 target_wp,
                 target_wp_pos,
                 target_lane,
                 threshold,
                 limit,
                 publisher,
                 fleet_handle,
                 rmf_graph,
                 closed_lanes):
        self.target_wp = target_wp
        self.target_wp_pos = target_wp_pos
        self.target_lane = target_lane
        self.threshold = threshold
        self.robots_nearby = set()
        self.closed_lanes_pub = publisher
        self.limit = limit
        self.fleet_handle = fleet_handle
        self.fleet_name = fleet_handle.more().fleet_name
        self.graph = rmf_graph
        self.closed_lanes = closed_lanes

    def am_i_near(self, robot_name, pos):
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
        self.fleet_handle.more().close_lanes([self.target_lane])
        self.closed_lanes.add(self.target_lane)
        state_msg = ClosedLanes()
        state_msg.fleet_name = self.fleet_name
        state_msg.closed_lanes = list(self.closed_lanes)
        self.closed_lanes_pub.publish(state_msg)

    def open_lane(self):
        self.fleet_handle.more().open_lanes([self.target_lane])
        if self.target_lane in self.closed_lanes:
            self.closed_lanes.remove(self.target_lane)
        state_msg = ClosedLanes()
        state_msg.fleet_name = self.fleet_name
        state_msg.closed_lanes = list(self.closed_lanes)
        self.closed_lanes_pub.publish(state_msg)

    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)


# Parallel processing solution derived from
# https://stackoverflow.com/a/59385935
def parallel(f):
    def run_in_parallel(*args, **kwargs):

        return args[0].event_loop.run_in_executor(
            None, f, *args, **kwargs
        )

    return run_in_parallel


class MissionHandle:
    def __init__(self,
                 execution,
                 docking=False,
                 localize=False,
                 charger=None,
                 lift_entry_exit=None,
                 mission_start_time=None,
                 do_not_cancel=False):
        self.execution = execution
        self.docking = docking
        self.localize = localize
        self.charger = charger
        self.lift_entry_exit = lift_entry_exit
        self.mission_start_time = mission_start_time
        self.done = False
        # mission_queue_id gets set asynchronously
        self.mission_queue_id = None
        self.do_not_cancel = do_not_cancel
        self.mutex = Lock()
        # Block before beginning the request to guarantee that a call to stop()
        # cannot possibly lock it first
        self.mutex.acquire(blocking=True)

    def set_mission_queue_id(self, mission_queue_id):
        self.mission_queue_id = mission_queue_id
        self.mutex.release()

    @property
    def activity(self):
        # Move the execution reference into a separate variable just in case
        # another thread modifies self.execution while we're still using it.
        execution = self.execution
        if execution is not None and not self.done:
            return execution.identifier
        return None

class RobotAdapterMiR:
    def __init__(
        self,
        name: str,
        rmf_config: rmf_easy.RobotConfiguration,
        mir_config: dict,
        pickup_config: dict,
        conversions: dict,
        rmf_missions: dict,
        fleet_handle,
        fleet_config,
        node: Node,
        event_loop,
        lot_dispatcher,
        lane_trackers,
        debug=False
    ):
        self.name = name
        self.node = node
        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=10,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL)
        self.alert_publisher = self.node.create_publisher(
            DeliveryAlert,
            '/delivery_alert_request',
            transient_qos)
        self.alert_id_action_dict = {}
        self.alert_sub = self.node.create_subscription(
                DeliveryAlert,
                '/delivery_alert_response',
                self.receive_web_delivery_alert_response,
                transient_qos)
        self.mission: MissionHandle | None = None
        self.event_loop = event_loop
        self.debug = debug

        self.disconnect = False
        self.disconnect_mutex = Lock()
        self.replan_after_disconnect = False

        prefix = mir_config['base_url']
        headers = {
            'Content-Type': mir_config['user'],
            'Authorization': mir_config['password'],
        }
        self.api: MirAPI = MirAPI(name,
                                  prefix,
                                  headers,
                                  conversions,
                                  rmf_missions)

        status = self.api.status_get()
        while self.api.status_get() is None:
            status = self.api.status_get()
            time.sleep(0.1)
        self.last_known_status: MirStatus = status
        self.current_map = status.state.map
        self.fleet_config = fleet_config
        self.lane_trackers = lane_trackers
        self.last_task_replan = self.node.get_clock().now()

        self.api.update_known_positions()
        self.api.positions_delete()

        # This must be done after the API is made
        self.lift_positions: dict = conversions.get('lift_positions', {})
        for lift, levels in self.lift_positions.items():
            for level, position in levels.items():
                position_name = position.get('name')
                assert position_name is not None, (
                    f'Missing "name" field for level [{level}] in lift '
                    f'[{lift}] for lift_positions in configuration file'
                )
                known = self.api.known_positions.get(position_name)
                assert known is not None, (
                    f'MiR is missing the position [{position_name}] needed as '
                    f'a lift position on level [{level}] for lift [{lift}]'
                )

        # Delivery related params
        self.lot_dispatcher = lot_dispatcher
        self.zone_waypoints = pickup_config['zones']
        self.cart_assignment = pickup_config['cart_assignment']
        self.mock_cart_scan = pickup_config.get('mock_cart_scan', False)
        self.latch_timeout = pickup_config.get('latch_timeout', 20)  # seconds
        self.search_timeout = pickup_config.get('search_timeout', 60)  # seconds
        self.wait_timeout = pickup_config.get('wait_timeout', 300)  # seconds
        self.retries = pickup_config.get('retries', 10)
        self.skip_action = False

        self.pickup = None
        self.dropoff = None
        # We should only have one issue ticket at a time to manage unsuccessful
        # missions
        self.nav_issue_ticket = None
        self.requested_replan = False
        self.replan_counts = 0
        self.replan_limit = pickup_config.get('replan', 1)

        self.fleet_handle = fleet_handle
        self.update_handle = fleet_handle.add_robot(
            self.name,
            status.state,
            rmf_config,
            self._make_callbacks(),
        )

    @property
    def activity(self):
        # Move the mission reference into a separate variable just in case
        # another thread modifies self.mission while we're still using it.
        mission = self.mission
        if mission is not None:
            return self.mission.activity
        return None

    async def update_loop(self, period):
        while rclpy.ok():
            now = self.node.get_clock().now()
            next_wakeup = now + Duration(nanoseconds = period * 1e9)
            await self.request_update()
            while self.node.get_clock().now() < next_wakeup:
                time.sleep(0.01)

    @parallel
    def request_update(self):
        with self.disconnect_mutex:
            # Retrieve the latest MiR status from robot
            status = self.api.status_get()
            more = self.update_handle.more()
            if status is None:
                self.disconnect = True
                self.node.get_logger().warn(\
                    f'Unable to retrieve status from robot [{self.name}]!')
                if more is not None:
                    more.override_status("offline")
                return
            if self.disconnect:
                self.node.get_logger().info(
                    f'Robot [{self.name}] connectivity resumed, received status'
                    f' from robot successfully.')
                if more is not None:
                    more.override_status(None)
                self.disconnect = False
            if more is not None:
                more.unstable_debug_positions(self.debug)

            # Update the stored mission status from MiR
            mission = self.mission
            if mission is not None:
                self.update_mission_status(status, mission)

            # Update RMF with the latest RobotState unless robot is in the
            # middle of a localize mission
            if (mission is None or
                    (mission.localize and mission.done) or
                    not mission.localize):
                self.update_handle.update(status.state, self.activity)
                self.last_known_status = status
                # Check if robot is within specified area
                if len(self.lane_trackers) > 0:
                    for tracker in self.lane_trackers:
                        tracker.am_i_near(self.name, status.state.position)
            else:
                self.node.get_logger().info(
                    f'[{self.name}] Mission is None / Robot is localizing, '
                    f'ignore status update')

            # Update RMF to mark the ActionExecution as finished
            if mission is not None and mission.done:
                self.update_rmf_finished(mission)

            # Check if we need to replan after a disconnect, making sure that
            # we have completed any ongoing mission and have updated the EFC
            # handle with our latest robot status
            if self.replan_after_disconnect and (
                    mission is None or (mission and mission.done)
                    ):
                if more is not None:
                    more.replan()
                    self.replan_after_disconnect = False

            # Delivery related checks
            if self.pickup is not None:
                if self.check_pickup(self.pickup):
                    self.pickup = None
            if self.dropoff is not None:
                if self.check_dropoff(self.dropoff):
                    self.dropoff = None

            # Clear error on updates
            if (status is not None and 'errors' in status.response and
                    len(status.response['errors']) > 0):
                self.api.clear_error()
            if (status is not None and
                    (status.response['state_id'] == MiRStateCode.PAUSE or
                     status.response['state_id'] == MiRStateCode.ERROR)):
                self.api.status_put(MiRStateCode.READY)

    def receive_web_delivery_alert_response(self, msg: DeliveryAlert):
        self.alert_id_action_dict[msg.id] = msg.action.value

    def get_user_action(self, alert_id):
        return self.alert_id_action_dict.get(alert_id)

    def is_charging(self, status: MirStatus):
        if (status.response.get('mission_text') ==
                "Charging... Waiting for new mission..."):
            return True
        return False

    def update_rmf_finished(self, mission: MissionHandle):
        if not mission.execution:
            return
        mission.execution.finished()
        self.node.get_logger().info(
            f'[{self.name}] ActionExecution finished() is called.')
        mission.execution = None

    def update_mission_status(self, status: MirStatus, mission: MissionHandle):
        if mission is None or mission.mission_queue_id is None:
            # Either we don't have a mission or we don't know the
            # mission_queue_id yet so just continue as normal for now
            self.node.get_logger().info(
                f'[{self.name}] Mission or mission queue id is None, '
                f'returning...')
            return

        if mission.execution is None:
            # This mission is already finished, so we return early
            if not mission.charger and not mission.done:
                self.node.get_logger().info(
                    f'[{self.name}] Mission execution is None, returning...')
            return

        mission_status = self.api.mission_queue_id_get(mission.mission_queue_id)
        executing_mission = status.response.get('mission_queue_id')
        if executing_mission == mission.mission_queue_id:
            # The current mission is still being executed, so we don't
            # need to change anything
            if mission.charger is not None and self.is_charging(status):
                self.node.get_logger().info(
                    f'Robot [{self.name}] has begun charging...')
                mission.docking = False
                mission.done = True
                more = self.update_handle.more()
                if more is not None:
                    more.override_status('charging')
            return

        # The mission is not being executed according to the status, so either
        # the mission has finished or it has not started yet. We need a second
        # API call to figure out which it is.
        if mission_status is None or mission_status.get('state') is None:
            # It shouldn't come to here, but we'll prevent any potential crashes
            # with a check here
            self.node.get_logger().info(
                f'[{self.name}] Mission status retrieved is None, returning...')
            return
        if mission_status['state'] == 'Done':
            # The mission has finished so let's trigger execution.finished() and
            # then clear it out
            self.node.get_logger().info(
                f'MiR [{self.name}] has completed mission '
                f'{mission.mission_queue_id}!')
            mission.docking = False
            mission.done = True
            # If a replan warning alert was published, publish a resolved alert
            if self.replan_counts >= self.replan_limit:
                self.publish_ros_alert(
                    task_id=self.update_handle.more().current_task_id(),
                    category=DeliveryAlertCategory.OBSTRUCTED,
                    tier=DeliveryAlertTier.WARNING,
                    action=DeliveryAlertAction.RESUME)
            # If the mission previously issued a ticket, we resolve that ticket
            if self.nav_issue_ticket is not None:
                msg = {}
                self.nav_issue_ticket.resolve(msg)
                self.nav_issue_ticket = None
                self.node.get_logger().info(
                    f'[{self.name}] Issue ticket is resolved!')
                self.replan_counts = 0
            # If robot requested for a replan from a previous navigation, we
            # trigger the replan here
            if self.requested_replan:
                self.node.get_logger().info(
                    f'[{self.name}] triggering requested replan from fleet '
                    f'adapter.'
                )
                self.update_handle.more().replan()
                self.requested_replan = False
        elif mission_status['state'] == 'Aborted':
            # If we have replanned for the X-th time, we continue trying but
            # also publish a warning alert to the web to request for manual
            # intervention
            if self.replan_counts >= self.replan_limit:
                self.publish_ros_alert(
                    task_id=self.update_handle.more().current_task_id(),
                    category=DeliveryAlertCategory.OBSTRUCTED,
                    tier=DeliveryAlertTier.WARNING)

            # The robot is unable to perform the mission for some reason, so we
            # raise an issue and re-attempt the mission.
            tier = Tier.Error
            category = mission_status['state']
            detail = {
                'mission_queue_id': mission.mission_queue_id,
                'message': 'Mission has been aborted.'
            }
            # Save the issue ticket somewhere so that we can resolve it later
            self.nav_issue_ticket = self.update_handle.more().create_issue(
                tier, category, detail)
            self.node.get_logger().info(
                f'Created [{category}] issue ticket for mission queue ID '
                f'[{mission.mission_queue_id}] for robot [{self.name}]')

            # After issuing a ticket, let's request a replan
            mission.done = True
            self.update_handle.more().replan()
            # We keep track of the number of times we are replanning for the
            # same mission
            self.replan_counts += 1
            self.node.get_logger().info(
                f'[{self.name}] Replan count: {self.replan_counts}')
            return

        # Additional check: if a rmf_move mission started a suspiciously long
        # time ago log it here
        if (not self.is_charging(status) and
                mission.mission_start_time is not None):
            now = self.node.get_clock().now().nanoseconds / 1e9
            # Every minute that passed, we'll log here the mission start and end
            # times from the mission status
            seconds_passed = now - mission.mission_start_time
            if seconds_passed > 0 and round(seconds_passed)%60 == 0:
                min_passed = round(seconds_passed/60)
                start_time = mission_status.get('started', 'n/a')
                end_time = mission_status.get('finished', 'n/a')
                state = mission_status['state']
                self.node.get_logger().info(
                    f'[{self.name}] Mission [{mission.mission_queue_id}] '
                    f'ongoing for {min_passed} minutes. Started at {start_time}'
                    f', finished at {end_time}, state is {state}')

        # Ensure that robot is charging
        if (mission.done and mission.charger is not None and
                not self.is_charging(status)):
            self.node.get_logger().info(
                f'[{self.name}] charging mission is marked as Done, but robot '
                f'has not started charging! Triggering replan to send it back '
                f'to the charger.')
            # Charging mission is marked as done but robot is not charging.
            # Let's send the robot to the charger again.
            mission.done = False
            self.update_handle.more().replan()
            self.replan_counts += 1
            self.node.get_logger().info(
                f'[{self.name}] Replan count: {self.replan_counts}')

    def _make_callbacks(self):
        callbacks = rmf_easy.RobotCallbacks(
            lambda destination, execution: self.navigate(
                destination, execution
            ),
            lambda activity: self.stop(activity),
            lambda category, description, execution: self.perform_action(
                category, description, execution
            )
        )

        callbacks.localize = lambda estimate, execution: self.localize(
            estimate, execution
        )

        return callbacks

    def navigate(self, destination, execution):
        # If robot is disconnected and we are unable to retrieve any robot
        # status, we'll ignore all commands from RMF until robot is re-connected
        with self.disconnect_mutex:
            self.node.get_logger().info(
                f'[{self.name}] obtained disconnect mutex in navigate()'
            )
            if self.disconnect:
                self.node.get_logger().info(
                    f'Robot [{self.name}] received new navigation command while'
                    f' disconnected, ignoring command and requesting replan '
                    f'after robot is re-connected.'
                )
                self.replan_after_disconnect = True
                return
        self.node.get_logger().info(
            f'[{self.name}] released disconnect mutex in navigate()'
        )

        self.node.get_logger().info(
            f'New navigation command received for [{self.name}]')
        # If this is a cancellation behavior command, we check if we're meant to
        # ignore it.
        if self.skip_action:
            self.node.get_logger().info(
                f'[{self.name}] Ignoring navigation command, ignore action flag'
                f'is raised after checking latch.')
            execution.finished()
            return

        # If the nav command coming in is to bring the robot to a charger, but
        # the robot is already charging at the same charger, we ignore this nav
        # command
        status = self.last_known_status
        if status and self.mission:
            ignore_charging_cmd = False
            mission = self.mission
            # If the robot's previous mission was a charging mission to the same
            # charger
            if (mission.charger is not None and
                    destination.name == mission.charger and
                    self.is_charging(status)):
                ignore_charging_cmd = True

            if ignore_charging_cmd:
                self.node.get_logger().info(
                    f'[{self.name}] Received navigation command to dock to '
                    f'charger {destination.name} when robot is already charging'
                    f' at the same charger, ignoring command and marking it as '
                    f'finished.')
                execution.finished()
                return
        # If the nav command coming in is to enter the lift, but the robot is
        # currently in the middle of a lift entry/exit, we ignore this nav
        # command and trigger a replan later.
        prev_mission = self.mission
        if (prev_mission and prev_mission.lift_entry_exit and
                not prev_mission.done):
            self.node.get_logger().info(
                f'[{self.name}] received new navigation command while '
                f'entering/exiting the lift, ignoring command and triggering '
                f'replan after the robot has completed lift entry/exit.'
            )
            self.requested_replan = True
            return

        # If there was a charging status here, we remove it
        more = self.update_handle.more()
        if more is not None:
            more.override_status(None)

        lift_entry_exit = False
        # Raise flag if robot is entering/exiting the lift in this command
        if destination.inside_lift is None and self.robot_in_lift():
            self.node.get_logger().info(
                f'[{self.name}] received navigation to exit lift.'
            )
            lift_entry_exit = True
        elif destination.inside_lift is not None and not self.robot_in_lift():
            self.node.get_logger().info(
                f'[{self.name}] received navigation to enter lift.'
            )
            lift_entry_exit = True

        # If this is a docking task, send the appropriate docking mission
        if destination.dock is not None:
            # If the robot already has a mission, cancel it
            self.node.get_logger().info(
                f'[{self.name}] Calling stop for new docking command.')
            self.request_stop(self.mission)
            dock_json = json.loads(destination.dock)
            dock_mission_name = dock_json.get('mission_name')
            if dock_mission_name == self.api.dock_and_charge_mission:
                self.mission = MissionHandle(execution,
                                             charger=destination.name)
                # Clear the mission queue before requesting dock and charge
                self.node.get_logger().info(
                    f'Clearing mission queue for [{self.name}] before '
                    f'submitting a dock_and_charge mission.')
                self.api.mission_queue_delete()
            else:
                if dock_json.get('dock_name') == 'enter_lift':
                    self.node.get_logger().info(
                        f'[{self.name}] received navigation command to enter '
                        f'the lift via docking mission.')
                    lift_entry_exit = True
                self.mission = MissionHandle(execution,
                                             lift_entry_exit=lift_entry_exit,
                                             do_not_cancel=lift_entry_exit)
            mission_name = dock_json.get('mission_name')
            self.node.get_logger().info(
                f'Requesting [{mission_name}] mission for [{self.name}].')
            self.request_dock(dock_json, self.mission)
            return
        # TODO(XY): remove this hack and make sure dock missions are passed
        #           properly to the nav command
        elif destination.name and 'Charger' in destination.name:
            self.mission = MissionHandle(execution, charger=destination.name)
            dock_json = {'description': {'end_waypoint': destination.name},
                         'mission_name': self.api.dock_and_charge_mission}
            self.node.get_logger().info(
                f'Requesting dock_to_charge mission for [{self.name}] '
                f'because there is [Charger] in the destination name.')
            # Clear the mission queue before requesting dock and charge
            self.node.get_logger().info(
                f'Clearing mission queue for [{self.name}] before submitting a '
                f'dock_and_charge mission.')
            self.api.mission_queue_delete()
            self.request_dock(dock_json, self.mission)
            return

        if destination.inside_lift is not None:
            self.node.get_logger().info(
                f'[{self.name}] Destination is found to be inside lift '
                f'[{destination.inside_lift.name}]!')
            positions_for_lift = self.lift_positions.get(
                destination.inside_lift.name)
            if positions_for_lift is not None:
                position_info = positions_for_lift.get(destination.map)
                if position_info is not None:
                    # Check which direction robot is facing and pick the MiR
                    # elevator that matches
                    position_name = self.get_localize_position(
                        self.last_known_status.state,
                        destination.map,
                        position_info
                    )
                    if not position_name:
                        self.node.get_logger().info(
                            f'[{self.name}] No suitable lift position found! '
                            f'Sending robot to the default lift position.'
                        )
                        position_name = position_info['name']
                    mir_pos = self.api.known_positions.get(position_name)
                    if mir_pos is not None:
                        self.node.get_logger().info(
                            f'[{self.name}] Lift position [{position_name}]'
                            f' found in stored MiR positions')
                        if self.robot_in_lift() and prev_mission and \
                                prev_mission.done:
                            # We are already close enough to the point, so we
                            # will just have the robot stop and tell RMF to go
                            # ahead if there are no ongoing missions.
                            self.node.get_logger().info(
                                f'[{self.name}] Calling stop in the lift.'
                            )
                            self.request_stop(self.mission)
                            self.node.get_logger().info(
                                f'[{self.name}] is close enough to lift centre,'
                                f' skipping RMF navigation command to '
                                f'{position_name}.'
                            )
                            self.mission = None
                            execution.finished()
                            return
                        # We are inside the lift but not close enough to the
                        # desired center point, so we will ask the robot to
                        # simply move there
                        self.node.get_logger().info(
                            f'Robot [{self.name}] is inside lift but not close '
                            f'enough to lift centre or previous mission not '
                            f'done, requesting to go to {position_name}'
                        )
                        self.mission = MissionHandle(execution)
                        self.request_go_to_known_position(position_name,
                                                          self.mission)
                        return
                    else:
                        self.node.get_logger().info(
                            f'[{self.name}] Lift position [{position_name}] not'
                            f'found in stored MiR positions!')
                else:
                    self.node.get_logger().info(
                        f'[{self.name}] Lift position info for '
                        f'{destination.map} not found!')
            else:
                self.node.get_logger().info(
                    f'[{self.name}] Lift positions not found in config file!')

        # If the robot already has a mission, cancel it
        self.node.get_logger().info(
            f'[{self.name}] Calling stop for new navigation command.')
        self.request_stop(self.mission)
        # If this is a move to task, send rmf_move mission
        now = self.node.get_clock().now().nanoseconds / 1e9
        self.mission = MissionHandle(execution,
                                     mission_start_time=now,
                                     lift_entry_exit=lift_entry_exit,
                                     do_not_cancel=lift_entry_exit)
        self.request_navigate(destination, self.mission)

    @parallel
    def request_navigate(
        self,
        destination,
        mission_handle: MissionHandle
    ):
        # Used for exiting while loop early in the event that for whatever
        # reason the robot starts performing a different mission, while the
        # original navigation mission is ongoing
        navigation_mission_identifier = mission_handle.execution.identifier
        mission_queue_id = None
        count = 0
        while count < self.retries and not mission_queue_id:
            if (navigation_mission_identifier !=
                    mission_handle.execution.identifier):
                self.node.get_logger().info(
                    f'[{self.name}] MissionHandle has changed to '
                    f'{mission_handle.execution.identifier}, interrupting '
                    f'navigation mission {navigation_mission_identifier}. '
                    f'Stopping original navigation mission loop.')
                break

            try:
                if destination.name:
                    self.node.get_logger().info(
                        f'[{self.name}] is going to MiR position '
                        f'{destination.name}')
                    mission_queue_id = self.api.go_to_known_position(
                        destination.name)
                if mission_queue_id is None:
                    self.node.get_logger().info(
                        f'[{self.name}] is going to MiR coordinates '
                        f'[{destination.position}]')
                    mission_queue_id = self.api.navigate(destination.position)
                else:
                    self.node.get_logger().info(
                        f'[{self.name}] Move mission cannot be queued '
                        f'(no mission queue id provided), retrying...')
            except Exception as err:
                self.node.get_logger().info(
                    f'[{self.name}] Failed to request robot to move to '
                    f'destination: {err}. Retrying... ({count})'
                )
            count += 1
            time.sleep(1)

        if (mission_queue_id is None and
                navigation_mission_identifier !=
                mission_handle.execution.identifier):
            self.node.get_logger().info(
                f'[{self.name}] Failed to request robot to move to destination.'
                f' Navigation step {navigation_mission_identifier} interrupted '
                f'by new mission {mission_handle.execution.identifier}.'
            )
            return

        if mission_queue_id is None:
            self.node.get_logger().info(
                f'[{self.name}] Failed to request robot to move to destination.'
                f' Maximum request navigate retries exceeded!')
            mission_handle.execution.finished()
            return

        mission_handle.set_mission_queue_id(mission_queue_id)

    @parallel
    def request_go_to_known_position(
        self,
        position_name: str,
        mission_handle: MissionHandle
    ):
        # Used for exiting while loop early in the event that for whatever
        # reason the robot starts performing a different mission, while the
        # original navigation mission is ongoing
        navigation_mission_identifier = mission_handle.execution.identifier
        mission_queue_id = None
        count = 0
        while count < self.retries and not mission_queue_id:
            if (navigation_mission_identifier !=
                    mission_handle.execution.identifier):
                self.node.get_logger().info(
                    f'[{self.name}] MissionHandle has changed to '
                    f'{mission_handle.execution.identifier}, interrupting '
                    f'navigation mission {navigation_mission_identifier}.'
                    f' Stopping original navigation mission loop.')
                break

            try:
                mission_queue_id = self.api.go_to_known_position(position_name)
                if mission_queue_id is None:
                    self.node.get_logger().info(
                        f'[{self.name}] Move to known positions mission cannot '
                        f'be queued (no mission queue id provided), retrying...'
                    )
            except Exception as err:
                self.node.get_logger().info(
                    f'[{self.name}] Failed to request robot to move to known'
                    f'position: {err}. Retrying... ({count})'
                )
            count += 1
            time.sleep(1)

        if (mission_queue_id is None and
                navigation_mission_identifier !=
                mission_handle.execution.identifier):
            self.node.get_logger().info(
                f'[{self.name}] Failed to request robot to move to known '
                f'position. Navigation step {navigation_mission_identifier} '
                f'interrupted by new mission '
                f'{mission_handle.execution.identifier}.'
            )
            return

        if mission_queue_id is None:
            self.node.get_logger().info(
                f'[{self.name}] Failed to request robot to move to known '
                f'position. Maximum request navigate retries exceeded!')
            mission_handle.execution.finished()
            return

        mission_handle.set_mission_queue_id(mission_queue_id)


    @parallel
    def request_dock(
        self,
        docking_points,
        mission_handle: MissionHandle
    ):
        if not ('description' in docking_points):
            return
        # Used for exiting while loop early in the event that for whatever
        # reason the robot starts performing a different mission, while the
        # original navigation mission is ongoing
        docking_mission_identifier = mission_handle.execution.identifier
        mission_queue_id = None
        count = 0
        while count < self.retries and not mission_queue_id:
            if (docking_mission_identifier !=
                    mission_handle.execution.identifier):
                self.node.get_logger().info(
                    f'[{self.name}] MissionHandle has changed to '
                    f'{mission_handle.execution.identifier}, interrupting '
                    f'navigation mission {docking_mission_identifier}. '
                    f'Stopping original docking mission loop.')
                break

            try:
                self.node.get_logger().info(
                    f'Requested dock mission for [{self.name}]: '
                    f'{docking_points}')
                end_waypoint = docking_points['description']['end_waypoint']
                if 'start_waypoint' in docking_points['description']:
                    start_waypoint = \
                        docking_points['description']['start_waypoint']
                else:
                    start_waypoint = None
                mission_name = docking_points['mission_name']

                mission_queue_id = self.api.dock(mission_name,
                                                start_waypoint,
                                                end_waypoint)
                if mission_queue_id is None:
                    self.node.get_logger().info(
                        f'[{self.name}] Dock mission cannot be queued '
                        f'(no mission queue id provided), retrying...')
            except Exception as err:
                self.node.get_logger().info(
                    f'[{self.name}] Failed to request robot to dock to '
                    f'destination: {err}. Retrying... ({count})'
                )
            count += 1
            time.sleep(1)

        if (mission_queue_id is None and
                docking_mission_identifier !=
                mission_handle.execution.identifier):
            self.node.get_logger().info(
                f'[{self.name}] Failed to request robot to dock to destination.'
                f' Docking step {docking_mission_identifier} interrupted '
                f'by new mission {mission_handle.execution.identifier}.'
            )
            return

        if mission_queue_id is None:
            self.node.get_logger().info(
                f'[{self.name}] Failed to request robot to dock to destination.'
                f' Maximum request navigate retries exceeded!')
            mission_handle.execution.finished()
            return

        mission_handle.set_mission_queue_id(mission_queue_id)

    def stop(self, activity):
        # If robot is disconnected and we are unable to retrieve any robot
        # status, we'll ignore all commands from RMF until robot is re-connected
        with self.disconnect_mutex:
            self.node.get_logger().info(
                f'[{self.name}] obtained disconnect mutex in stop()'
            )
            if self.disconnect:
                self.node.get_logger().info(
                    f'Robot [{self.name}] received new stop command while'
                    f' disconnected, ignoring command and requesting replan '
                    f'after robot is re-connected.'
                )
                self.replan_after_disconnect = True
                return
        self.node.get_logger().info(
            f'[{self.name}] released disconnect mutex in stop()'
        )

        mission = self.mission
        if mission is not None:
            if mission.docking:
                self.node.get_logger().info(
                    f'[{self.name}] is performing docking mission, ignoring '
                    f'stop issued by RMF')
                return
            if (mission.execution is not None and
                    activity.is_same(mission.execution.identifier)):
                self.node.get_logger().info(
                    f'[{self.name}] Stop requested from RMF!')
                self.request_stop(mission)

    @parallel
    def request_stop(self, mission: MissionHandle):
        if mission is not None:
            with mission.mutex:
                if (mission.mission_queue_id is not None and
                        not mission.do_not_cancel):
                    self.api.mission_queue_id_delete(mission.mission_queue_id)
                else:
                    self.node.get_logger().info(
                        f'[{self.name}] Ignoring stop request from RMF as robot'
                        f' has no mission queue id or robot is in the middle of'
                        f' a do-not-cancel mission.'
                    )
                    return
        mission = None

    def localize(self, estimate, execution):
        # If robot is not inside the lift when localize mission is requested, do
        # not localize
        current_map = self.last_known_status.state.map
        if not self.robot_in_lift():
            self.node.get_logger().info(
                f'[{self.name}] requested by RMF to localize but robot is not '
                f'inside the lift, ignoring...')
            execution.finished()
            return
        # If robot is on the correct map already, do not localize
        elif estimate.map == current_map:
            self.node.get_logger().info(
                f'[{self.name}] received localize mission to [{estimate.map}] '
                f'when robot is already on [{current_map}], ignoring and '
                f'marking action as finished.'
            )
            execution.finished()
            return

        self.mission = MissionHandle(execution, localize=True,
                                     do_not_cancel=True)
        self.request_localize(estimate, self.mission)

    @parallel
    def request_localize(self, estimate, mission: MissionHandle):
        # Used for exiting while loop early in the event that user interventions
        # caused the robot to perform a different mission while localization is
        # ongoing
        localization_mission_identifier = mission.execution.identifier
        count = 0
        mission_queue_id = None
        fail = False
        self.node.get_logger().info(
            f'[{self.name}] requesting to localize to {estimate.map}')
        while count < self.retries and not mission_queue_id and not fail:
            if localization_mission_identifier != mission.execution.identifier:
                self.node.get_logger().info(
                    f'[{self.name}]: MissionHandle has changed to '
                    f'{mission.execution.identifier}, interrupting localization'
                    f' mission {localization_mission_identifier}. This is '
                    f'likely due to manual intervention, stopping localization '
                    f'loop.'
                )
                break
            # This is a hack; we hardcoded the lift name here as we want to
            # obtain some lift-specific configuration for the robot to decide
            # which MIR position to localize to when switching map
            lift_name = 'cgh-mb-romi-lf001'
            # Find name of goal waypoint
            if not estimate.inside_lift:
                self.node.get_logger().info(
                    f'Debug log: [{self.name}] requested map switch, but '
                    f'destination is not inside lift!!!')
                # fail = True
                # break
            else:
                lift_name = estimate.inside_lift.name
            this_lift = self.lift_positions.get(lift_name)
            if not this_lift:
                self.node.get_logger().info(f'[{self.name}] No lift data found')
                fail = True
                break
            if not this_lift.get(estimate.map):
                self.node.get_logger().info(
                    f'[{self.name}] No lift data found for map [{estimate.map}]'
                )
                fail = True
                break
            level_data = this_lift.get(estimate.map)
            count += 1
            try:
                # Determine which is the correct position to localize to based
                # on orientation
                localize_wp_name = self.get_localize_position(
                    self.last_known_status.state, estimate.map, level_data)
                if not localize_wp_name:
                    self.node.get_logger().info(
                        f'[{self.name}] localize name is None, retrying...')
                    count -= 1
                    continue
                mission_queue_id = self.api.localize(estimate.map,
                                                     estimate.position,
                                                     estimate.graph_index,
                                                     localize_wp_name)
                if mission_queue_id is not None:
                    self.node.get_logger().info(
                        f'[{self.name}] Localize mission is successfully '
                        f'queued!')
                    break
                else:
                    self.node.get_logger().info(
                        f'[{self.name}] Localize mission cannot be queued '
                        f'(no mission queue id provided), retrying...')
            except Exception as err:
                self.node.get_logger().info(
                    f'[{self.name}] Failed to localize on map {estimate.map}: '
                    f'{err}. Retrying... ({count})'
                )
            time.sleep(1)

        if (mission_queue_id is None and
                localization_mission_identifier != mission.execution.identifier
                ):
            self.node.get_logger().info(
                f'[{self.name}] Failed to localize on map {estimate.map}. '
                f'Localization step {localization_mission_identifier} '
                f'interupted by new mission {mission.execution.identifier}.'
            )
            return

        if mission_queue_id is None:
            self.node.get_logger().info(
                f'[{self.name}] Failed to localize on map {estimate.map}. '
                f'Maximum localize retries exceeded!'
            )
            mission.execution.finished()
            mission_queue_id = None
            return

        mission.set_mission_queue_id(mission_queue_id)

    def perform_action(self, category, description, execution):
        task_id = self.update_handle.more().current_task_id()

        # If custom delivery pickup
        if category == 'ot_delivery_pickup':
            cart_id = description.get('cart_id')
            pickup_lot = description.get('pickup_lot')
            if cart_id is None or pickup_lot is None:
                # Invalid pick up request, exit
                self.node.get_logger().info(
                    '[{self.name}] Insufficient information provided, unable to'
                    f' perform this action, ignoring...')
                self.cancel_task(
                    None,
                    task_id,
                    'Invalid pickup request: missing cart ID or pickup lot.')
                return
            self.cart_pickup(execution, category, cart_id, pickup_lot)
            return
        # If fleet adapter custom action (dispatch hunting)
        elif (category == 'delivery_sequential_lot_pickup' or
                category == 'delivery_area_pickup'):
            # Store/update the ID number found in description
            cart_id = description.get('cart_id')
            pickup_zone = description.get('pickup_zone')
            if cart_id is None or pickup_zone is None:
                # Invalid pick up request, exit
                self.node.get_logger().info(
                    '[{self.name}] Insufficient information provided, unable to'
                    f' perform this action, ignoring...')
                self.cancel_task(
                    None,
                    task_id,
                    'Invalid pickup request: missing cart ID or pickup zone.')
                return
            if pickup_zone not in self.zone_waypoints:
                # Invalid pick up zone, exit
                self.node.get_logger().info(
                    f'[{self.name}] Requested pick up zone is not configured '
                    f'for this fleet, ignoring...')
                self.cancel_task(
                    None,
                    task_id,
                    f'Invalid pickup request: pickup zone not configured ' + \
                    f'for this fleet.')
                return
            self.cart_pickup(execution, category, cart_id, pickup_zone)
            return
        elif category == 'delivery_dropoff':
            if self.skip_action:
                self.node.get_logger().info(
                    f'[{self.name}] Ignoring dropoff mission as ignore action '
                    f'flag is raised.')
                execution.finished()
                return
            if self.dropoff is not None:
                self.node.get_logger().info(
                    f'[{self.name}] is busy with a dropoff mission')
                execution.finished()
                return
            self.node.get_logger().info(
                f'[{self.name}] Received dropoff request!')
            # Set Dropoff object
            self.dropoff = Dropoff(
                execution=execution,
                mission_queue_id=None
            )
            return
        elif category == 'dropoff_if_carrying_payload':
            if self.api.is_latch_open():
                # The robot is latched onto a cart. We will continue with the
                # cancellation behaviour and bring it to an emergency lot.
                self.node.get_logger().info(
                    f'[{self.name}] Detected latch open, sending robot to the '
                    f'nearest emergency lot to dropoff current cart.')
            else:
                if self.api.scan_cart():
                    # The robot's latch is not opened, but it is under a cart.
                    # We will get out from under the cart.
                    self.api.exit_lot()
                # We can let the robot go back to its charger and ignore all
                # subsequent cancellation activities.
                self.skip_action = True
                self.node.get_logger().info(
                    f'[{self.name}] latch is not open, ignoring subsequent '
                    f'cancellation activities.')
            execution.finished()
            return
        raise NotImplementedError


    def cart_pickup(self, execution, pickup_type, cart_id, pickup_place):
        if self.pickup is not None:
            # If there is an existing pickup, we'll replace it
            if (self.pickup.execution is not None and
                    self.pickup.execution.okay()):
                self.pickup.execution.finished()
            self.pickup = None

        # Check if robot's latch is open
        if self.api.is_latch_open():
            # Latch is open, unable to perform pickup
            self.node.get_logger().info(
                f'[{self.name}] latch is open, unable to perform pickup, '
                f'publishing alert to web.')
            task_id = self.update_handle.more().current_task_id()
            self.cancel_task(
                None,
                task_id,
                f'Robot [{self.name}] latch is open, unable to perform pickup.')
            # Publish alert to web
            self.publish_ros_alert(
                task_id=task_id,
                category=DeliveryAlertCategory.CANCELLED,
                tier=DeliveryAlertTier.ERROR,
                msg=f'Requested robot [{self.name}] to pick up cart but ' + \
                    f'robot\'s latch is currently open. Cancelling task, ' + \
                    f'please resubmit again after checking that latch is ' + \
                    f'closed.')
            return

        self.node.get_logger().info(
            f'[{self.name}] New pickup requested for cart [{cart_id}]')

        # If A to B delivery
        if pickup_type == 'ot_delivery_pickup':
            self.pickup = Pickup(
                state=PickupState.AT_PICKUP,
                type=pickup_type,
                pickup_zone=None,
                pickup_points=[pickup_place],
                cart_id=cart_id,
                detected_id=None,
                execution=execution,
                mission_start_time=None,
                mission_queue_id=None,
                latching=False,
                alert=None)
        else:
            pickup_points = []
            zone_lots = self.zone_waypoints[pickup_place]
            # For sequential hunting, we only have one pickup point, which is
            # the next lot from the last dispatched lot
            if pickup_type == 'delivery_sequential_lot_pickup':
                pickup_pt = self.lot_dispatcher.get_next_lot(pickup_place)
                pickup_points.append(pickup_pt)
            # For area hunting, we follow the standard list of pickup points
            elif pickup_type == 'delivery_area_pickup':
                pickup_points = copy.deepcopy(zone_lots)

            self.pickup = Pickup(
                state=PickupState.PICKUP_ALLOCATED,
                type=pickup_type,
                pickup_zone=pickup_place,
                pickup_points=pickup_points,
                cart_id=cart_id,
                detected_id=None,
                execution=execution,
                mission_start_time=None,
                mission_queue_id=None,
                latching=False,
                alert=None)
        return

    def check_pickup(self, pickup: Pickup):
        # If this is a PerformAction pickup, check that the action is underway
        # and valid
        if pickup.execution is not None and not pickup.execution.okay():
            self.node.get_logger().info(
                f'[{self.name}] [{pickup.type}] action is killed/canceled')
            pickup.state = PickupState.TASK_CANCELLED

        task_id = self.update_handle.more().current_task_id()

        # Start state machine check
        self.node.get_logger().debug(
            f'[{self.name}] PickupState: {pickup.state.name}')
        match pickup.state:
            case PickupState.PICKUP_ALLOCATED:
                # Move to first pickup point on the list
                pickup_point = pickup.pickup_points[0]
                self.node.get_logger().info(
                    f'[{self.name}] Pickup Lot: {pickup_point}')
                if self.api.known_positions.get(pickup_point) is None:
                    self.node.get_logger().info(
                        f'[{self.name}] Pickup Lot does not exist in MiR map, '
                        f'please resubmit.')
                    self.cancel_task(
                        pickup,
                        task_id,
                        f'[{self.name}] Pickup lot submitted does not exist' + \
                        f' in MiR map')
                    return
                # Find mir location of this pickup point
                transform = \
                    self.fleet_config.transformations_to_robot_coordinates
                transform_current_map = transform.get(self.current_map)
                rmf_pose = self.fleet_config.graph.find_waypoint(
                    f'{pickup_point}_Pickup').location
                new_rmf_pose = np.array([rmf_pose[0], rmf_pose[1], 0.0])
                mir_pose = transform_current_map.apply(new_rmf_pose)
                pickup.mission_queue_id = self.api.navigate(mir_pose)
                pickup.state = PickupState.MOVE_REQUESTED
            case PickupState.MOVE_REQUESTED:
                # Make sure that there is an rmf_move mission issued
                if pickup.mission_queue_id is None:
                    self.node.get_logger().info(
                        f'[{self.name}] No mission queue ID stored for this '
                        f'pickup mission! Returning to PICKUP_ALLOCATED state.')
                    pickup.state = PickupState.PICKUP_ALLOCATED
                    return
                status = self.api.status_get()
                if status is None:
                    self.node.get_logger().info(
                        f'[{self.name}] Unable to retrieve robot status, '
                        f'retrying...')
                    return
                if self.api.mission_completed(pickup.mission_queue_id):
                    self.node.get_logger().info(
                        f'[{self.name}] Robot has reached the pickup waypoint')
                    pickup.mission_queue_id = None
                    pickup.state = PickupState.AT_PICKUP
            case PickupState.AT_PICKUP:
                # Send rmf_dock_to_cart mission
                assert self.api.dock_to_cart_mission is not None
                current_wp_name = pickup.pickup_points[0]
                # Check if current position exists in known positions
                if not current_wp_name in self.api.known_positions:
                    # We'll cancel the task as this position does not exist on
                    # MIR, hence we can't dock into it
                    self.cancel_task(
                        pickup,
                        task_id,
                        f'The robot position [{current_wp_name}] is not ' + \
                        f'found on the robot [{self.name}], unable to send' + \
                        f' mission! Canceling task...')
                cart_marker_guid = \
                    self.api.known_positions[current_wp_name]['guid']
                mission_params = self.api.get_mission_params_with_value(
                    self.api.dock_to_cart_mission,
                    'docking',
                    'cart_marker',
                    cart_marker_guid)
                mission_queue_id = self.api.queue_mission_by_name(
                    self.api.dock_to_cart_mission, mission_params)
                if not mission_queue_id:
                    error_str = f'Mission {self.api.dock_to_cart_mission} ' + \
                                f'not supported for {self.name}, ignoring'
                    self.node.get_logger().error(error_str)
                    return
                pickup.mission_queue_id = mission_queue_id
                pickup.state = PickupState.DOCK_REQUESTED
                self.node.get_logger().info(
                    f'[{self.name}] Dock to cart mission requested with mission'
                    f' queue id {mission_queue_id}')
            case PickupState.DOCK_REQUESTED:
                # Make sure that there is an dock to cart mission issued
                if pickup.mission_queue_id is None:
                    self.node.get_logger().info(
                        f'[{self.name}] No mission queue ID stored for this '
                        f'docking mission! Returning to AT_PICKUP state.')
                    pickup.state = PickupState.AT_PICKUP
                    return

                if self.api.mission_completed(pickup.mission_queue_id):
                    self.node.get_logger().info(
                        f'[{self.name}] Dock to cart mission '
                        f'{pickup.mission_queue_id} completed or timed out.')
                    pickup.mission_queue_id = None
                    pickup.mission_start_time = None
                    pickup.state = PickupState.DOCK_COMPLETED
                    return

                # Mission not yet completed, we check the timeout status to
                # decide if we need to publish any alert
                if pickup.mission_start_time is None:
                    pickup.mission_start_time = \
                        self.node.get_clock().now().nanoseconds / 1e9
                now = self.node.get_clock().now().nanoseconds / 1e9
                seconds_passed = now - pickup.mission_start_time
                # Publish update every 10 seconds just to monitor
                if round(seconds_passed)%10 == 0:
                    self.node.get_logger().info(
                        f'[{self.name}] {round(seconds_passed)} seconds have '
                        f'passed since pickup mission requested.')
                # Mission timeout, cart not found
                if seconds_passed > self.search_timeout:
                    # Mark mission as completed, but we'll know that cart is
                    # missing since ID read is 0/ Delete mission from mir first
                    self.api.mission_queue_id_delete(pickup.mission_queue_id)
                    self.node.get_logger().info(
                        f'[{self.name}] Dock to cart mission '
                        f'{pickup.mission_queue_id} timed out! Configured '
                        f'search timeout is {self.search_timeout} seconds.')
                    pickup.state = PickupState.DOCK_COMPLETED
                return
            case PickupState.DOCK_COMPLETED:
                if pickup.mission_start_time is not None:
                    pickup.mission_start_time = None

                # Check if ID is assigned
                current_id = self.api.scan_cart()
                if current_id is None:
                    # HTTP call failed, we try reading until we get something
                    # from the robot
                    self.node.get_logger().info(
                        f'[{self.name}] Unable to read cart ID from the robot, '
                        f'retrying...')
                    return
                self.node.get_logger().info(
                f'[{self.name}] detected cart_id: [{current_id}]')
                current_cart = self.assign_cart(current_id)

                # If correct ID, send pickup mission
                if current_cart == pickup.cart_id or self.mock_cart_scan:
                    assert self.api.pickup_mission is not None
                    mission_queue_id = self.api.queue_mission_by_name(
                        self.api.pickup_mission)
                    if not mission_queue_id:
                        error_str = f'Mission {self.api.pickup_mission} not' + \
                                    f' supported for {self.name}, ignoring'
                        self.node.get_logger().error(error_str)
                        return
                    pickup.mission_queue_id = mission_queue_id
                    pickup.mission_start_time = \
                        self.node.get_clock().now().nanoseconds / 1e9
                    pickup.latching = True
                    self.node.get_logger().info(
                        f'[{self.name}] Found the correct cart [{current_cart}]'
                        f'. Pickup mission requested with mission queue id '
                        f'{mission_queue_id}')
                    pickup.state = PickupState.PICKUP_REQUESTED
                    return

                # If this is an Area delivery, check if robot visited all lots
                if (pickup.type is not None and
                        pickup.type == 'delivery_area_pickup'):
                    # If there are more lots left, reset pickup state
                    pickup.pickup_points.pop(0)
                    if len(pickup.pickup_points) > 0:
                        # Cancel the current mission first
                        if pickup.mission_queue_id:
                            self.api.mission_queue_id_delete(
                                pickup.mission_queue_id)
                        # Reset mir state
                        self.api.clear_error()
                        self.api.status_put(state_id=MiRStateCode.READY)
                        self.node.get_logger().info(
                            f'[Area Hunt] Incorrect/No cart detected, checking '
                            f'next lot for [{self.name}]...')
                        pickup.state = PickupState.PICKUP_ALLOCATED
                        pickup.mission_queue_id = None
                        pickup.mission_start_time = None
                    # If no more lots left, task failed, send error alert and
                    # cancel task
                    else:
                        self.node.get_logger().info(
                            f'Area Hunting task failed, publishing error alert '
                            f'and canceling task for [{self.name}] ')
                        pickup.alert = self.publish_ros_alert(
                            task_id,
                            DeliveryAlertCategory.MISSING,
                            DeliveryAlertTier.ERROR,
                            pickup=pickup)
                        self.cancel_task(
                            pickup,
                            task_id,
                            f'Area Hunt delivery failed after searching all' + \
                            f' the lots in zone [{pickup.pickup_zone}]')
                    return

                # If no cart found
                if current_cart is None:
                    # If this is A to B or sequential pickup, publish warning
                    # alert
                    self.node.get_logger().info(
                        f'[{self.name}] Pickup mission search timeout, cart '
                        f'cannot be found, publishing warning alert')
                    pickup.alert = self.publish_ros_alert(
                        task_id,
                        DeliveryAlertCategory.MISSING,
                        DeliveryAlertTier.WARNING,
                        pickup=pickup)
                    pickup.state = PickupState.WARNING_ALERT_PUBLISHED

                # If wrong ID
                else:
                    # Publish warning alert
                    self.node.get_logger().info(
                        f'[{self.name}] Wrong cart found, publishing warning '
                        f'alert to RMF Web')
                    pickup.detected_id = current_cart
                    pickup.alert = self.publish_ros_alert(
                        task_id,
                        DeliveryAlertCategory.WRONG,
                        DeliveryAlertTier.WARNING,
                        pickup=pickup,
                        detected_cart=current_cart)
                    pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                    self.node.get_logger().info(
                        f'[{self.name}] Exiting lot due to wrong ID')
                    self.api.exit_lot()

            case PickupState.PICKUP_REQUESTED:
                # Check if robot takes too long to perform latching
                latching = self.api.is_latching()
                now = self.node.get_clock().now().nanoseconds / 1e9
                seconds_passed = now - pickup.mission_start_time
                if round(seconds_passed)%10 == 0:
                    self.node.get_logger().info(
                        f'{round(seconds_passed)} seconds have passed since '
                        f'latching timer started for [{self.name}].')
                if latching and seconds_passed > self.latch_timeout:
                    # The robot spent too much time latching. We take it as it's
                    # stuck. Publish an alert and call for help to reset.
                    self.node.get_logger().info(
                        f'Robot [{self.name}] is stuck during latching, '
                        f'publishing delivery alert!'
                    )
                    pickup.alert = self.publish_ros_alert(
                        task_id,
                        DeliveryAlertCategory.OBSTRUCTED,
                        DeliveryAlertTier.WARNING,
                        pickup=pickup,
                        msg=f'Robot [{self.name}] latch is stuck, manual ' + \
                            f'reset is required.'
                    )
                    pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                    return

                # Wait for latch PLC to become open
                if self.api.is_latch_open():
                    # Latch successfully opened!
                    pickup.state = PickupState.PICKUP_SUCCESS
                    pickup.latching = False

            case PickupState.PICKUP_SUCCESS:
                # Correct ID, we can end the delivery now
                self.node.get_logger().info(
                    f'[{self.name}] Successfully received cart, ending mission.'
                )
                self.node.get_logger().info(
                    f'[{self.name}] Exiting lot with cart.')
                self.api.exit_lot()
                self.api.update_cart_footprint()
                # If this is a PerformAction, we end the action
                if pickup.execution is not None:
                    pickup.execution.finished()
                return True

            case PickupState.WARNING_ALERT_PUBLISHED:
                if pickup.alert is None:
                    self.node.get_logger().info(
                        f'[{self.name}] PickupState indicates that a warning '
                        f'alert was published but no alert stored!')
                    pickup.state = PickupState.DOCK_COMPLETED
                    return
                now = self.node.get_clock().now().nanoseconds / 1e9
                latching = self.api.is_latching()
                if pickup.mission_start_time is None:
                    pickup.mission_start_time = now
                # Check if time exceeded wait timeout, if yes we publish an
                # error alert
                seconds_passed = now - pickup.mission_start_time
                if not latching and seconds_passed > self.wait_timeout:
                    self.node.get_logger().info(
                        f'[{self.name}] No user responded to warning alert, '
                        f'publishing error alert instead')
                    pickup.alert = self.publish_ros_alert(
                        task_id,
                        pickup.alert.category.value,
                        DeliveryAlertTier.ERROR,
                        pickup=pickup)
                    self.cancel_task(
                        pickup,
                        task_id,
                        f'[{self.name}] No response received for a warning '
                        f'alert published, cancelling task instead.')
                    return
                # If not exceeded wait timeout, poll RMF web to check on user
                # response
                alert_id = pickup.alert.id
                user_action = self.get_user_action(alert_id)
                wrong_cart = pickup.alert.category.value == \
                    DeliveryAlertCategory.WRONG
                if (user_action is None or
                        user_action == DeliveryAlertAction.WAITING):
                    # Re-publish delivery alert every 30 seconds
                    if round(seconds_passed)%30 == 0:
                        # If this is a latching fail alert, we re-publish a
                        # different alert
                        if pickup.latching:
                            self.node.get_logger().info(
                                f'[{self.name}] Re-publishing latch is stuck '
                                f'warning alert after {round(seconds_passed)} '
                                f'seconds'
                            )
                            pickup.alert = self.publish_ros_alert(
                                task_id,
                                DeliveryAlertCategory.OBSTRUCTED,
                                DeliveryAlertTier.WARNING,
                                pickup=pickup,
                                msg=f'Robot [{self.name}] latch is stuck, ' + \
                                    f'manual reset is required.'
                            )
                            return
                        self.node.get_logger().info(
                            f'{self.name}: {round(seconds_passed)} seconds have'
                            f' passed since warning alert was published, '
                            f're-publishing alert.'
                        )
                        pickup.alert = self.publish_ros_alert(
                            task_id,
                            pickup.alert.category.value,
                            DeliveryAlertTier.WARNING,
                            pickup=pickup)
                    # User has not responded to the alert, continue waiting...
                    return
                elif user_action == DeliveryAlertAction.CANCEL:
                    # Task will be cancelled by RMF web, it should not reach
                    # here, the check at the start of this callback should take
                    # care of things
                    self.node.get_logger().info(
                        f'[{self.name}] User cancelled the task via RMF Web')
                    # We want to make sure that the robot gets out properly
                    pickup.state = PickupState.TASK_CANCELLED
                elif user_action == DeliveryAlertAction.OVERRIDE and wrong_cart:
                    # Continue delivery with the mismatched cart, mark pickup as
                    # completed
                    self.node.get_logger().info(
                        f'[{self.name}] Received OVERRIDE action from user, '
                        f'proceeding to deliver mismatched cart.')
                    # Set the cart id to current id instead
                    pickup.cart_id = pickup.detected_id
                    pickup.detected_id = None
                    pickup.mission_queue_id = None
                    pickup.mission_start_time = None
                    pickup.state = PickupState.AT_PICKUP
                    return
                elif user_action == DeliveryAlertAction.RESUME:
                    self.node.get_logger().info(
                        f'[{self.name}] Received RESUME action from user, '
                        f'attempting delivery again...')
                    # Clear robot error and set robot state
                    self.api.clear_error()
                    self.api.status_put(state_id=MiRStateCode.READY)
                    self.node.get_logger().info(
                        f'[{self.name}] Set MiRState to READY')
                    # We will perform docking again because we are not sure that
                    # the users aligned the cart to robot properly
                    pickup.state = PickupState.AT_PICKUP
                    pickup.mission_queue_id = None
                    pickup.latching = False
                    pickup.alert = None
                    pickup.mission_start_time = None
                else:
                    # Invalid user response, should not reach here
                    # i.e. we should not have missing cart + override
                    alert_category = pickup.alert.category
                    self.node.get_logger().info(
                        f'[{self.name}] Invalid response received from user: ['
                        f'{user_action}] for alert category [{alert_category}].'
                    )

            case PickupState.TASK_CANCELLED:
                self.node.get_logger().info(
                    f'Robot [{self.name}] is in pickup cancelled state.')
                # If the robot's latch is open, we trigger more warnings to web
                # to prompt users to reset the latch
                if self.api.is_latching():
                    self.node.get_logger().info(
                        f'Task for [{self.name}] was cancelled by a user while '
                        f'latch is still open, publishing warning alert to '
                        f'request for manual intervention!'
                    )
                    self.publish_ros_alert(
                        task_id,
                        DeliveryAlertCategory.OBSTRUCTED,
                        DeliveryAlertTier.ERROR,
                        pickup=None,
                        msg=f'Robot [{self.name}] task was cancelled by a ' + \
                            f'user during latching failure, please manually' + \
                            f' reset the robot\'s latch!'
                    )
                    return False
                # If some MiR mission is in progress, we let it finish first if
                # it is a pickup mission, otherwise we stop the mission
                elif pickup.mission_queue_id is not None and not \
                        self.api.mission_completed(pickup.mission_queue_id):
                    if pickup.latching:
                        self.node.get_logger().info(
                            f'Robot [{self.name}] is performing latching, '
                            f'cancelling task after this action is complete.')
                        return False
                    self.api.mission_queue_id_delete(pickup.mission_queue_id)
                # Clear any errors
                self.api.clear_error()
                self.api.status_put(state_id=MiRStateCode.READY)
                self.release_cart()

                # Mark pickup session as completed
                return True
        return False

    def check_dropoff(self, dropoff: Dropoff):
        # Check if action is underway or cancelled
        if dropoff.execution is not None and not dropoff.execution.okay():
            self.node.get_logger().info(
                f'[{self.name}] Dropoff action is killed/canceled')

            # If cart release is in progress, we let it finish first
            if dropoff.mission_queue_id is not None and not \
                    self.api.mission_completed(dropoff.mission_queue_id):
                return False

            # Task is cancelled and cart is done dropping off/mission is not yet
            # queued anyway, we can mark it as completed at this point
            self.api.clear_error()
            self.api.status_put(state_id=MiRStateCode.READY)
            # Mark dropoff session as completed
            return True

        # No mission queued yet
        if dropoff.mission_queue_id is None:
            assert self.api.dropoff_mission is not None
            mission_queue_id = self.api.queue_mission_by_name(
                self.api.dropoff_mission)
            if not mission_queue_id:
                error_str = f'[{self.name}] Mission {self.api.dropoff_mission} '
                f'not supported, ignoring'
                self.node.get_logger().error(error_str)
                return True
            dropoff.mission_queue_id = mission_queue_id
            self.node.get_logger().info(
                f'[{self.name}] Dropoff mission requested with mission queue id'
                f' {mission_queue_id}')

        # Mission queued, check completion
        else:
            if self.api.mission_completed(dropoff.mission_queue_id):
                self.node.get_logger().info(
                    f'[{self.name}] Dropoff mission completed!')
                if dropoff.execution is not None:
                    dropoff.execution.finished()
                if self.skip_action:
                    self.node.get_logger().info(
                        f'[{self.name}] completed cancellation dropoff, setting'
                        f' ignore action flag to False.')
                    self.skip_action = False
                return True
            else:
                self.node.get_logger().info(
                    f'[{self.name}] Dropoff mission in progress...')

    # Publishes delivery alerts to RMF Web via ros2 topic
    def publish_ros_alert(self,
                          task_id: str,
                          category: int,
                          tier: int,
                          pickup=None,
                          detected_cart=None,
                          msg=None,
                          action=DeliveryAlertAction.WAITING):

        if not msg:
            category_msg = ''
            if category == DeliveryAlertCategory.MISSING:
                category_msg = f'No cart detected in lot.'
            elif category == DeliveryAlertCategory.WRONG:
                category_msg = f'Detected cart [{detected_cart}] instead.'
            elif category == DeliveryAlertCategory.OBSTRUCTED:
                category_msg = f'Goal waypoint is obstructed.'
            elif category == DeliveryAlertCategory.CANCELLED:
                category_msg = f'Task is cancelled.'

            tier_msg = ''
            if (category == DeliveryAlertCategory.OBSTRUCTED and
                    tier == DeliveryAlertTier.WARNING):
                tier_msg = f'Please check and make sure that the robot\'s ' + \
                    f'surrounding is clear and/or there is nothing blocking' + \
                    f' its dropoff point.'
            elif (category == DeliveryAlertCategory.CANCELLED and
                    tier == DeliveryAlertTier.ERROR):
                tier_msg = f'Task has been automatically cancelled by ' + \
                    f'RoMi-H due to robot failure to perform the task. ' + \
                    f'Please re-submit delivery task.'
            elif tier == DeliveryAlertTier.WARNING:
                tier_msg = f'Please check and make sure that the correct ' + \
                    f'cart is present and aligned properly before resuming ' + \
                    f'the task.'
            elif tier == DeliveryAlertTier.ERROR:
                tier_msg = f'Please check and make sure that the correct ' + \
                    f'cart is present and aligned properly before ' + \
                    f'resubmitting the task. Task is cancelled.'

            if not pickup:
                # If there's no pickup object, this DeliveryAlert is for generic
                # warnings such as obstructed goal or cancellation behaviour
                msg = f'Robot [{self.name}] is unable to continue its task.' + \
                    f' {category_msg} {tier_msg}'

            else:
                goal_cart = pickup.cart_id
                pickup_type = pickup.type

                pickup_place = ''
                delivery_type = ''
                if pickup_type == 'ot_delivery_pickup':
                    delivery_type = 'a 1:1'
                    pickup_lot = pickup.pickup_points[0]
                    pickup_place = f'Lot [{pickup_lot}]'
                elif pickup_type == 'delivery_sequential_lot_pickup':
                    delivery_type = 'a Sequential'
                    pickup_lot = pickup.pickup_points[0]
                    pickup_place = f'Lot [{pickup_lot}]'
                elif pickup_type == 'delivery_area_pickup':
                    delivery_type = 'an Area'
                    pickup_zone = pickup.pickup_zone
                    pickup_place = f'Zone [{pickup_zone}]'

                msg = f'Robot [{self.name}] failed to pick up cart ' + \
                    f'[{goal_cart}] at {pickup_place} during ' + \
                    f'{delivery_type} delivery. {category_msg} {tier_msg}'

        alert_id = datetime.datetime.now().strftime(
            "delivery-alert-%Y-%m-%d-%H-%M-%S")
        ros_msg = DeliveryAlert()
        ros_msg.id = alert_id
        ros_msg.category.value = category
        ros_msg.tier.value = tier
        ros_msg.task_id = task_id
        ros_msg.action.value = action
        ros_msg.message = msg
        self.alert_publisher.publish(ros_msg)
        self.node.get_logger().info(
            f'[{self.name}] Published alert to /delivery_alert topic: '
            f'[{category}] [{tier}] [{action}] {msg}'
        )
        return ros_msg

    def cancel_task(self, pickup: Pickup | None, task_id: str, label: str):
        self.node.get_logger().info(
            f'[{self.name}] Cancel task requested for [{task_id}]')
        def _on_cancel(result: bool):
            if result:
                self.node.get_logger().info(
                    f'[{self.name}] Found task [{task_id}], cancelling...')
                if pickup:
                    pickup.state = PickupState.TASK_CANCELLED
            else:
                self.node.get_logger().info(
                    f'[{self.name}] Failed to cancel task [{task_id}]')
        self.update_handle.more().cancel_task(
            task_id, [label], lambda result: _on_cancel(result))

    def release_cart(self):
        # If robot latch is open, close it
        if self.api.is_latch_open():
            self.node.get_logger().info(
                f'[{self.name}] detected to have latch open, '
                f'dropping off cart...')
            self.dropoff = Dropoff(
                execution=None,
                mission_queue_id=None)
            # Dropoff mission will take care of the lot exit, we can return here
            return
        # If robot is under a cart, exit lot
        if self.api.scan_cart():
            self.node.get_logger().info(
                f'[{self.name}] Cart detected above robot during a '
                f'release call, exiting lot...')
            self.api.exit_lot()

    def assign_cart(self, cart_id: int) -> str:
        if not cart_id:
            self.node.get_logger().info(
                f'[{self.name}] Unable to assign the cart due to missing cart_id')
            return None

        self.node.get_logger().info(
            f'[{self.name}] trying to assign cart for the [{cart_id}]')
        # Return the cart name
        cart_name = None
        for zone, range in self.cart_assignment.items():
            if range['start'] <= cart_id <= range['end']:
                end_id = cart_id % 100
                cart_name = f'{zone}{end_id}'
                return cart_name

        self.node.get_logger().info(
            f'[{self.name}] Detected cart number is not assigned yet!')
        return None

    def get_localize_position(self, robot_state, localize_map, level_data):
        if robot_state is None or level_data is None:
            return None
        robot_ori_deg = math.degrees(robot_state.position[2])
        if robot_state.map != localize_map:
            robot_ori_deg += level_data.get('rotation', 0)
        robot_ori_deg = self.wrap_in_180(robot_ori_deg)
        lift_positions = level_data['localize']
        localize_pos = None
        ori_diff = 360
        for pos_name, pos_data in lift_positions.items():
            pos_ori = pos_data['orientation']
            diff = pos_ori - robot_ori_deg
            diff = self.wrap_in_180(diff)
            diff = abs(diff)
            if diff < ori_diff:
                ori_diff = diff
                localize_pos = pos_name
        return localize_pos

    def wrap_in_180(self, ang):
        while ang > 180:
            ang -= 360
        while ang < -180:
            ang += 360
        return ang

    def robot_in_lift(self):
        pos = self.last_known_status.state.position
        map = self.last_known_status.state.map
        dist = 1e9
        self.node.get_logger().info(
            f'Robot [{self.name}] positon: {pos}'
        )
        for lift_name, level in self.lift_positions.items():
            for level_name, level_data in level.items():
                if level_name != map:
                    continue
                p_x = None
                p_y = None
                lift_pos_name = level_data['name']
                if 'lift_pos' in level_data:
                    p_x = level_data['lift_pos'][0]
                    p_y = level_data['lift_pos'][1]
                else:
                    lift_pos_data = self.api.known_positions.get(lift_pos_name)
                    if lift_pos_data is not None:
                        p_x = lift_pos_data['pos_x']
                        p_y = lift_pos_data['pos_y']
                if p_x is not None and p_y is not None:
                    dist = self.dist(pos, [p_x, p_y])
                    tolerance = level_data.get('tolerance', 0.3)
                    if dist < tolerance:
                        self.node.get_logger().info(
                            f'Robot [{self.name}] detected to be in lift '
                            f'{lift_name} on position {lift_pos_name}.')
                        return lift_pos_name
        self.node.get_logger().info(
            f'Robot [{self.name}] detected to be outside of lift ({dist} away '
            f'from lift position).'
        )
        return None


    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)