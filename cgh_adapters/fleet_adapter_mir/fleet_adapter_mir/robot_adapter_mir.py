import math
from icecream import ic
import enum
import copy
import time
from typing import Any
from dataclasses import dataclass
import json
from rmf_adapter.robot_update_handle import Tier
import rmf_adapter.easy_full_control as rmf_easy
import rclpy
import rclpy.node as Node
from rclpy.duration import Duration
from .mir_api import MirAPI, MirStatus, MiRStateCode
from .web_api import RmfWebAPI, AlertTier, AlertCategory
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
    CANCEL_TASK = 8


@dataclass
class Pickup:
    state: PickupState
    type: str # delivery_pickup, delivery_sequential_lot_pickup or delivery_area_pickup
    pickup_zone: str # name of the pickup area
    pickup_points: list[str] # contains either a single pickup point or list of pickup points
    cart_id: str
    execution: Any
    mission_start_time: float
    mission_queue_id: str
    alert: dict | None


@dataclass
class Dropoff:
    execution: Any
    mission_queue_id: str


# Parallel processing solution derived from
# https://stackoverflow.com/a/59385935
def parallel(f):
    def run_in_parallel(*args, **kwargs):

        return args[0].event_loop.run_in_executor(
            None, f, *args, **kwargs
        )

    return run_in_parallel


class MissionHandle:
    def __init__(self, execution):
        self.execution = execution
        # mission_queue_id gets set asynchronously
        self.mission_queue_id = None
        self.do_not_cancel = False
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
        if execution is not None:
            return execution.identifier
        return None

class RobotAdapterMiR:
    def __init__(
        self,
        name: str,
        rmf_config: rmf_easy.RobotConfiguration,
        mir_config: dict,
        pickup_config: dict,
        web_api: RmfWebAPI,
        conversions: dict,
        fleet_handle,
        node: Node,
        event_loop,
    ):
        self.name = name
        self.node = node
        self.mission: MissionHandle | None = None
        self.event_loop = event_loop

        prefix = mir_config['base_url']
        headers = {
            'Content-Type': mir_config['user'],
            'Authorization': mir_config['password'],
        }
        self.api = MirAPI(prefix, headers, conversions)
        status = self.api.status_get()
        while self.api.status_get() is None:
            status = self.api.status_get()
            time.sleep(0.1)
        self.current_map = status.state.map

        self.api.update_known_positions()
        self.api.positions_delete()

        # Delivery related params
        self.last_dispatched_lot = {}
        self.scan_plc_id = pickup_config['scan_plc_id']
        self.latch_plc_id = pickup_config['latch_plc_id']
        self.unlatch_plc_id = pickup_config['unlatch_plc_id']
        self.zone_waypoints = pickup_config['zones']
        self.search_timeout = pickup_config['search_timeout']
        self.wait_timeout = pickup_config['wait_timeout']

        self.web_api = web_api
        self.pickup = None
        self.dropoff = None
        self.nav_issue_ticket = None  # We should only have one issue ticket at a time to manage unsuccessful missions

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
        status = self.api.status_get()
        if status is None:
            self.node.get_logger().warn(f'Unable to retrieve status from the robot!')
            return
        self.update_mission_status(status, self.mission)
        self.update_handle.update(status.state, self.activity)

        # Delivery related checks
        if self.pickup is not None:
            self.check_pickup()
        if self.dropoff is not None:
            self.check_dropoff()

        # Clear error on updates
        # TODO(XY): any issues with this? any reason we shouldn't keep clearing errors?
        if status is not None and 'errors' in status.response and len(status.response['errors']) > 0:
            self.api.clear_error()
            self.api.status_put(MiRStateCode.READY)

    def update_mission_status(self, status: MirStatus, mission: MissionHandle):
        if self.api.read_plc(self.scan_plc_id) is not None:
            id = self.api.read_plc(self.scan_plc_id)['value']
        if mission is None or mission.mission_queue_id is None:
            # Either we don't have a mission or we don't know the
            # mission_queue_id yet so just continue as normal for now
            return

        executing_mission = status.response.get('mission_queue_id')
        if executing_mission == mission.mission_queue_id:
            # The current mission is still being executed, so we don't
            # need to change anything
            return

        if mission.execution is None:
            # This mission is already finished, so we return early
            return

        # The mission is not being executed according to the status, so either
        # the mission has finished or it has not started yet. We need a second
        # API call to figure out which it is.
        mission_status = self.api.mission_queue_id_get(mission.mission_queue_id)
        if mission_status is None or mission_status.get('state') is None:
            # It shouldn't come to here, but we'll prevent any potential crashes
            # with a check here
            return
        if mission_status['state'] == 'Done':
            # The mission has finished so let's trigger execution.finished() and
            # then clear it out
            mission.execution.finished()
            mission.execution = None
            # If the mission previously issued a ticket, let's resolve that ticket
            if self.nav_issue_ticket is not None:
                msg = {}
                self.nav_issue_ticket.resolve(msg)
                self.nav_issue_ticket = None
                self.node.get_logger().info(f'Issue ticket is resolved!')
        elif mission_status['state'] == 'Aborted':
            # The robot is unable to perform the mission for some reason, so we
            # raise an issue and re-attempt the mission.
            if self.nav_issue_ticket is not None:
                # If an issue ticket exists for the same problem, we don't issue anymore tickets
                return
            elif self.nav_issue_ticket is not None:
                # We should not come to this. Let's print a log in case it happens.
                self.node.get_logger().info(f'An issue ticket for the ongoing mission already exists!')
                return

            tier = Tier.Error
            category = mission_status['state']
            detail = {
                'mission_queue_id': mission.mission_queue_id # TODO: figure out what would be best to put in here
            }
            # Save the issue ticket somewhere so that we can resolve it later
            self.nav_issue_ticket = self.update_handle.more().create_issue(tier, category, detail)
            self.node.get_logger().info(f'Created [{category}] issue ticket for mission queue ID [{mission.mission_queue_id}]')

            # After issuing a ticket, let's request a replan
            self.update_handle.more().replan()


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
        # If the robot already has a mission, cancel it
        self.request_stop(self.mission)

        self.mission = MissionHandle(execution)
        # If this is a docking task, send the appropriate docking mission
        if destination.dock is not None:
            dock_json = json.loads(destination.dock)
            self.request_dock(dock_json, self.mission)
            return

        if destination.inside_lift is not None:
            # We ignore this navigate command if the robot is inside a lift
            self.node.get_logger().info(f'The robot is currently inside a lift, ignoring navigation command...')
            self.mission = None
            execution.finished()
            return

        # If this is a move to task, send rmf_move mission
        self.request_navigate(destination, self.mission)

    @parallel
    def request_navigate(
        self,
        destination,
        mission_handle: MissionHandle
    ):
        mission_queue_id = self.api.navigate(destination.position)
        mission_handle.set_mission_queue_id(mission_queue_id)

    @parallel
    def request_dock(
        self,
        docking_points,
        mission_handle: MissionHandle
    ):
        if not ('description' in docking_points):
            return
        end_waypoint = docking_points['description']['end_waypoint']
        if 'start_waypoint' in docking_points['description']:
            start_waypoint = docking_points['description']['start_waypoint']
        else:
            start_waypoint = None
        mission_name = docking_points['mission_name']
        mission_queue_id = self.api.dock(mission_name, start_waypoint, end_waypoint)
        mission_handle.set_mission_queue_id(mission_queue_id)

    def stop(self, activity):
        if self.mission is not None:
            if activity.is_same(self.mission.execution.identifier):
                self.request_stop(self.mission)
                self.mission = None

    @parallel
    def request_stop(self, mission: MissionHandle):
        if mission is not None:
            with mission.mutex:
                if mission.mission_queue_id is not None and not mission.do_not_cancel:
                    self.api.mission_queue_id_delete(mission.mission_queue_id)

    def localize(self, estimate, execution):
        self.mission = MissionHandle(execution)
        self.mission.do_not_cancel = True
        self.request_localize(estimate, self.mission)

    @parallel
    def request_localize(self, estimate, mission: MissionHandle):
        try:
            mission_queue_id = self.api.localize(
                estimate.map, estimate.position, estimate.graph_index
            )
        except Exception as err:
            self.node.get_logger().info(
                f'Failed to localize on map {estimate.map}: {err}'
            )
            mission.execution.finished()
            mission_queue_id = None

        mission.set_mission_queue_id(mission_queue_id)

    def perform_action(self, category, description, execution):
        # TODO(@mxgrey): Implement this for the types of actions that we want
        # to support

        task_id = self.update_handle.more().current_task_id()

        # If custom delivery pickup
        if category == 'delivery_pickup':
            cart_id = description.get('cart_id')
            pickup_lot = description.get('pickup_lot')
            if cart_id is None or pickup_lot is None:
                # Invalid pick up request, exit
                self.node.get_logger().info(
                    'Insufficient information provided, unable to perform this action,'
                    ' ignoring...')
                self.cancel_task(task_id)
                return
            self.cart_pickup(execution, category, cart_id, pickup_lot)
            return
        # If fleet adapter custom action (dispatch hunting)
        elif category == 'delivery_sequential_lot_pickup' or category == 'delivery_area_pickup':
            # Store/update the ID number found in description
            cart_id = description.get('cart_id')
            pickup_zone = description.get('pickup_zone')
            if cart_id is None or pickup_zone is None:
                # Invalid pick up request, exit
                self.node.get_logger().info(
                    'Insufficient information provided, unable to perform this action,'
                    ' ignoring...')
                self.cancel_task(task_id)
                return
            if pickup_zone not in self.zone_waypoints:
                # Invalid pick up zone, exit
                self.node.get_logger().info(
                    'Requested pick up zone is not configured for this fleet, ignoring...')
                self.cancel_task(task_id)
                return
            self.cart_pickup(execution, category, cart_id, pickup_zone)
            return
        elif category == 'delivery_dropoff':
            if self.dropoff is not None:
                self.node.get_logger().info(f'Robot is busy with a dropoff mission')
                return
            self.node.get_logger().info(f'Received dropoff request!')
            # Set Dropoff object
            self.dropoff = Dropoff(
                execution=execution,
                mission_queue_id=None
            )
            return
        raise NotImplementedError


    def cart_pickup(self, execution, pickup_type, cart_id, pickup_place):
        if self.pickup is not None:
            self.node.get_logger().info(f'There is an ongoing pickup in progress, please try '
                                        f'to submit this action at a later time. Ignoring...')
            execution.finished()
            return

        # Check if robot's latch is open
        value = self.api.read_plc(self.latch_plc_id)['value']
        if int(value) == 1:
            # Latch is open, unable to perform pickup
            self.node.get_logger().info(f'Cart latch is open, unable to perform pickup')
            return

        self.node.get_logger().info(f'New pickup requested for cart [{cart_id}]')
        
        # If A to B delivery
        if pickup_type == 'delivery_pickup':
            self.pickup = Pickup(
                state=PickupState.AT_PICKUP,
                type=pickup_type,
                pickup_zone=None,
                pickup_points=[pickup_place],
                cart_id=cart_id,
                execution=execution,
                mission_start_time=None,
                mission_queue_id=None,
                alert=None)
        else:
            pickup_points = []
            zone_lots = self.zone_waypoints[pickup_place]
            # For sequential hunting, we only have one pickup point, which is
            # the next lot from the last dispatched lot
            if pickup_type == 'delivery_sequential_lot_pickup':
                dispatched_idx = 0 # default - for new zones and zones that reached the last lot
                if pickup_place in self.last_dispatched_lot:
                    last_lot_idx = self.last_dispatched_lot[pickup_place]
                    if last_lot_idx < len(zone_lots) - 1:
                        # If not last lot, set as next lot instead
                        dispatched_idx = last_lot_idx + 1
                self.last_dispatched_lot[pickup_place] = dispatched_idx
                pickup_pt = zone_lots[dispatched_idx]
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
                execution=execution,
                mission_start_time=None,
                mission_queue_id=None,
                alert=None)
        return
    
    def reset_cart(self):
        # If robot latch is open, close it
        value = self.api.read_plc(self.latch_plc_id)['value']
        if int(value) == 1:
            self.dropoff = Dropoff(
                execution=None,
                mission_queue_id=None)
        # If robot is in a lot, exit lot
        scan_id = self.api.read_plc(self.scan_plc_id)['value']
        if scan_id != '0':
            self.api.exit_lot()

    def check_pickup(self):
        # If this is a PerformAction pickup, check that the action is underway and valid
        if self.pickup.execution is not None:
            if not self.pickup.execution.okay():
                self.node.get_logger().info(f'[{self.pickup.type}] action is killed/canceled')
                self.reset_cart()
                self.pickup = None
                return

        # Start state machine check
        self.node.get_logger().debug(f'PickupState: {self.pickup.state.name}')
        match self.pickup.state:
            case PickupState.PICKUP_ALLOCATED:
                # Move to first pickup point on the list
                pickup_point = self.pickup.pickup_points[0]
                self.node.get_logger().info(f'Pickup Lot: {pickup_point}')
                if self.api.known_positions.get(pickup_point) is None:
                    self.node.get_logger().info(f'Pickup Lot does not exist in MiR map, please resubmit.')
                    self.pickup.state = PickupState.CANCEL_TASK
                    return
                # Find mir location of this pickup point
                position = self.api.known_positions.get(pickup_point)
                # Queue move mision and save the mission_queue_id
                pose = [position['pos_x'], position['pos_y'], position['orientation']]
                self.pickup.mission_queue_id = self.api.navigate(pose)
                self.pickup.state = PickupState.AT_PICKUP
            case PickupState.MOVE_REQUESTED:
                # Make sure that there is an rmf_move mission issued
                if self.pickup.mission_queue_id is None:
                    self.node.get_logger().info(f'No mission queue ID stored for this pickup mission! Returning to PICKUP_ALLOCATED state.')
                    self.pickup.state = PickupState.PICKUP_ALLOCATED
                    return
                # # Check if we have arrived *near* pickup point - if a cart is present, robot won't be able to move there without docking
                status = self.api.status_get()
                if status is None:
                    self.node.get_logger().info(f'Unable to retrieve robot status, retrying...')
                    return
                current_position = status.response['position']
                current_pose = [current_position['x'], current_position['y']]
                pickup_point = self.pickup.pickup_points[0]
                position = self.api.known_positions.get(pickup_point)
                pose = [position['pos_x'], position['pos_y'], position['orientation']]
                # Check if robot is sufficiently near
                # TODO(XY): better solution?
                if self.dist(current_pose, pose) < 1.0:
                    # Consider reached
                    self.pickup.mission_queue_id = None
                    self.api.mission_queue_delete()
                    self.pickup.state = PickupState.AT_PICKUP
            case PickupState.AT_PICKUP:
                # Send rmf_dock_to_cart mission
                assert self.api.dock_to_cart_mission is not None
                current_wp_name = self.pickup.pickup_points[0]
                cart_marker_guid = self.api.known_positions[current_wp_name]['guid']
                mission_params = self.api.get_mission_params_with_value(self.api.dock_to_cart_mission,
                                                                        'docking',
                                                                        'cart_marker',
                                                                        cart_marker_guid)
                mission_queue_id = self.api.queue_mission_by_name(self.api.dock_to_cart_mission, mission_params)
                if not mission_queue_id:
                    error_str = f'Mission {self.api.dock_to_cart_mission} not supported, ignoring'
                    self.node.get_logger().error(error_str)
                    return
                self.pickup.mission_queue_id = mission_queue_id
                self.pickup.state = PickupState.DOCK_REQUESTED
                self.node.get_logger().info(f'Dock to cart mission requested with mission queue id {mission_queue_id}')
            case PickupState.DOCK_REQUESTED:
                # Make sure that there is an dock to cart mission issued
                if self.pickup.mission_queue_id is None:
                    self.node.get_logger().info(f'No mission queue ID stored for this docking mission! Returning to AT_PICKUP state.')
                    self.pickup.state = PickupState.AT_PICKUP
                    return
                # Check mission completed
                if self.api.mission_completed(self.pickup.mission_queue_id):
                    self.node.get_logger().info(f'Pickup mission {self.pickup.mission_queue_id} completed or timed out.')
                    self.pickup.mission_queue_id = None
                    self.pickup.mission_start_time = None
                    self.pickup.state = PickupState.DOCK_COMPLETED
                    return

                # Mission not yet completed, we check the timeout status to decide if we need to publish any alert
                if self.pickup.mission_start_time is None:
                    self.pickup.mission_start_time = self.node.get_clock().now().nanoseconds / 1e9
                now = self.node.get_clock().now().nanoseconds / 1e9
                seconds_passed = now - self.pickup.mission_start_time
                # Publish update every 10 seconds just to monitor
                if round(seconds_passed)%10 == 0:
                    self.node.get_logger().info(f'{round(seconds_passed)} seconds have passed since pickup mission requested.')
                # Mission timeout, cart not found
                if seconds_passed > self.search_timeout:
                    # Mark mission as completed, but we'll know that cart is missing since ID read is 0
                    # Delete mission from mir first
                    # TODO
                    self.pickup.state = PickupState.DOCK_COMPLETED
                return
            case PickupState.DOCK_COMPLETED:
                if self.pickup.mission_start_time is not None:
                    self.pickup.mission_start_time = None

                # Check if ID is correct
                current_id = self.api.read_plc(self.scan_plc_id)['value']
                current_id = str(int(current_id))

                # If correct ID, send pickup mission
                if current_id == self.pickup.cart_id:
                    assert self.api.pickup_mission is not None
                    mission_queue_id = self.api.queue_mission_by_name(self.api.pickup_mission)
                    if not mission_queue_id:
                        error_str = f'Mission {self.api.pickup_mission} not supported, ignoring'
                        self.node.get_logger().error(error_str)
                        return
                    self.pickup.mission_queue_id = mission_queue_id
                    self.node.get_logger().info(f'Found the correct cart [{current_id}]. Pickup mission requested with mission queue id {mission_queue_id}')
                    self.pickup.state = PickupState.PICKUP_REQUESTED
                    return

                # If this is an Area delivery, check if robot visited all lots
                if self.pickup.type is not None and self.pickup.type == 'delivery_area_pickup':
                    # If there are more lots left, reset pickup state
                    self.pickup.pickup_points.pop(0)
                    if len(self.pickup.pickup_points) > 0:
                        # Cancel the current mission first
                        if self.pickup.mission_queue_id:
                            self.api.mission_queue_id_delete(self.pickup.mission_queue_id)
                        # Reset mir state
                        self.api.clear_error()
                        self.api.status_put(state_id=MiRStateCode.READY)
                        self.node.get_logger().info(f'[Area Hunt] Incorrect/No cart detected, checking next lot...')
                        self.pickup.state = PickupState.MOVE_REQUESTED
                        self.pickup.mission_queue_id = None
                        self.pickup.mission_start_time = None
                    # If no more lots left, task failed, send error alert and cancel task
                    else:
                        self.node.get_logger().info(f'Area Hunting task failed, publishing error alert and canceling task')
                        self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.ERROR, None)
                        self.pickup.state = PickupState.CANCEL_TASK
                    return

                # If no cart found
                if current_id == '0':
                    # If this is A to B or sequential pickup, publish warning alert
                    self.node.get_logger().info(f'Pickup mission search timeout, cart cannot be found, publishing warning alert')
                    self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.WARNING, None)
                    self.pickup.state = PickupState.WARNING_ALERT_PUBLISHED

                # If wrong ID
                else:
                    # Publish warning alert
                    self.node.get_logger().info(f'Wrong cart found, publishing warning alert to RMF Web')
                    self.pickup.alert =self.publish_alert(AlertCategory.WRONG, AlertTier.WARNING, current_id)
                    self.pickup.state = PickupState.WARNING_ALERT_PUBLISHED

            case PickupState.PICKUP_REQUESTED:
                # Wait for latch PLC to become open
                value = self.api.read_plc(self.latch_plc_id)['value']
                if int(value) == 1:
                    # Latch successfully opened!
                    self.pickup.state = PickupState.PICKUP_SUCCESS

            case PickupState.PICKUP_SUCCESS:
                # Correct ID, we can end the delivery now
                # If this is a PerformAction, we end the action
                if self.pickup.execution is not None:
                    self.pickup.execution.finished()
                self.node.get_logger().info(f'Successfully received cart, ending mission.')
                self.pickup = None
                return

            case PickupState.WARNING_ALERT_PUBLISHED:
                if self.pickup.alert is None:
                    return
                now = self.node.get_clock().now().nanoseconds / 1e9
                if self.pickup.mission_start_time is None:
                    self.pickup.mission_start_time = now
                # Check if time exceeded wait timeout, if yes we publish an error alert
                seconds_passed = now - self.pickup.mission_start_time
                # Publish update every 10 seconds just to monitor
                if round(seconds_passed)%30 == 0:
                    self.node.get_logger().info(f'{round(seconds_passed)} seconds have passed since warning alert was published.')
                if seconds_passed > self.wait_timeout:
                    self.node.get_logger().info(f'No user responded to warning alert, publishing error alert instead')
                    self.pickup.alert = self.publish_alert(AlertCategory(self.pickup.alert['category']), AlertTier.ERROR, None)
                    self.pickup.state = PickupState.CANCEL_TASK
                    return
                # If not exceeded wait timeout, poll RMF web to check on user response
                alert_id = self.pickup.alert['id']
                user_action = self.web_api.get_alert_action(alert_id)
                wrong_cart = self.pickup.alert['category'] == 'wrong'
                if user_action is None:
                    # No response yet, return
                    return
                elif 'action' not in user_action:
                    self.node.get_logger().info(f'Invalid user response from web!')
                    return
                user_action = user_action['action']
                if user_action == 'waiting':
                    # User has not responded to the alert, continue waiting...
                    return
                elif user_action == 'cancelled':
                    # Task will be cancelled by RMF web, we end the task from here
                    self.node.get_logger().info(f'User cancelled the task via RMF Web')
                    # We want to make sure that the robot gets out properly
                    if wrong_cart:
                        self.api.exit_lot()
                    self.pickup.execution.finished()
                    self.pickup = None
                    return
                elif user_action == 'override' and wrong_cart:
                    # Continue delivery with the mismatched cart, mark pickup as completed
                    self.node.get_logger().info(f'Received OVERRIDE action from user, proceeding to deliver mismatched cart.')
                    # Set the cart id to current id instead
                    current_id = self.api.read_plc(self.scan_plc_id)['value']
                    current_id = str(int(current_id))
                    self.pickup.cart_id = current_id
                    self.pickup.state = PickupState.DOCK_COMPLETED
                    return
                elif user_action == 'resume':
                    self.node.get_logger().info(f'Received RESUME action from user, attempting delivery again...')
                    # Clear robot error and set robot state
                    self.api.clear_error()
                    self.api.status_put(state_id=MiRStateCode.READY)
                    self.node.get_logger().info(f'Set MiRState to READY')
                    # We will perform docking again because we are not sure that the users aligned the cart to robot properly
                    self.pickup.state = PickupState.AT_PICKUP
                    self.pickup.mission_queue_id = None
                    self.pickup.mission_start_time = None
                    self.pickup.alert = None
                else:
                    # Invalid user response, should not reach here
                    # i.e. we should not have missing cart + override
                    alert_category = self.pickup.alert['category']
                    self.node.get_logger().info(f'Invalid response received from user: [{user_action}] for alert category [{alert_category}].')

            case PickupState.CANCEL_TASK:
                # Clear any errors
                self.api.clear_error()
                self.api.status_put(state_id=MiRStateCode.READY)

                # Cancel task
                self.cancel_task(self.update_handle.more().current_task_id())

                # Complete action if not cancelled
                if self.pickup.execution is not None and self.pickup.execution.okay():
                    self.pickup.execution.finished()

                # Reset pickup
                self.pickup = None
        return

    def check_dropoff(self):
        # No mission queued yet
        if self.dropoff.mission_queue_id is None:
            assert self.api.dropoff_mission is not None
            mission_queue_id = self.api.queue_mission_by_name(self.api.dropoff_mission)
            if not mission_queue_id:
                error_str = f'Mission {self.api.dropoff_mission} not supported, ignoring'
                self.node.get_logger().error(error_str)
                return
            self.node.get_logger().info(f'Mission {self.api.dropoff_mission} added to queue.')
            self.dropoff.mission_queue_id = mission_queue_id
            self.node.get_logger().info(f'Dropoff mission requested with mission queue id {mission_queue_id}')

        # Mission queued, check completion
        else:
            if self.api.mission_completed(self.dropoff.mission_queue_id):
                self.node.get_logger().info(f'Dropoff mission completed!')
                if self.dropoff.execution is not None:
                    self.dropoff.execution.finished()
                self.dropoff = None
            else:
                self.node.get_logger().info(f'Dropoff mission in progress...')

    def publish_alert(self,
                      category: AlertCategory,
                      tier: AlertTier,
                      detected_cart: str | None):

        # Publish the correct category and tier to web UI.
        # We are also required to display a message with all the info on the web,
        # so we'll prepare that message here.

        goal_cart = self.pickup.cart_id
        pickup_type = self.pickup.type

        pickup_place = ''
        delivery_type = ''
        if pickup_type == 'delivery_pickup':
            delivery_type = 'a 1:1'
            pickup_lot = self.pickup.pickup_points[0]
            pickup_place = f'Lot [{pickup_lot}]'
        elif pickup_type == 'delivery_sequential_lot_pickup':
            delivery_type = 'a Sequential'
            pickup_lot = self.pickup.pickup_points[0]
            pickup_place = f'Lot [{pickup_lot}]'
        elif pickup_type == 'delivery_area_pickup':
            delivery_type = 'an Area'
            pickup_zone = self.pickup.pickup_zone
            pickup_place = f'Zone [{pickup_zone}]'

        category_msg = ''
        if category == AlertCategory.MISSING:
            category_msg = f'No cart detected in lot. '
        elif category == AlertCategory.WRONG:
            category_msg = f'Detected cart [{detected_cart}] instead. '

        tier_msg = ''
        if tier == AlertTier.WARNING:
            tier_msg = f'Please check and make sure that the correct cart is present and aligned ' + \
                       f'properly before resuming the task.'
        elif tier == AlertTier.ERROR:
            tier_msg = f'Please check and make sure that the correct cart is present and aligned ' + \
                       f'properly before resubmitting the task. Task is cancelled.'

        msg = f'Robot failed to pick up cart [{goal_cart}] at {pickup_place} during {delivery_type} delivery. ' + \
              f'{category_msg}' + f'{tier_msg}'

        alert = self.web_api.post_alert(category, tier, self.update_handle.more().current_task_id(), msg)
        return alert

    def cancel_task(self, task_id):
        self.node.get_logger().info(f'Cancel task requested for [{task_id}]')
        def _on_cancel(result: bool):
            if result:
                self.node.get_logger().info(f'Found task [{task_id}], cancelling...')
                self.reset_cart()
            else:
                self.node.get_logger().info(f'Failed to cancel task [{task_id}]')
        self.update_handle.more().cancel_task(task_id, [], lambda result: _on_cancel(result))

    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)
