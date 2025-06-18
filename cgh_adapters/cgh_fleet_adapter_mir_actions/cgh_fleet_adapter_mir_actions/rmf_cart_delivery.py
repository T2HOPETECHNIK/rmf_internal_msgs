import math
import datetime
from icecream import ic
import enum
import numpy as np
from typing import Any
from dataclasses import dataclass
import requests
from urllib.error import HTTPError
from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability
from rmf_task_msgs.msg import Alert
from rmf_task_msgs.msg import AlertResponse
from rmf_task_msgs.msg import AlertParameter

from cgh_fleet_adapter_mir_actions.mir_action import MirAction, MirActionFactory
from cgh_mc_fleet_adapter_mir.mir_api import MirAPI, MirStatus, MiRStateCode


class PickupState(enum.IntEnum):
    PICKUP_INITIALIZED = 0
    PICKUP_ALLOCATED = 1
    MOVE_REQUESTED = 2
    AT_PICKUP = 3
    DOCK_REQUESTED = 4
    DOCK_COMPLETED = 5
    PICKUP_REQUESTED = 6
    PICKUP_SUCCESS = 7
    TASK_CANCELLED = 8
    WARNING_ALERT_PUBLISHED = 9


class Mission:
    def __init__(self, queue_id: str, start_time: float):
        self.queue_id = queue_id
        self.start_time = start_time

@dataclass
class Pickup:
    state: PickupState
    pickup_lots: list[str] # contains either a single pickup lot or list of pickup lots
    cart_id: str
    execution: Any
    mission: Mission
    latching: bool
    retry_docking: int = 0
    retry_pickup: int = 0
    docked_status: str = None


@dataclass
class Dropoff:
    execution: Any
    mission: Mission


class ActionFactory(MirActionFactory):
    def make_action(self,
                    node,
                    name,
                    mir_api,
                    update_handle,
                    fleet_config,
                    action_config) -> MirAction:
        return CartDelivery(node, name, mir_api, update_handle, fleet_config, action_config)


class CartDelivery(MirAction):
    def __init__(
            self,
            node,
            name,
            mir_api,
            update_handle,
            fleet_config,
            action_config
        ):
        MirAction.__init__(self, node, name, mir_api, update_handle, fleet_config, action_config)

        self.pickup: Pickup = None
        self.dropoff: Dropoff = None
        self.search_timeout = self.action_config.get('search_timeout', 60)  # seconds
        self.wait_timeout = self.action_config.get('wait_timeout', 300) # seconds
        self.max_retries = self.action_config.get('max_retries', 5) # Number of Retries for Pickup

        # Store the mission names to be used during the action
        self.dock_to_cart_mission = self.action_config['missions']['dock_to_cart']
        self.pickup_mission = self.action_config['missions']['pickup']
        self.dropoff_mission = self.action_config['missions']['dropoff']
        self.exit_mission = self.action_config['missions']['exit_lot'] # Used for "Error" behaviours
        self.footprint_mission = self.action_config['missions'].get('update_footprint')  # Optional

        # Initialize cart marker type
        self.cart_marker_type_guid = self.api.docking_offsets_guid_get(self.action_config['marker_types']['cart'])
        # self.robot_marker_type_guid = self.api.docking_offsets_guid_get(self.action_config['marker_types']['robot'])

        # Store the params for latching and rfid scanning
        self.scan_plc = self.action_config['scan_plc']
        self.latch_io = self.action_config['latch_io']
        self.io_name = self.action_config['io_name']

        # Create alert related publisher and subscribers
        self.alert = None
        self.alert_resume = False
        transient_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=1,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL,
        )
        self.alert_response_sub = self.node.create_subscription(
            AlertResponse,
            'alert_response',
            self.alert_response_cb,
            qos_profile=transient_qos
        )
        self.alert_pub = self.node.create_publisher(
            Alert,
            'alert',
            qos_profile=transient_qos
        )

    def perform_action(self, category, description, execution):
        # Check that the perform action category matches
        match category:
            case 'double-compose-delivery':
                # Check if the robot's latch is currently open
                if self.is_latch_open():
                    # Latch is open, unable to perform pickup
                    self.node.get_logger().info(f'Robot [{self.name}] latch is open, unable to perform pickup, cancelling task...')
                    task_id = self.update_handle.more().current_task_id()
                    self.cancel_task()
                    # Publish alert to inform users that robot cannot perform pickup
                    with self.alert:
                        self.alert = self.publish_alert(
                            task_id=task_id,
                            title='Task cancelled alert',
                            subtitle=f'Robot [{self.name}] latch is open.',
                            message=f'Requested robot [{self.name}] to pick up ' + \
                                    f'cart but robot\'s latch is currently open' + \
                                    f'. Cancelling task, please resubmit again ' + \
                                    'after checking that latch is closed.',
                            display=False,
                            tier=Alert.TIER_ERROR
                        )
                    return

                self.node.get_logger().info(f'New pickup requested for robot [{self.name}]')
                # FIXME: we need to ensure that pickup_lot is present
                self.pickup = Pickup(
                    state=PickupState.AT_PICKUP,
                    pickup_lots=[description.get('pickup_lot', '')],  # TODO(XY): Allow multiple pickups?
                    cart_id=description.get('cart_id'),
                    execution=execution,
                    mission=None,
                    latching=False
                )
            case 'delivery_pickup':
                # Check if the robot's latch is currently open
                if self.is_latch_open():
                    # Latch is open, unable to perform pickup
                    self.node.get_logger().info(f'Robot [{self.name}] latch is open, unable to perform pickup, cancelling task...')
                    task_id = self.update_handle.more().current_task_id()
                    self.cancel_task()
                    # Publish alert to inform users that robot cannot perform pickup
                    with self.alert:
                        self.alert = self.publish_alert(
                            task_id=task_id,
                            title='Task cancelled alert',
                            subtitle=f'Robot [{self.name}] latch is open.',
                            message=f'Requested robot [{self.name}] to pick up ' + \
                                    f'cart but robot\'s latch is currently open' + \
                                    f'. Cancelling task, please resubmit again ' + \
                                    'after checking that latch is closed.',
                            display=False,
                            tier=Alert.TIER_ERROR
                        )
                    return

                self.node.get_logger().info(f'New pickup requested for robot [{self.name}]')
                # FIXME: we need to ensure that pickup_lot is present
                self.pickup = Pickup(
                    state=PickupState.AT_PICKUP,
                    pickup_lots=[description.get('pickup_lot', '')],  # TODO(XY): Allow multiple pickups?
                    cart_id=description.get('cart_id'),
                    execution=execution,
                    mission=None,
                    latching=False
                )
            case 'delivery_dropoff':
                self.node.get_logger().info(f'Received dropoff request!')
                self.dropoff = Dropoff(
                    execution=execution,
                    mission=None
                )
            case _:
                self.node.get_logger().info(f'Invalid perform action [{category}] passed to CartDelivery, ending action.')
                execution.finished()

    def update_action(self):
        # There should not be a pickup and dropoff being performed simultaneously at any given time, since actions are
        # dispatched sequentially
        if self.pickup:
            return self.update_pickup(self.pickup)
        elif self.dropoff:
            return self.update_dropoff(self.dropoff)

        return False

    def update_pickup(self, pickup: Pickup):
        # If this is a PerformAction pickup, check that the action is underway and valid
        if pickup.execution is not None and not pickup.execution.okay():
            self.node.get_logger().info(f'[delivery_pickup] action is killed/canceled.')
            pickup.state = PickupState.TASK_CANCELLED

        # Start state machine check
        task_id = self.update_handle.more().current_task_id()
        now = self.node.get_clock().now().nanoseconds / 1e9
        self.node.get_logger().debug(f'PickupState: {pickup.state.name}')
        match pickup.state:
            case PickupState.AT_PICKUP:
                pickup.docked_status = None
                # Send rmf_dock_to_cart mission
                assert self.dock_to_cart_mission is not None
                current_wp_name = pickup.pickup_lots[0]
                mir_pos = self.api.known_positions.get(current_wp_name)
                if not mir_pos:
                    self.node.get_logger().info(f'No shelf position [{mir_pos}] found on robot [{self.name}], cancelling task')
                    self.cancel_task()
                    pickup.state = PickupState.TASK_CANCELLED
                    return
                self.node.get_logger().info(f'MiR Shelf Position [{mir_pos}] found on robot [{self.name}]')
                cart_marker_guid = mir_pos['guid']
                cart_marker_param = self.api.get_mission_params_with_value(self.dock_to_cart_mission, 'docking', 'cart_marker', cart_marker_guid)
                marker_type_param = self.api.get_mission_params_with_value(self.dock_to_cart_mission, 'docking', 'cart_marker_type', self.cart_marker_type_guid)
                mission_params = cart_marker_param + marker_type_param
                mission_queue_id = self.api.queue_mission_by_name(self.dock_to_cart_mission, mission_params)
                if not mission_queue_id:
                    error_str = f'Mission {self.dock_to_cart_mission} not supported, ignoring'
                    self.node.get_logger().error(error_str)
                    return
                pickup.mission = Mission(mission_queue_id, now)
                pickup.state = PickupState.DOCK_REQUESTED
                self.node.get_logger().info(f'Dock to cart mission requested with mission queue id {mission_queue_id}')

            case PickupState.DOCK_REQUESTED:
                # Make sure that there is an rmf_dock_to_cart mission issued
                if not pickup.mission:
                    self.node.get_logger().info(f'Robot [{self.name}] is indicated to be at the DOCK_REQUESTED state but '
                                                f'no mission queue ID stored for this docking mission! Returning to AT_PICKUP state.')
                    pickup.state = PickupState.AT_PICKUP
                    return
                # Mission completed, move onto the next state
                if self.api.mission_completed(pickup.mission.queue_id):
                    self.node.get_logger().info(f'Robot [{self.name}] dock to cart mission {pickup.mission.queue_id} completed or timed out.')
                    # check the status of the mission if it is 'Done' or 'Aborted', this should still be the latest mission, which would be the docking to shelf 
                    mission_status = self.api.mission_queue_id_get(pickup.mission.queue_id)
                    if mission_status is not None:
                        if 'state' in mission_status:
                            pickup.docked_status = mission_status['state']
                            self.node.get_logger().info(f'Dock to cart mission status = {pickup.docked_status}')
                    else: 
                        self.node.get_logger().info("Mission status is none")
                    pickup.old_dock_mission_id = pickup.mission.queue_id
                    pickup.mission = None
                    pickup.state = PickupState.DOCK_COMPLETED
                    return
                # Mission not yet completed, we check the timeout status to decide if we need to publish any alert
                seconds_passed = now - pickup.mission.start_time
                # Publish update every 10 seconds just to monitor
                if round(seconds_passed)%10 == 0:
                    self.node.get_logger().info(f'{round(seconds_passed)} seconds have passed since pickup mission requested.')
                # Mission timeout, cart not found
                if seconds_passed > self.search_timeout:
                    # Delete mission from mir first
                    self.api.mission_queue_id_delete(pickup.mission.queue_id)
                    # Regardless of whether the robot completed docking properly, we move to the next state to check
                    self.node.get_logger().info(f'Robot [{self.name}] dock to cart mission {pickup.mission.queue_id} timed out! '
                                                f'Configured search timeout is {self.search_timeout} seconds.')
                    pickup.mission = None
                    pickup.state = PickupState.DOCK_COMPLETED
                return

            case PickupState.DOCK_COMPLETED:
                # Check if robot docked under a cart successfully
                cart_check = 0
                cart_check = self.is_under_cart()
                # print the scanned cart ID  
                self.node.get_logger().info(f'Robot at pickup point [{self.pickup.pickup_lots[0]}], cart ID: [{cart_check}] was scanned...')

                # Check the status of the docking mission that was just finished, if the docking mission is not completed properly
                # The mission would most likely fail here if there is no cart to be found
                # If the cart is moved away duing the docking mission, the mission can be excuted and the docking mission can be done successfully, therefore we need the next check
                if pickup.docked_status != 'Done':
                    self.node.get_logger().info(f'Dock to cart mission status is not "Done", dock to cart mission was was unsucessful...')
                    pickup.mission = None  # Explicitly reset mission

                    if pickup.retry_docking < self.max_retries:
                        # increase the docking retry counter
                        pickup.retry_docking += 1
                        self.node.get_logger().info(f"Retrying Docking... [Retry Number: {pickup.retry_docking} / Max Retries: {self.max_retries}]")
                        pickup.state = PickupState.AT_PICKUP
                        return
                    else:
                        pickup_lot = pickup.pickup_lots[0]
                        pickup.retry_docking = 0
                        self.alert = self.publish_alert(
                            task_id=task_id,
                            title='Missing Alert: Docking Failed',
                            subtitle=f'No RFID cart detected in lot {pickup_lot}',
                            message=f'Please make sure that the correct RFID cart ' + \
                                    f'is present and aligned properly in the lot before ' + \
                                    f'resuming the task.',
                            tier=Alert.TIER_WARNING
                        )
                        pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                        return
                        
                # If successfully docked under cart, send pickup mission
                # Docking mission should always work unless the cart is moved away suddnely, therefore cart check is an additional check to make sure that the cart is above the robot
                if cart_check:
                    assert self.pickup_mission is not None
                    mission_queue_id = self.api.queue_mission_by_name(self.pickup_mission)
                    if not mission_queue_id:
                        error_str = f'Mission {self.pickup_mission} not supported, ignoring'
                        self.node.get_logger().error(error_str)
                        return
                    pickup.mission = Mission(mission_queue_id, now)
                    pickup.latching = True
                    pickup.cart_id = cart_check
                    self.node.get_logger().info(f'Robot [{self.name}] found cart at [{self.pickup.pickup_lots[0]}], pickup mission requested with mission queue id {mission_queue_id}')
                    pickup.state = PickupState.PICKUP_REQUESTED
                    return
                else:
                    # If cart is missing, publish an alert
                    self.node.get_logger().info(
                        f'Robot [{self.name}] was docked but was not u under any '
                        f'carts, publishing alert. Please check that cart is '
                        f'present before resuming task.'
                    )
                    
                    # If somehow the dock to cart mission works then since
                    if pickup.docked_status == 'Done':
                        self.exit_lot()                        
                    
                    if pickup.retry_pickup < self.max_retries:
                        # increase the pickup retry counter
                        pickup.retry_pickup += 1
                        self.node.get_logger().info(f"Retrying Pickup... [Retry Number: {pickup.retry_pickup} / Max Retries: {self.max_retries}]")
                        pickup.state = PickupState.AT_PICKUP
                        return
                    
                    pickup_lot = pickup.pickup_lots[0]
                    pickup.retry_pickup = 0
                    self.alert = self.publish_alert(
                        task_id=task_id,
                        title='Missing alert: Pickup Failed',
                        subtitle=f'No cart detected above the Robot in lot {pickup_lot}',
                        message=f'Please make sure that the correct cart type is in the lot and ' + \
                                f'is not moved during the docking sequence before ' + \
                                f'resuming the task.',
                        tier=Alert.TIER_WARNING
                    )
                    pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                    return
            
            case PickupState.PICKUP_REQUESTED:
                # Reset the dock mission status after the dock completed step, so that there wont be false positives =
                pickup.docked_status = None

                mission_status = self.api.mission_queue_id_get(pickup.mission.queue_id)
                
                if mission_status is None:
                    return
                
                if 'state' in mission_status:
                    pickup_status = mission_status['state']
                    self.node.get_logger().info(f'Pickup mission status = {pickup_status}')
                
                if pickup_status in ['Aborted', 'Failed']:
                    # Likely the robot is in the lot and needs to come out of the lot before restarting the mission
                    self.node.get_logger().info(f'Robot [{self.name}] found cart at [{self.pickup.pickup_lots[0]}], pickup mission FAILED')
                    self.exit_lot()
                    pickup.mission = None  # Explicitly reset mission

                    if pickup.retry_pickup < self.max_retries:
                        # increase the pickup retry counter
                        pickup.retry_pickup += 1
                        self.node.get_logger().info(f"Retrying Pickup... [Retry Number: {pickup.retry_pickup} / Max Retries: {self.max_retries}]")
                        pickup.state = PickupState.AT_PICKUP
                        return
                
                    pickup_lot = pickup.pickup_lots[0]
                    pickup.retry_pickup = 0
                    self.alert = self.publish_alert(
                        task_id=task_id,
                        title='Missing alert: Pickup Failed',
                        subtitle=f'Cart detected but is unable to pick up the cart at [{pickup_lot}]',
                        message=f'Please realign the cart before ' + \
                                f'resuming the task.',
                        tier=Alert.TIER_WARNING
                    )
                    pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                    return  

                if pickup_status == 'Done':
                    self.node.get_logger().info(f'Robot [{self.name}] found cart at [{self.pickup.pickup_lots[0]}], pickup mission SUCCESS')
                    pickup.state = PickupState.PICKUP_SUCCESS
                    pickup.mission = None
                    pickup.latching = False
                    return
            
                # old check for pickup mission completed, now we check the state of the misison instead "done, aborted, failed, executing"
                #if self.api.mission_completed(pickup.mission.queue_id):
                #    self.node.get_logger().info(f'Robot [{self.name}] found cart at [{self.pickup.pickup_lots[0]}], pickup mission SUCCESS')
                #   pickup.state = PickupState.PICKUP_SUCCESS
                #    pickup.mission = None
                #    pickup.latching = False
               
            case PickupState.PICKUP_SUCCESS:
                # Correct ID, we can end the delivery now
                self.node.get_logger().info(f'Robot [{self.name}] successfully received cart, exiting lot with cart and ending mission')
                # self.exit_lot()
                if pickup.execution is not None:
                    pickup.execution.finished()
                return True

            case PickupState.WARNING_ALERT_PUBLISHED:
                alert = self.alert
                if alert is None:
                    self.node.get_logger().info(
                        f'[{self.name}] PickupState indicates that a warning '
                        f'alert was published but no alert stored!'
                    )
                    pickup.state = PickupState.DOCK_COMPLETED
                    return
                if self.alert_resume:
                    self.node.get_logger().info(
                        f'[{self.name}] received RESUME action from user, '
                        f'attempting delivery again...'
                    )
                    # Clear robot error and set robot state
                    self.api.clear_error()
                    self.api.status_put(state_id=MiRStateCode.READY)
                    self.node.get_logger().info(
                        f'[{self.name}] Set MiRState to READY'
                    )
                    # We will perform docking again because we are not sure that
                    # the users aligned the cart to robot properly
                    pickup.state = PickupState.AT_PICKUP
                    pickup.mission_queue_id = None
                    pickup.latching = False
                    self.alert = None
                    self.alert_resume = False
                    return
                else:
                    # Check if we exceeded wait timeout
                    now = self.node.get_clock().now().nanoseconds / 1e9
                    publish_time = float(self.get_alert_parameter(alert, 'publish_time'))
                    if not publish_time:
                        publish_time = now
                    seconds_passed = now - publish_time
                    if seconds_passed > self.wait_timeout:
                        self.node.get_logger().info(
                            f'[{self.name}] No user responded to warning alert,'
                            f' publishing error alert instead.'
                        )
                        self.alert = self.publish_alert(
                            task_id=task_id,
                            title='Task cancelled alert',
                            subtitle=f'No response received for [{self.name}]',
                            message=f'Robot [{self.name}] previously ' + \
                                    f'published an alert "{alert.title}" ' + \
                                    f'but did not receive any user response' + \
                                    f' in time, task is automatically ' + \
                                    f'cancelled.',
                            display=False,
                            tier=Alert.TIER_ERROR,
                            id=alert.id
                        )
                        self.cancel_task()
                        pickup.state = PickupState.TASK_CANCELLED
                    elif round(seconds_passed)%30 == 0:
                        self.node.get_logger().info(
                            f'{self.name}: {round(seconds_passed)} seconds have'
                            f' passed since warning alert was publishing, '
                            f're-publishing alert.'
                        )
                        self.alert = self.publish_alert(
                            task_id=alert.task_id,
                            title=alert.title,
                            subtitle=alert.subtitle,
                            message=alert.message,
                            tier=alert.tier,
                            id=alert.id,
                            publish_time=publish_time
                        )
                    # User has not responded to alert, continue waiting...
                    return

            case PickupState.TASK_CANCELLED:
                # reset here, again to prevent false positives from docking status 
                pickup.docked_status = None
                self.node.get_logger().info(f'Robot [{self.name}] is in pickup cancelled state.')
                # If some MiR mission is in progress, we abort it unless it is latching
                if pickup.mission and not self.api.mission_completed(pickup.mission.queue_id):
                    if pickup.latching:
                        self.node.get_logger().info(f'Robot [{self.name}] is performing latching, cancelling task after this action is complete.')
                        return False
                # Clear any errors
                self.api.clear_error()
                self.api.status_put(state_id=MiRStateCode.READY)
                self.release_cart()
                if pickup.mission:
                    self.api.mission_queue_id_delete(pickup.mission.queue_id)
                    pickup.mission = None
                # Mark pickup session as completed
                return True

        return False

    def update_dropoff(self, dropoff: Dropoff):
        # Check if action is underway or cancelled
        if dropoff.execution is not None and not dropoff.execution.okay():
            self.node.get_logger().info(f'Dropoff action is killed/canceled')

            # If cart release is in progress, we let it finish first
            if dropoff.mission and not self.api.mission_completed(dropoff.mission.queue_id):
                return False

            # Task is cancelled and cart is done dropping off/mission is not yet queued anyway,
            # we can mark it as completed at this point
            self.api.clear_error()
            self.api.status_put(state_id=MiRStateCode.READY)
            # Mark dropoff session as completed
            return True

        # No mission queued yet
        if dropoff.mission is None:
            assert self.dropoff_mission is not None
            mission_queue_id = self.api.queue_mission_by_name(self.dropoff_mission)
            if not mission_queue_id:
                error_str = f'Mission {self.dropoff_mission} not supported, ignoring'
                self.node.get_logger().error(error_str)
                return True
            self.node.get_logger().info(f'Mission {self.dropoff_mission} added to queue for robot [{self.name}].')
            now = self.node.get_clock().now().nanoseconds / 1e9
            dropoff.mission = Mission(mission_queue_id,
                                      now)
            self.node.get_logger().info(f'[{self.name}] Dropoff mission requested with mission queue id {mission_queue_id}')

        # Mission queued, check completion
        else:
            if self.api.mission_completed(dropoff.mission.queue_id):
                self.node.get_logger().info(f'[{self.name}] Dropoff mission completed!')
                # Update robot footprint
                if dropoff.execution is not None:
                    dropoff.execution.finished()
                return True
            else:
                self.node.get_logger().info(f'[{self.name}] Dropoff mission in progress...')
        return

    def cancel_task(self, label: str = ''):
        def _cancel_success():
            if self.pickup:
                self.pickup.state = PickupState.TASK_CANCELLED
        def _cancel_fail():
            pass
        self.cancel_current_task(_cancel_success, _cancel_fail, label)

    def is_latch_open(self):
        io_modules = self.io_modules_get()
        io_guid = None
        for io in io_modules:
            if io['name'] == self.io_name:
                io_guid = io['guid']
                break
        if io_guid is None:
            self.node.get_logger().info(
                f'[{self.name}] I/O guid for {self.io_name} not found!'
            )
            return False
        # Get the status of this IO module pin
        input_state = self.io_module_guid_status_get(io_guid)
        if input_state[self.latch_io] == 0:
            return True
        return False

    def is_under_cart(self):
        return self.register_get(self.scan_plc)

    def exit_lot(self):
        if not self.api.connected:
            return None
        # Set footprint to robot footprint before exiting lot
        return self.api.queue_mission_by_name(self.exit_mission)

    def release_cart(self):
        # If robot latch is open, close it
        if self.is_latch_open():
            self.node.get_logger().info(f'Robot [{self.name}] detected to have latch open, dropping off cart...')
            if hasattr(self.pickup, 'execution') and self.pickup.execution:
                self.dropoff = Dropoff(
                    execution=self.pickup.execution,
                    mission=None
                )
            else:
                self.node.get_logger().warn(f'[{self.name}] Cannot assign execution in release_cart — no valid pickup execution found.')
            return
        # If robot is under a cart, exit lot
        if self.is_under_cart():
            self.node.get_logger().info(f'Cart detected above robot [{self.name}] during a release call, exiting lot...')
            self.exit_lot()

    # Optional function for updating robot footprint by providing footprint guid
    def update_footprint(self, ft_guid: str):
        if not self.footprint_mission:
            return
        ft_params = self.api.get_mission_params_with_value(self.footprint_mission,
                                                           'set_footprint',
                                                           'footprint',
                                                           ft_guid)
        return self.api.queue_mission_by_name(self.footprint_mission, ft_params)

    def publish_alert(self,
                      task_id,
                      title,
                      subtitle,
                      message,
                      tier,
                      display=True,
                      id=None,
                      publish_time=None):
        msg = Alert()
        msg.id = id if id is not None else datetime.datetime.now().strftime(
            "alert-%Y-%m-%d-%H-%M-%S")
        msg.task_id = task_id
        msg.title = title
        msg.subtitle = subtitle
        msg.message = message
        msg.display = display
        msg.tier = tier
        msg.responses_available = []
        if msg.tier != Alert.TIER_ERROR:
            msg.responses_available.append('resume')
        msg.alert_parameters = []
        # Create relevant AlertParameters
        start_time_param = AlertParameter()
        start_time_param.name = 'publish_time'
        if publish_time:
            start_time_param.value = str(publish_time)
        else:
            start_time_param.value = str(self.node.get_clock().now().nanoseconds/1e9)
        msg.alert_parameters.append(start_time_param)

        self.alert_pub.publish(msg)
        self.node.get_logger().info(
            f'Robot [{self.name}] published alert [{msg.id}].'
        )
        return msg

    def get_alert_parameter(self, alert, param_name) -> str | None:
        for param in alert.alert_parameters:
            if param.name == param_name:
                return param.value
        return None

    def alert_response_cb(self, msg):
        if not self.alert or msg.id != self.alert.id:
            return

        self.alert_resume = msg.response == 'resume'

    def retrieve_mir_coordinates(self, waypoint_name: str):
        transform = self.fleet_config.transformations_to_robot_coordinates
        transform_current_map = transform.get(self.current_map)
        rmf_pose = self.fleet_config.graph.find_waypoint(waypoint_name).location
        new_rmf_pose = np.array([rmf_pose[0], rmf_pose[1], 0.0])
        mir_pose = transform_current_map.apply(new_rmf_pose)
        return mir_pose

    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)


    # ------------------------------------------------------------------------------------------------------------------
    # MIR API FOR CART RELATED MISSIONS
    # ------------------------------------------------------------------------------------------------------------------

    def register_get(self, register: int):
        if not self.api.connected:
            return None
        try:
            response = requests.get(self.api.prefix + f'registers/{register}', headers = self.api.headers, timeout = self.api.timeout)
            if self.api.debug:
                print(f"Response: {response.headers}")
            # Response value is string, return integer of value
            return int(response.json().get('value', 0))
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return None
        except Exception as err:
            print(f"Other  error: {err}")
            return None

    def io_module_guid_status_get(self, io_guid: str):
        if not self.api.connected:
            return None
        if io_guid is None:
            return None
        try:
            response = requests.get(self.api.prefix + f'io_modules/{io_guid}/status', headers = self.api.headers, timeout = self.api.timeout)
            if self.api.debug:
                print(f"Response: {response.headers}")
            if 'input_state' not in response.json():
                return None
            return response.json()['input_state']
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return None
        except Exception as err:
            print(f"Other  error: {err}")
            return None

    def io_modules_get(self):
        if not self.api.connected:
            return None
        try:
            response = requests.get(self.api.prefix + f'io_modules', headers = self.api.headers, timeout = self.api.timeout)
            if self.api.debug:
                print(f"Response: {response.headers}")
            # Response value is string, return integer of value
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return None
        except Exception as err:
            print(f"Other  error: {err}")
            return None
