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

from rclpy.qos import qos_profile_system_default
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability
from rmf_task_msgs.msg import Alert
from rmf_task_msgs.msg import AlertResponse
from rmf_task_msgs.msg import AlertParameter
from rmf_fleet_msgs.msg import SwisslogRenalArea
from rmf_fleet_msgs.msg import FleetState

import rclpy
import rclpy.node as Node
from rclpy.duration import Duration
from .mir_api import MirAPI, MirStatus, MiRStateCode
from threading import Lock
import importlib


# Parallel processing solution derived from
# https://stackoverflow.com/a/59385935
def parallel(f):
    def run_in_parallel(*args, **kwargs):

        return args[0].event_loop.run_in_executor(
            None, f, *args, **kwargs
        )

    return run_in_parallel

CSSD_waypoints_eastward = [
    "MB-Renal_Entry",
    "MC-Renal_Exit",
    "renal_1",
    "renal_2",
    "renal_3",
    "renal_4",
    "renal_5",
    "renal_6",
    "MB-Renal_Exit"
]

CSSD_waypoints_westward = [
    "MC-Renal_Entry",
    "MB-Renal_Exit",
    "renal_6",
    "renal_5",
    "renal_4",
    "renal_3",
    "renal_2",
    "renal_1",
    "MC-Renal_Exit"
]

MAX_CONSECUTIVE_NO_DETECTION = 10

class SwisslogStatus:
    sw_direction: str
    mir_direction: str
    old_mir_destination: str
    old_mission_id: str
    mir_mission_id: str
    is_in_area: bool
    swisslog_replan: bool
    no_direction_not_detected: int
    is_mir_diverted: bool

    def __init__(self):
        self.sw_direction = ""
        self.mir_direction = None
        self.old_mir_destination = None
        self.old_mission_id = None
        self.mir_mission_id = None
        self.is_in_area = False
        self.swisslog_replan = False
        self.no_direction_not_detected = 0
        self.is_mir_diverted = False

class MissionHandle:
    def __init__(self,
                 execution,
                 docking=False,
                 localize=False,
                 charger=None,
                 lift_entry_exit=None,
                 do_not_cancel=False):
        self.execution = execution
        self.docking = docking
        self.localize = localize
        self.charger = charger
        self.lift_entry_exit = lift_entry_exit
        self.do_not_cancel = do_not_cancel
        self.done = False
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
        if execution is not None and not self.done:
            return execution.identifier
        return None

class RobotAdapterMiR:
    def __init__(
        self,
        name: str,
        rmf_config: rmf_easy.RobotConfiguration,
        mir_config: dict,
        # pickup_config: dict,
        conversions: dict,
        rmf_missions: dict,
        fleet_handle,
        fleet_config,
        plugin_config: dict | None,
        node: Node,
        event_loop,
        debug=False
    ):
        self.name = name
        self.node = node
        self.mission: MissionHandle | None = None
        self.event_loop = event_loop
        self.debug = debug
        self.update_handle = None

        self.disconnect = False
        self.disconnect_mutex = Lock()
        self.replan_after_disconnect = False

        prefix = mir_config['base_url']
        headers = {
            'Content-Type': mir_config['user'],
            'Authorization': mir_config['password'],
        }
        self.api: MirAPI = MirAPI(prefix, headers, conversions, rmf_missions)

        status = self.api.status_get()
        while self.api.status_get() is None:
            status = self.api.status_get()
            time.sleep(0.1)
        self.last_known_status: MirStatus = status
        self.current_map = status.state.map
        self.fleet_config = fleet_config
        self.last_known_charging = False
        self.is_error = False
        self.last_known_error = False
        self.current_destination = None
        self.fire_alarm_triggered = False
        self.reset_next_action = False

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
        self.nav_issue_ticket = None
        self.requested_replan = False
        self.replan_counts = 0
        self.replan_limit = 1  # number of replans to trigger alert

        # Create alert related publisher and subscribers
        self.alert = None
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

        # Swisslog Renal Deconfliction
        self.swisslog_mir_goto_waypoints = {
            "Eastward": "MB-Renal_Entry",
            "Westward": "MC-Renal_Entry"
        }

        self.swisslog_state = SwisslogStatus()

        self.swisslog_sub = self.node.create_subscription(
            SwisslogRenalArea,
            '/swisslog_renal_area_trigger',
            self.swisslog_renal_area_trigger,
            transient_qos
        )

        self.fleet_handle = fleet_handle
        self.update_handle = fleet_handle.add_robot(
            self.name,
            status.state,
            rmf_config,
            self._make_callbacks(),
        )
        self.is_emergency = False
        self.task_id = None
        self.current_action = None  # Tracks the current ongoing action
        self.plugin_config = plugin_config  # Stores plugin-related configs

    def swisslog_renal_area_trigger(self, msg: SwisslogRenalArea):
        ## Swisslog was in the area and now the incoming message is changing it to false after swisslog left the area
        if self.swisslog_state.is_in_area is True:
            if msg.is_in_area is False:
                if self.swisslog_state.is_mir_diverted is True:
                    self.node.get_logger().info(
                        f'[SWISSLOG RENAL AREA SUB][{self.name}] Robot has been diverted already, no need to replan again.'
                    )
                    self.swisslog_state.swisslog_replan = True
                    self.swisslog_state.is_mir_diverted = False
                    return
                #self.replan_after_disconnect = True
                self.node.get_logger().info(
                    f'[SWISSLOG RENAL AREA SUB][{self.name}] Reset Renal Topic from true to false {{self.swisslog_state.mir_mission_id}}'
                    )
                if self.api.mission_queue_id_delete(self.swisslog_state.mir_mission_id):
                    self.node.get_logger().info(
                        f'[SWISSLOG RENAL AREA SUB][{self.name}] Go to position and wait: mission Deleted'
                    )
                    self.swisslog_state.mir_mission_id = None
                    self.swisslog_state.old_mission_id = None
                    self.swisslog_state.old_mir_destination = None
            else:
                self.node.get_logger().info(f'[{self.name}] Not called')
            #self.mission.set_mission_queue_id(self.mission.mission_queue_id)
        # self.node.get_logger().info(
        #     f'[SWISSLOG RENAL AREA SUB] Robot [{self.name}] Swisslog is_in_area: {msg.is_in_area}, direction: {msg.direction}'
        # )
        self.swisslog_state.sw_direction = msg.direction
        self.swisslog_state.is_in_area = msg.is_in_area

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
            if self.update_handle is None:
                return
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
                if (status.response.get('state_text') ==
                        'EmergencyStop'):
                    more.override_status('error')
                    self.is_error = True
                #elif self.is_charging(status):
                #    self.node.get_logger().info("Updated status to charging")
                #    more.override_status('charging')
                #else:
                #    more.override_status(None)
                elif self.is_error:
                    more.override_status(None)
                    self.is_error = False

            #Check for charging status if it changes
            self.update_charger_status_when_no_rmf_mission(status)

            if "STERI-" in self.name:
            #    if self.swisslog_state.mir_direction is not None:
                if self.swisslog_divert_request():
                    if self.swisslog_state.is_in_area:
                        self.node.get_logger().info(
                            f"[Request Navigate][{self.name}] SwissLog:[{self.swisslog_state.is_in_area}]"
                        )
                    return

            if self.swisslog_state.swisslog_replan:

                if self.swisslog_state.mir_mission_id is not None:
                    if self.api.mission_queue_id_delete(self.swisslog_state.mir_mission_id):
                        self.swisslog_state.mir_mission_id = None
                        self.swisslog_state.old_mission_id = None
                        self.swisslog_state.old_mir_destination = None
                    return

                self.swisslog_state.mir_direction = None
                self.swisslog_state.swisslog_replan = False
                self.node.get_logger().info(
                    f'[SWISSLOG][{self.name}] Swisslog has left the area, cancelling renal mission and replan'
                )
                self.update_handle.more().replan()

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

            more = self.update_handle.more()
            if more is not None:
                self.task_id = more.current_task_id()
            else:
                self.task_id = None

            if self.task_id and "emergency" in self.task_id.lower() and not self.fire_alarm_triggered:
                self.node.get_logger().info(
                    f'fire alarm triggered,setting fire alarm as true'
                )
                self.fire_alarm_triggered = True 

            # if self.task_id and "emergency" in self.task_id.lower():
            #    self.is_emergency = True
            #    self.node.get_logger().info(
            #            f'Robot [{self.name}] is performing emergency task: [{self.task_id}]')
            # if not self.task_id and self.is_emergency:
            #    self.node.get_logger().info(
            #             f'Robot [{self.name}] finished/resumed from emergency task.')
            # if self.task_id and self.is_emergency:
            #    self.is_emergency = False
            #    self.node.get_logger().info(
            #            f'Robot [{self.name}] back to active task from emergency: [{self.task_id}]')

            # PerformAction related checks
            if self.current_action:
                if self.current_action.update_action():
                    # This means that the action has ended, we can clear the current
                    # action object
                    self.node.get_logger().info(
                        f'Robot [{self.name}] has completed its current action.')
                    self.current_action = None
                    if self.fire_alarm_triggered:
                        self.reset_next_action = True

            # Clear error on updates
            if (status is not None and 'errors' in status.response and
                    len(status.response['errors']) > 0):
                self.api.clear_error()
            if (status is not None and
                    (status.response['state_id'] == MiRStateCode.PAUSE or
                    status.response['state_id'] == MiRStateCode.ERROR)):
                self.api.status_put(MiRStateCode.READY)

    def is_charging(self, status: MirStatus):
        # Note: Not the best way to verify that robot is charging but there's
        # currently no other option
        if status is None or status.response is None:
            return False
        try:
            main_string = status.response.get('mission_text')
        except (KeyError, TypeError):
            main_string = None

        substring = "Charging... Time left: "

        if (status.response.get('mission_text') ==
                "Charging... Waiting for new mission..."):
            return True
        elif (main_string is not None and substring in main_string):
            return True
        return False

    def update_charger_status_when_no_rmf_mission(self, status):
        # if robot has an ongoing RMF mission, we do not update charger status here
        more = self.update_handle.more()
        if more is None:
            self.node.get_logger().warn(
                    f'Warning: more() is None for robot [{self.name}]!'
                )
            return

        # if more.current_task_id() is not None:
        #     self.node.get_logger().info(
        #             f'Robot [{self.name}] has ongoing RMF mission, skipping '
        #             f'charger status update.'
        #         )
        # else:
        #     self.node.get_logger().info(
        #             f'Robot [{self.name}] has no ongoing RMF mission, checking '
        #             f'charger status.'
        #         )
        if self.is_charging(status) is False:
            if (status.response.get('state_text') ==
                        'EmergencyStop'):
                self.last_known_error = True
            else:
                # Once estop is cleared, we reset last known error
                id = more.current_task_id()

                if "charge" in id.lower():
                    id = None

                # self.node.get_logger().info(
                #         f'Robot [{self.name}] current task is [{id}], last known error is [{self.last_known_error}].'
                #     )

                if self.last_known_error and id is None:
                    self.node.get_logger().info(
                        f'Robot [{self.name}] idle Estop for charger has been cleared.'
                    )
                    more.override_status('idle')
                    self.last_known_error = False

        #Check for charging status if it changes
        if self.last_known_charging != self.is_charging(status):
            self.node.get_logger().info(
                    f'Robot [{self.name}] status has changed'
                )
            if self.is_charging(status):
                self.node.get_logger().info(
                    f'Robot [{self.name}] is charging'
                )
                more.override_status('charging')
            else:
                self.node.get_logger().info(
                    f'Robot [{self.name}] left the charger'
                )
                self.request_stop(self.mission)
                more.override_status('idle')
                self.node.get_logger().info(
                    f'Robot [{self.name}] status overwriteen'
                )

            self.last_known_charging = self.is_charging(status)



    def update_rmf_finished(self, mission: MissionHandle):
        if not mission.execution:
            return
        mission.execution.finished()
        mission.execution = None

    def update_mission_status(self, status: MirStatus, mission: MissionHandle):
        if mission is None or mission.mission_queue_id is None:
            # Either we don't have a mission or we don't know the
            # mission_queue_id yet so just continue as normal for now
            return

        if mission.execution is None:
            # This mission is already finished, so we return early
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
                    self.node.get_logger().info("Updated status to charging 2")
                    more.override_status('charging')
            return

        # The mission is not being executed according to the status, so either
        # the mission has finished or it has not started yet. We need a second
        # API call to figure out which it is.
        if mission_status is None or mission_status.get('state') is None:
            # It shouldn't come to here, but we'll prevent any potential crashes
            # with a check here
            return

        if mission_status['state'] == 'Done':
            # The mission has finished so let's trigger execution.finished() and
            # then clear it out
            self.node.get_logger().info(
                f'MiR [{self.name}] has completed mission '
                f'{mission.mission_queue_id}, marking ActionExecution object as'
                f' finished.')
            mission.docking = False
            mission.done = True
            # If a replan warning alert was published, publish a resolved alert
            if self.replan_counts >= self.replan_limit:
                if self.alert is not None:
                    self.publish_alert(
                        task_id=self.update_handle.more().current_task_id(),
                        title='Resolving previous obstructed alert',
                        subtitle='',
                        message='',
                        tier=Alert.TIER_WARNING,
                        display=False,
                        id=self.alert.id
                    )
                    self.alert = None
            # If the mission previously issued a ticket, let's resolve that
            # ticket
            if self.nav_issue_ticket is not None:
                msg = {}
                self.nav_issue_ticket.resolve(msg)
                self.nav_issue_ticket = None
                self.node.get_logger().info(f'Issue ticket is resolved!')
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
            # also publish a warning alert to request for manual intervention
            if self.replan_counts >= self.replan_limit:
                id = self.alert.id if self.alert is not None else None
                self.alert = self.publish_alert(
                    task_id=self.update_handle.more().current_task_id(),
                    title=f'Obstruction alert',
                    subtitle=f'Robot [{self.name}] is obstructed.',
                    message=f'Please check and make sure that the robot\'s ' + \
                            f'surrounding is clear and/or there is nothing ' + \
                            f'blocking its dropoff point.',
                    display=False,
                    tier=Alert.TIER_WARNING,
                    id=id
                )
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
                f'[{mission.mission_queue_id}]')

            # After issuing a ticket, let's request a replan
            mission.done = True
            self.update_handle.more().replan()
            # We keep track of the number of times we are replanning for the
            # same mission
            self.replan_counts += 1
            self.node.get_logger().info(
                f'[{self.name}] Replan count: {self.replan_counts}')

        # Ensure that robot is charging
        if (mission.done and mission.charger is not None and
                not self.is_charging(status)):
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

    # if MAX_CONSECUTIVE_NO_DETECTION(5) number of consecutive times that mir dirction is not detected, reset mir_direction to be none
    def examine_reset_mir_direction(self, direction_detected):
        if self.swisslog_state.mir_direction is not None and self.swisslog_state.sw_direction != "":
            if direction_detected is None:
                self.swisslog_state.no_direction_not_detected += 1
            else:
                self.swisslog_state.no_direction_not_detected = 0

            if self.swisslog_state.no_direction_not_detected > MAX_CONSECUTIVE_NO_DETECTION:
                self.swisslog_state.mir_direction = ""

    def navigate(self, destination, execution):
        # update the MiR direction based on the destination
        if destination is not None:
            direction = self.update_mir_direction(destination.name)
            self.examine_reset_mir_direction(direction)
        else:
            self.node.get_logger().info(
                f'[{self.name}] Destination is None in navigate()'
            )

        try:
            self.current_destination = destination
        except Exception as e:
            self.current_destination = None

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
            f'New navigation command received for [{self.name}]'
        )

        # If the nav command coming in is to bring the robot to a charger, but
        # the robot is already charging at the same charger, we ignore this nav
        # command
        status = self.last_known_status
        if status and self.is_charging(status):
            ignore_charging_cmd = False
            mission = self.mission
            # If the robot's previous mission was a charging mission to the same
            # charger
            if (mission and  mission.charger is not None and
                    destination.name == mission.charger):
                ignore_charging_cmd = True

            if ignore_charging_cmd:
                self.node.get_logger().info(
                    f'[{self.name}] Received navigation command to dock to '
                    f'charger {destination.name} when robot is already charging'
                    f' at the same charger, ignoring command and marking it as '
                    f'finished.')
                execution.finished()
                return

        # If the nav command coming in is to enter/exit the lift, but the robot
        # is currently in the middle of a lift entry/exit, we ignore this nav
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
                    position_name = position_info.get('name')
                    if not position_name:
                        self.node.get_logger().info(
                            f'[{self.name}] No suitable lift position found! '
                            f'Sending robot to the default lift position.'
                        )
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
                                     lift_entry_exit=lift_entry_exit,
                                     do_not_cancel=lift_entry_exit)

        self.request_navigate(destination, self.mission)

    @parallel
    def request_navigate(
        self,
        destination,
        mission_handle: MissionHandle
    ):
        mission_queue_id = None
        retry_count = 10
        count = 0

        while count < retry_count and not mission_queue_id:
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
                        f'(no mission queue id provided), retrying...'
                    )
            except Exception as err:
                self.node.get_logger().info(
                    f'[{self.name}] Failed to request robot to move to '
                    f'destination: {err}. Retrying... ({count})'
                )
            count += 1
            time.sleep(1)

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
        retry_count = 10
        while count < retry_count and not mission_queue_id:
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
    def request_go_to_known_postion_and_wait(
        self,
        position_name: str,
        mission_handle: MissionHandle
    ):
        mission_queue_id = self.api.go_to_known_position_and_wait(position_name)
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
        retry_count = 10
        while count < retry_count and not mission_queue_id:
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
                start_waypoint = docking_points['description'].get('start_waypoint')
                check_positions = docking_points['description'].get('check_positions')
                mission_name = docking_points['mission_name']

                mission_queue_id = self.api.dock(mission_name,
                                                start_waypoint,
                                                end_waypoint,
                                                check_positions)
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
                    f'Robot is performing docking mission, '
                    f'ignoring stop issued by RMF')
                return
            if (mission.execution is not None and
                    activity.is_same(mission.execution.identifier)):
                self.node.get_logger().info(
                    f'[{self.name}] Stop requested from RMF!')
                self.request_stop(mission)
                self.mission = None

    @parallel
    def request_stop(self, mission: MissionHandle):
        if mission is not None:
            with mission.mutex:
                if (mission.mission_queue_id is not None and
                        not mission.do_not_cancel):
                    self.api.mission_queue_id_delete(mission.mission_queue_id)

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
        retry_count = 40
        count = 0
        fail = False
        mission_queue_id = None
        self.node.get_logger().info(
            f'[{self.name}] requesting to localize to {estimate.map}'
        )
        while count < retry_count and not mission_queue_id and not fail:
            count += 1

            if not estimate.inside_lift:
                self.node.get_logger().info(
                    f'Debug log: [{self.name}] requested map switch, but the '
                    f'destination is not inside a lift!'
                )
                fail = True
                break
            lift_name = estimate.inside_lift.name
            this_lift = self.lift_positions.get(lift_name)
            if not this_lift:
                self.node.get_logger().info(
                    f'[{self.name}] No lift data found for lift {lift_name}'
                )
                fail = True
                break
            if not this_lift.get(estimate.map):
                self.node.get_logger().info(
                    f'[{self.name}] No lift data found for map [{estimate.map}]'
                )
                fail = True
                break
            localize_pos = this_lift[estimate.map]['name']
            count += 1

            try:
                mission_queue_id = self.api.localize(
                    estimate.map, estimate.position, estimate.graph_index,
                    localize_pos
                )
                if mission_queue_id is not None:
                    self.node.get_logger().info(
                        f'Localize mission is successfully queued!')
                    break
                else:
                    self.node.get_logger().info(
                        f'[{self.name}] Localize mission cannot be queued '
                        f'(no mission queue id provided), retrying...'
                    )
            except Exception as err:
                self.node.get_logger().info(
                    f'Failed to localize on map {estimate.map}: {err}. '
                    f'Retrying...'
                )
            time.sleep(3)

        if not mission_queue_id:
            self.node.get_logger().info(
                f'Failed to localize on map {estimate.map}. '
                f'Maximum localize retries exceeded!'
            )
            mission.execution.finished()
            mission_queue_id = None
            return

        mission.set_mission_queue_id(mission_queue_id)

    def perform_action(self, category, description, execution):

        self.node.get_logger().info(
               f' received perform action for [{self.task_id}]'
            )
        if self.current_action and self.fire_alarm_triggered is False:
            # Should not reach here, but we log an error anyway
            self.node.get_logger().info(
                f'Robot is busy with another perform action! '
                f'Ignoring new action [{category}]')
            execution.finished()
            return
        if self.fire_alarm_triggered:
            self.node.get_logger().info(
                f' received perform action after resetting the fire alarm for [{self.task_id}]'
            )
            self.fire_alarm_triggered = False
            # This is to handle the incoming perform action after resetting the fire alarm
            # when the current action is already finished when the robot is at the pickup/drop-off lot but for final pickup/dropoff this only gets triggered on new task
            if self.reset_next_action:
                #self.node.get_logger().info(
                #    f' resetting action [{self.task_id}]'
                #)
                execution.finished()
                self.current_action = None
                self.reset_next_action = False
                return
            
        for plugin_name, config in self.plugin_config.items():
            actions = config['actions']
            if category in actions:
                # Import relevant plugin
                module = config['module']
                plugin = importlib.import_module(module)
                # Create the relevant MirAction
                action_obj = plugin.ActionFactory().make_action(
                    self.node, self.name, self.api, self.update_handle,
                    self.fleet_config, config)
                # Begin performing the plugin action
                action_obj.perform_action(category, description, execution)
                # Keep track of the current action
                self.current_action = action_obj
                return

        # No relevant perform action found
        self.node.get_logger().info(
            f'Perform action [{category}] was not configured for this fleet')
        raise NotImplementedError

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

    def publish_alert(self,
                      task_id,
                      title,
                      subtitle,
                      message,
                      tier,
                      display=True,
                      id=None):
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
        msg.alert_parameters = []

        self.alert_pub.publish(msg)
        self.node.get_logger().info(
            f'Robot [{self.name}] published alert [{msg.id}].'
        )
        return msg

    def alert_response_cb(self, msg):
        if not self.alert:
            return
        if msg.id != self.alert.id:
            return

        # We currently don't need any response, leave this as a
        # placeholder for future use cases.

    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)

    def swisslog_divert_request(self) -> bool:
        if self.swisslog_state.is_in_area is True:
            if self.current_map == "CSSD_MC-B1":
                status = self.api.status_get()
                if status is None:
                    return False

                charge = self.is_charging(status)
                if charge is not None and charge is True:
                    # self.node.get_logger().info(
                    #     f'[SWISSLOG DIVERT][{self.name}] MiR is currently charging, do not divert '
                    #     f'MiR to another position.')
                    return False

                if self.check_mir_swisslog_differnt_direction() is False:
                    return False

                dest_name = None
                dest_name = self.swisslog_mir_goto_waypoints[self.swisslog_state.mir_direction]
                self.node.get_logger().info(
                    f"[SWISSLOG DIVERT][{self.name}] MiR is diverting to [{dest_name}]"
                )
                self.swisslog_state.is_mir_diverted = True

                if status.response["state_id"] == MiRStateCode.EXECUTING:
                    # Cancel the current MiR mission and send our diverted MiR position
                    # Cancel only if we are not running our own mission
                    # swisslog divert id needs to be present and different than the current task id
                    # if it is, delete the current mission
                    if self.swisslog_state.old_mission_id is None:
                        if self.mission is not None and self.mission.mission_queue_id is not None:
                            if self.swisslog_state.old_mission_id != self.mission.mission_queue_id:
                                current_mission_id = self.mission.mission_queue_id
                                self.node.get_logger().info(
                                    f'[SWISSLOG DIVERT][{self.name}] MiR is executing a mission, ' \
                                    f'cancelling mission [{current_mission_id}] to divert MiR to a new position.')
                                self.api.mission_queue_id_delete(current_mission_id)
                                self.swisslog_state.old_mission_id = current_mission_id

                s = self.swisslog_state.sw_direction
                m = self.swisslog_state.mir_direction

                if self.swisslog_state.mir_mission_id is None and dest_name is not None:
                    self.swisslog_state.mir_mission_id = self.api.go_to_known_position_and_wait(dest_name)
                    self.node.get_logger().info(
                        f"[SWISSLOG DIVERT][{self.name}] Swisslog in area: SW direction: [{s}], MiR direction: [{m}]  moving to MiR position[{dest_name}]]-{self.swisslog_state.mir_mission_id}"
                    )

                return True
        return False

    def update_mir_direction(self, destination_name: str) -> str | None:
        if not destination_name or self.current_map != "CSSD_MC-B1" or "STERI-" not in self.name:
            return None

        self.node.get_logger().info(
            f"[SWISSLOG DIVERT UPDATE MIR DIR][{self.name}], Dest: [{destination_name}], Prev Dest: [{self.swisslog_state.old_mir_destination}], Prev Dir: [{self.swisslog_state.mir_direction}]"
        )

        old_dest = getattr(self.swisslog_state, "old_mir_destination", None)
        #if old_dest is None:
        #    self.swisslog_state.mir_direction = ""

        east = CSSD_waypoints_eastward
        west = CSSD_waypoints_westward

        def forward_adjacent(seq, old_des, new_des) -> bool:
            # Case 1: no old destination → only accept if new_des is the first element
            if old_des is None:
                if len(seq) > 0 and seq[0] == new_des:
                    self.node.get_logger().info(
                        f"[SWISSLOG DIVERT][{self.name}][FORWARD_ADJACENT-TRUE-First, TRUE], {old_des}, {new_des}"
                    )
                    return True
                else:
                    self.node.get_logger().info(
                        f"[SWISSLOG DIVERT][{self.name}][FORWARD_ADJACENT-FALSE-First, FALSE], {old_des}, {new_des}"
                    )
                    return False
            # Case 2: old destination exists → check adjacency
            try:
                idx = seq.index(old_des)
                if idx + 1 < len(seq) and seq[idx + 1] == new_des:
                    self.node.get_logger().info(
                        f"[SWISSLOG DIVERT][{self.name}][FORWARD_ADJACENT, TRUE], {old_des}, {new_des}"
                    )
                    return True
                else:
                    self.node.get_logger().info(
                        f"[SWISSLOG DIVERT][{self.name}][FORWARD_ADJACENT, FALSE], {old_des}, {new_des}"
                    )
                    return False
            except ValueError:
                # old_des not in list at all
                self.node.get_logger().info(
                    f"[SWISSLOG DIVERT][{self.name}][FORWARD_ADJACENT, NotFound], {old_des}, {new_des}"
                )
                return False

        self.swisslog_state.old_mir_destination = destination_name
        if forward_adjacent(east, old_dest, destination_name):
            self.swisslog_state.mir_direction = "Eastward"
            # set direction if forward-adjacent in either list
            self.node.get_logger().info(
                f"[SWISSLOG DIVERT][{self.name}] MiR New direction is Eastward, {self.swisslog_state.old_mir_destination}"
            )
            return "Eastward"
        elif forward_adjacent(west, old_dest, destination_name):
            self.swisslog_state.mir_direction = "Westward"

            # set direction if forward-adjacent in either list
            self.node.get_logger().info(
                f"[SWISSLOG DIVERT][{self.name}] MiR New direction is Westward, {self.swisslog_state.old_mir_destination}"
            )
            return "Westward"
            # Not adjacent in either list → direction still unknown
        else:
            self.node.get_logger().info(
                f"[SWISSLOG DIVERT][{self.name}] MiR New direction is Unknown, {self.swisslog_state.old_mir_destination}"
            )
            self.swisslog_state.mir_direction = ""
        return None

    def check_mir_swisslog_differnt_direction(self) -> bool:
        if self.swisslog_state.is_in_area is False:
            return False

        if self.swisslog_state.sw_direction is None:
            return False

        if self.swisslog_state.mir_direction is None:
            return False

        if self.swisslog_state.mir_direction == "Eastward" and self.swisslog_state.sw_direction == "Westward":
            self.node.get_logger().info(
                f"[SWISSLOG DIVERT][{self.name}] MiR direction is [{self.swisslog_state.mir_direction}], Swisslog direction is [{self.swisslog_state.sw_direction}]"
            )
            return True

        if self.swisslog_state.mir_direction == "Westward" and self.swisslog_state.sw_direction == "Eastward":
            self.node.get_logger().info(
                f"[SWISSLOG DIVERT][{self.name}] MiR direction is [{self.swisslog_state.mir_direction}], Swisslog direction is [{self.swisslog_state.sw_direction}]"
            )
            return True

        return False
