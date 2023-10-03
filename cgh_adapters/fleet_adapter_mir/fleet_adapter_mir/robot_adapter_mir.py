from icecream import ic
import enum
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
from threading import Lock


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

        self.nav_issue_ticket = None  # We should only have one issue ticket at a time to manage unsuccessful navigations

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

        raise NotImplementedError
