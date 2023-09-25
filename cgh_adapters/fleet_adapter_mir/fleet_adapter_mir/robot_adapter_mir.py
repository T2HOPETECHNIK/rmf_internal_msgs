import asyncio
from rmf_adapter.easy_full_control import EasyFullControl, RobotConfiguration, RobotCallbacks
from rclpy import Node
from .mir_api import MirAPI, MirStatus
from threading import Lock

# Parallel processing solution derived from
# https://stackoverflow.com/a/59385935
def parallel(f):
    def run_in_parallel(*args, **kwargs):
        return asyncio.get_event_loop().run_in_executor(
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
        self.mission.mutex.acquire(blocking=True)

    def set_mission_queue_id(self, mission_queue_id):
        self.mission_queue_id = mission_queue_id
        self.mutex.release()

    @property
    def activity(self):
        # Move the execution reference into a separate variable just in case
        # another thread modifies self.execution while we're still using it.
        execution = self.execution
        if execution is not None:
            return execution.activity
        return None

class RobotAdapterMiR:
    def __init__(
        self,
        name: str,
        rmf_config: RobotConfiguration,
        mir_config: dict,
        conversions: dict,
        fleet_handle: EasyFullControl,
        node: Node,
    ):
        self.name = name
        self.node = node
        self.mission: MissionHandle | None = None

        prefix = mir_config['base_url']
        headers = {
            'Content-Type': mir_config['user'],
            'Authorization': mir_config['password'],
        }
        self.api = MirAPI(prefix, headers, conversions)
        status = self.api.status_get()
        self.current_map = status.state.map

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

    @parallel
    def request_update(self):
        status = self.api.status_get()
        self.update_mission_status(status, self.mission)
        self.update_handle.update(status.state, self.activity)

    def update_mission_status(self, status: MirStatus, mission: MissionHandle):
        if mission is None or mission.mission_queue_id is None:
            # Either we don't have a mission or we don't know the
            # mission_queue_id yet so just continue as normal for now
            return

        executing_mission = status.get('mission_queue_id')
        if executing_mission == mission.mission_queue_id:
            # The current mission is still being executed, so we don't
            # need to change anything
            return

        # The mission is not being executed according to the status, so either
        # the mission has finished or it has not started yet. We need a second
        # API call to figure out which it is.
        mission_status = self.api.mission_queue_id_get(mission.mission_queue_id)
        if mission_status.get('finished') is not None:
            # The mission has finished so let's trigger execution.finished() and
            # then clear it out
            mission.execution.finished()
            mission.execution = None


    def _make_callbacks(self):
        callbacks = RobotCallbacks(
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
        self.request_navigate(destination, self.mission)

    @parallel
    def request_navigate(
        self,
        destination,
        mission_handle: MissionHandle
    ):
        mission_handle.set_mission_queue_id(self.api.navigate(destination))

    def stop(self, activity):
        if self.mission is not None:
            if activity.is_same(self.mission.execution.activity):
                self.request_stop(self.mission)
                self.mission = None

    @parallel
    def request_stop(self, mission: MissionHandle):
        with mission.mutex:
            if mission.mission_queue_id is not None and not mission.do_not_cancel:
                self.api.mission_queue_id_delete(mission.mission_queue_id)

    def localize(self, estimate, execution):
        self.mission = MissionHandle(execution)
        self.mission.do_not_cancel = True
        self.request_localize(self, estimate, self.mission)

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
