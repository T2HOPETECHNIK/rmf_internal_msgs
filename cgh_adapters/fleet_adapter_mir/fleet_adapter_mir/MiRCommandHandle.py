from rmf_fleet_msgs.msg import Location, RobotMode, RobotState, FleetState
from rmf_dispenser_msgs.msg import DispenserRequest, DispenserResult
from rmf_ingestor_msgs.msg import IngestorRequest, IngestorResult, IngestorState

import rmf_adapter as adpt
import rmf_adapter.plan as plan

from .RMFWebAPI import AlertTier, AlertCategory

from collections import namedtuple
from typing import Any
import threading
import copy
import enum
import math
import numpy as np

from datetime import timedelta
from dataclasses import dataclass

__all__ = [
    "MiRLocation",
    "MiRState",
    "MiRPositionTypes",
    "MiRCommandHandle",
    #"MiRRetryContext"
]

###############################################################################
# TYPES
###############################################################################

MiRLocation = namedtuple("MiRLocation", ['x', 'y', 'yaw'])


class MiRState(enum.IntEnum):
    READY = 3
    PAUSE = 4
    EXECUTING = 5
    MANUAL_CONTROL = 11
    ERROR = 12


class MiRPositionTypes(enum.IntEnum):
    ROBOT = 0
    SHELF = 5
    CHARGING_STATION = 7
    CHARGING_STATION_ENTRY = 8
    CART = 22 # TODO(XY): check why sometimes they register 23 instead
    ELEVATOR = 25


class PickupState(enum.IntEnum):
    INITAL_STATE = 0
    PICKUP_ALLOCATED = 1
    MOVE_REQUESTED = 2
    AT_PICKUP = 3
    MISSION_REQUESTED = 4
    MISSION_COMPLETED = 5
    WARNING_ALERT_PUBLISHED = 6
    CANCEL_TASK = 7
    PICKUP_SUCCESS = 8

###############################################################################
# CLASSES
###############################################################################
@dataclass
class Action:
    category: str
    description: str
    start_time: int
    execution: Any
    check_task_completion: Any

@dataclass
class Pickup:
    state: PickupState
    hunt_type: str | None # delivery_sequential_lot_pickup or delivery_area_pickup
    pickup_zone: str # name of the pickup area
    pickup_points: list[str] # contains either a single pickup point or list of pickup points
    cart_rfid: str
    execution: Any
    mission_start_time: float
    mission_queue_id: str
    alert: None
    request_guid: None

@dataclass
class Dropoff:
    execution: Any
    mission_queue_id: str


class MiRCommandHandle(adpt.RobotCommandHandle):
    def __init__(self,
                 name,
                 node,
                 rmf_graph,
                 robot_traits,
                 robot_state_update_frequency=1,
                 dry_run=False):
        adpt.RobotCommandHandle.__init__(self)

        # DEBUG VARIABLES
        self.last_update_type = None
        #

        self.name = name  # Name of robot object in config yaml
        self.node = node
        self.robot_traits = robot_traits
        self.linear_velocity = robot_traits.linear.nominal_velocity
        self.angular_velocity = robot_traits.rotational.nominal_velocity
        self.dry_run = dry_run  # For testing only. Disables REST calls.

        self.paused = False
        self.paused_path = []

        self.next_arrival_updater = None

        # Robot State =========================================================
        self.robot_state = RobotState()
        self.last_robot_state_update = -1
        self.robot_state_update_frequency = robot_state_update_frequency

        # NOTE(CH3): This is a naively monotonically increasing task counter.
        #
        # There is no interface to get the task request message ID!
        # Instead I am just following the behaviour from rmf_core's
        # full_control adapter.
        self.current_task_id = 0

        self.transforms = {}

        # RMF Variables =======================================================
        self.rmf_updater = None
        self.rmf_graph = rmf_graph
        self.rmf_lane_dict = {}  # Maps entry, exit to lane index

        # TODO(MXG): We should initialize this to something sensible, based on
        # the config file information
        self.rmf_map_name = ""

        # This is made out of RMF Plan Waypoints
        self.rmf_remaining_path_waypoints = []

        # NOTE(CH3): This is required for fleet state publishing
        # The path is in reverse order! (i.e. [last, ... first])
        # This is made out of RMF Location messages
        self.rmf_robot_state_path_locations = []

        # Populate lane dict
        for i in range(self.rmf_graph.num_lanes):
            graph_lane = self.rmf_graph.get_lane(i)
            id_tuple = (
                graph_lane.entry.waypoint_index,
                graph_lane.exit.waypoint_index
            )
            self.rmf_lane_dict.setdefault(id_tuple, []).append(i)

            reverse_id_tuple = (
                graph_lane.exit.waypoint_index,
                graph_lane.entry.waypoint_index
            )
            self.rmf_lane_dict.setdefault(reverse_id_tuple, []).append(i)


        # RMF Location Trackers ===============================================
        self.rmf_current_lane_index = None  # None when moving
        self.rmf_current_waypoint_index = None
        self.rmf_target_waypoint_index = None  # None when not moving

        # RMF Execution Flags =================================================
        self.rmf_docking_executed = False
        self.rmf_docking_requested = False
        self.rmf_path_requested = False

        # RMF delivery params =================================================
        self.action = None
        self.pickup = None
        self.dropoff = None
        self.last_dispatched_lot = {} # Maps pickup zone to index of last dispatched lot
        self.waypoint_to_marker = {} # Maps wp name to mir marker name
        self.rfid_plc_id = None
        self.latch_plc_id = None
        self.unlatch_plc_id = None
        self.retries = 0
        self.zone_waypoints = {} # Maps pickup zone to list of waypoints
        self.web_api = None
        self.task_id = ''

        # MiR Variables =======================================================
        self.mir_name = ""  # Name of robot on MiR REST server
        self.mir_missions = {}  # MiR Mission Name-GUID Dict
        self.mir_positions = {}  # MiR Place Name-GUID Dict
        self.mir_api = None  # MiR REST API
        self.mir_state = MiRState.PAUSE
        self.mir_rmf_move_mission: str | None = None
        self.mir_dock_and_charge_mission: str | None = None
        self.mir_localize_mission: str | None = None
        self.mir_map_switch_mission: str | None = None
        self.mir_pickup_mission: str | None = None
        self.mir_dropoff_mission: str | None = None
        self.mir_elevator_positions = {}
        self.rmf_to_mir_maps = {}  # Mapping between RMF level to MiR map guid

        self.mir_move_mission_queue_id = None # Mission queue ID given to GoToPlace rmf_move

        # ROS 2 Pub Sub =======================================================
        self.node.create_subscription(
            DispenserRequest,
            '/dispenser_requests',
            self.dispenser_request_cb,
            10)
        self.dispenser_result_pub = self.node.create_publisher(
            DispenserResult,
            '/dispenser_results',
            10)
        self.node.create_subscription(
            IngestorRequest,
            '/ingestor_requests',
            self.ingestor_request_cb,
            10)
        self.ingestor_result_pub = self.node.create_publisher(
            IngestorResult,
            '/ingestor_results',
            10)
        # To check for task id
        self.node.create_subscription(
            FleetState,
            '/fleet_states',
            self.fleet_states_cb,
            10)

        # Thread Management ===================================================
        # Path queue execution thread
        self._path_following_thread = None
        self._path_quit_event = threading.Event()
        self._path_quit_cv = threading.Condition()
        self._update_mutex = threading.Lock()

        # Dock queue execution thread
        self._docking_thread = None
        self._docking_quit_event = threading.Event()
        self._docking_quit_cv = threading.Condition()

        # Start State Update Timer ============================================
        self.state_update_timer = self.node.create_timer(
            self.robot_state_update_frequency,
            self.lock_and_execute_updates
        )

    ############################################################################
    # Init RobotUpdateHandle class member
    def init_updater(self, updater):
        self.rmf_updater = updater
        self.rmf_updater.set_action_executor(self._action_executor)

    ##########################################################################
    # ROBOTCOMMANDHANDLE OVERLOADS (DO NOT CHANGE METHOD SIGNATURES)
    ##########################################################################
    # Pause and resume are not technically overrides...
    # But it's neater to put them here
    def pause(self):
        """Set pause flag and hold on to any requested paths."""
        self.paused = True

        if self.rmf_remaining_path_waypoints:
            self.node.get_logger().info(
                f'[PAUSE] {self.name}: Current path saved!'
            )

            self.paused_path = self.rmf_remaining_path_waypoints
            self.rmf_remaining_path_waypoints = []

    def resume(self):
        """Unset pause flag and substitute paused paths if no paths exist."""
        if self.paused:
            self.paused = False

            if self.rmf_remaining_path_waypoints:
                return
            elif self.paused_path:
                self.rmf_remaining_path_waypoints = self.paused_path
                self.paused_path = []

                self.node.get_logger().info(
                    f'[RESUME] {self.name}: Saved path restored!'
                )
        else:
            return

    def clear(self):
        """Clear all pending action information"""
        self.rmf_remaining_path_waypoints.clear()
        self.next_arrival_updater = None
        self.rmf_path_requested = False
        self.rmf_target_waypoint_index = None

        self.rmf_docking_requested = False
        self.rmf_docking_executed = False

    def stop(self):
        """Stop all path following and docking commands."""
        self.clear()

        if self._path_following_thread is not None:
            self._path_quit_event.set()
            self._path_quit_cv.acquire()
            self._path_quit_cv.notify_all()
            self._path_quit_cv.release()
            self._path_following_thread.join()
            self._path_following_thread = None

        if self._docking_thread is not None:
            self._docking_quit_event.set()
            self._docking_quit_cv.acquire()
            self._docking_quit_cv.notify_all()
            self._docking_quit_cv.release()
            self._docking_thread.join()
            self._docking_thread = None

        if not self.dry_run:
            self.mir_api.mission_queue_delete()

        old_state = self.mir_state
        self.mir_state = MiRState.PAUSE

        # Prevent repeat and needless logs
        if (old_state != MiRState.PAUSE
                and self.robot_state.mode.mode != RobotMode.MODE_IDLE):
            self.node.get_logger().info(
                f'[ABORT] {self.name}: Robot stop called!'
            )

    def follow_new_path(self,
                        waypoints,
                        next_arrival_estimator,  # function!
                        path_finished_callback):
        waypoint_indices = ' '.join([str(x.graph_index) for x in waypoints])
        self.node.get_logger().info(f"Following new Path: {waypoint_indices}")

        self.stop()
        self.current_task_id += 1

        self.rmf_path_requested = True

        # Obtain plan waypoints ===============================================
        waypoints = copy.copy(waypoints)

        self.update_mir_map(waypoints)

        self.rmf_remaining_path_waypoints = [
            (i, waypoints[i]) for i in range(len(waypoints))
        ]

        # We reverse this list so that we can pop it instead of traversing
        # it using an index (which is more Pythonic)
        self.rmf_remaining_path_waypoints.reverse()

        # Construct robot state path list =====================================
        self.rmf_robot_state_path_locations = []

        for (_, waypoint) in self.rmf_remaining_path_waypoints:
            # Split timestamp into decimal and whole second portions
            _sub_seconds, _seconds = math.modf(waypoint.time.timestamp())

            _msg = Location()
            _msg.x, _msg.y, _msg.yaw = waypoint.position
            _msg.t.sec, _msg.t.nanosec = int(_seconds), int(_sub_seconds * 1e9)

            self.rmf_robot_state_path_locations.append(_msg)

        if not self.dry_run:
            state_id = MiRState.READY
            self.mir_api.status_put(state_id)

        def path_following_closure():
            _current_waypoint = None
            _next_waypoint = None

            # LOOP ============================================================
            # Kept alive if paused
            while ((self.rmf_remaining_path_waypoints or self.paused)
                    or _current_waypoint):

                # DEBUG PRINTOUT
                # print([str(x[1].graph_index) for x in self.rmf_remaining_path_waypoints])
                next_mission_wait = 0
                if not self.paused:  # Skipped if paused
                    if _current_waypoint is None:
                        _, _current_waypoint = (
                            self.rmf_remaining_path_waypoints.pop()
                        )
                        self.rmf_path_requested = True

                    waypoint_leave_msg = _current_waypoint.time
                    ros_waypoint_leave_time = waypoint_leave_msg

                    ros_now = self.node.get_clock().now().nanoseconds / 1e9
                    next_mission_wait = (
                        ros_waypoint_leave_time.timestamp() - ros_now
                    )

                else:
                    print("Paused")
                    # Prevent spinning out of control when paused
                    self._path_quit_cv.acquire()
                    self._path_quit_cv.wait(1)
                    self._path_quit_cv.release()

                # CHECK FOR PRE-EMPT ==========================================
                if self._path_quit_event.is_set():
                    self.clear()
                    self.node.get_logger().info(
                        f'[ABORT] {self.name}: Pre-empted path following!'
                    )
                    return

                # EXECUTE NEXT COMMAND ========================================
                # Wait for time to leave and robot to finish moving
                if (next_mission_wait <= 0
                    and self.mir_state == MiRState.READY
                        and not self.paused):  # Skipped if paused

                    with self._update_mutex:
                        # END ==================================================
                        if not self.rmf_remaining_path_waypoints:  # We're done!
                            self.rmf_path_requested = False
                            self.next_arrival_updater = None

                            print("Path Finished Callback")
                            path_finished_callback()
                            self.execute_updates()

                            return

                        # ASSIGN NEXT TARGET ===================================
                        else:
                            if self.mir_move_mission_queue_id is not None:
                                if self.mission_completed(self.mir_move_mission_queue_id):
                                    self.mir_move_mission_queue_id = None
                                else:
                                    # Has not finished yet, let it finish before assigning next target
                                    continue
                            _next_path_index, _next_waypoint = (
                                self.rmf_remaining_path_waypoints[-1]
                            )
                            self.next_arrival_updater = (
                                lambda p : next_arrival_estimator(
                                    _next_path_index, self.estimate_arrival(
                                        _next_waypoint.position, p
                                    )
                                )
                            )

                            # Grab graph indices
                            if _next_waypoint.graph_index is not None:
                                _next_index = _next_waypoint.graph_index
                                self.rmf_map_name = self.get_map_name(
                                    _next_index
                                )
                            else:
                                _next_index = None

                            if _current_waypoint is not None and \
                                    _current_waypoint.graph_index is not None:
                                _current_index = (
                                    _current_waypoint.graph_index
                                )
                            else:
                                _current_index = None

                            _current_waypoint = None

                            # Update Internal Location Trackers ================
                            # [IdleAtWaypoint -> RMF_Move]
                            # [IdleAtLane -> RMF_Move]
                            # [IdleAtUnknown -> RMF_Move]

                            # Set target index
                            self.rmf_target_waypoint_index = _next_index

                            # Infer and set lane index
                            if not self.rmf_current_lane_index:
                                if _current_index is not None:
                                    self.rmf_current_lane_index = (
                                        self.rmf_lane_dict.get(
                                            (_current_index, _next_index)
                                        )
                                    )
                                    # DEBUG VARS
                                    print(f"Current Lane Index: {self.rmf_current_lane_index}, Current Index: {_current_index}, Next Index : {_next_index}")

                            # Unset current index
                            self.rmf_current_waypoint_index = None

                        # SEND NEXT TARGET =====================================
                        _mir_pos = self.transforms[self.rmf_map_name]['rmf_to_mir'].transform(
                            [
                                _next_waypoint.position[0],
                                _next_waypoint.position[1]
                            ]
                        )
                        _mir_ori_rad = \
                            _next_waypoint.position[2] + self.transforms[self.rmf_map_name]['rmf_to_mir'].get_rotation()
                        _mir_ori = math.degrees(_mir_ori_rad % (2 * math.pi))

                        if _mir_ori > 180.0:
                            _mir_ori = _mir_ori - 360.0
                        elif _mir_ori <= -180.0:
                            _mir_ori = _mir_ori + 360.0

                        mir_location = MiRLocation(
                            x=_mir_pos[0],
                            y=_mir_pos[1],
                            yaw=_mir_ori
                        )

                        print(f"RMF location x:{_next_waypoint.position[0]}"
                            f"y:{_next_waypoint.position[1]} "
                            f'yaw:{_next_waypoint.position[2]}')
                        print(f'MiR location: {mir_location}')

                        print(f"RMF Index: {_next_waypoint.graph_index}")

                        self.mir_state = None

                        self.mir_move_mission_queue_id = self.queue_rmf_move_coordinate_mission(mir_location)
                        self.execute_updates()

                        # DEBUGGING
                        print(f'MiR state: {self.mir_state}')

                        continue

                    if not self.paused:  # Skipped if paused
                        # Prevent spinning out of control
                        if next_mission_wait <= 0:
                            next_mission_wait = 0.1

                        self._path_quit_cv.acquire()
                        self._path_quit_cv.wait(next_mission_wait)
                        self._path_quit_cv.release()

        self._path_quit_event.clear()

        if self._path_following_thread is not None:
            self._path_following_thread.join()

        self._path_following_thread = threading.Thread(
            target=path_following_closure
        )

        self._path_following_thread.start()


    def dock(self, dock_name, docking_finished_callback):
        """Start thread to invoke MiR docking mission, then notify rmf_core."""
        self.stop()

        self.current_task_id += 1

        self.rmf_docking_requested = True
        self.rmf_docking_executed = False

        if not self.dry_run:
            state_id = MiRState.READY
            self.mir_api.status_put(state_id)

        def dock_closure():
            if not self.dry_run:
                response = self.queue_dock_and_charge_mission()
                if response is None:
                    self.rmf_docking_requested = False
                    self.rmf_docking_executed = False
                
            if not self.rmf_docking_requested:
                self.node.get_logger().info(
                    '[ERROR] Could not queue dock mission for dock at: "{dock_name}"!'
                )
                docking_finished_callback()

            # Check for docking complete:
            # Once the robot begins executing a queued docking mission, it's API 
            # response's `mission_text` will change to `Docking...` and with 
            # `state_text`:`Executing`. But once the docking is completed, the 
            # `mission_text` will revert to `Waiting for new missions...` and
            # `state_text`:`Ready...`.
            while self.rmf_docking_requested:
                if not self.dry_run:
                    api_response = self.mir_api.status_get()
                    if ('docking' in api_response['mission_text'].lower()):
                        self.rmf_docking_executed = True
                else:
                    api_response = None
                    self.rmf_docking_executed = False

                self.execute_updates(api_response)

                # Docking completed
                if not self.dry_run:
                    # Below we try to catch the change in `mission_text` to `Docking...`
                    # first and then wait till the `state_text` is `Ready...` before 
                    # considering the docking complete.
                    if (self.rmf_docking_executed
                            and api_response['state_id'] == MiRState.READY):
                        self.rmf_docking_requested = False
                        docking_finished_callback()

                        self.node.get_logger().info(
                            '[COMPLETE] Completed dock at: "{dock_name}"!'
                        )
                        return
                else:
                    self.rmf_docking_requested = False
                    self.rmf_docking_executed = True
                    self.node.get_logger().info(
                        '[COMPLETE-DRYRUN] Completed dock at: "{dock_name}"!'
                    )
                    docking_finished_callback()
                    return

                # Docking pre-empted
                if self._docking_quit_event.is_set():
                    self.rmf_docking_requested = False
                    self.rmf_docking_executed = False

                    self.clear()

                    self.node.get_logger().info(
                        '[ABORT] Pre-empted dock at: "{dock_name}"!'
                    )
                    docking_finished_callback()
                    return

                self._docking_quit_cv.acquire()
                self._docking_quit_cv.wait(1)
                self._docking_quit_cv.release()

        self._docking_quit_event.clear()

        if self._docking_thread is not None:
            self._docking_thread.join()

        self._docking_thread = threading.Thread(target=dock_closure)
        self._docking_thread.start()


    def estimate_arrival(self, goal, current_position):
        # We do a very rough estimate here which ignores acceleration and
        # deceleration rates
        dx = goal[0] - current_position[0]
        dy = goal[1] - current_position[1]
        translation = math.sqrt(dx*dx + dy*dy)
        t_translation = translation/self.linear_velocity

        rotation = math.fabs(math.fmod(goal[2] - current_position[2], math.pi))
        t_rotation = rotation/self.angular_velocity

        return t_translation + t_rotation

    def _action_executor(self,
                         category: str,
                         description: dict,
                         execution: adpt.robot_update_handle.ActionExecution):
        with self._update_mutex:

            # If fleet adapter custom action (dispatch hunting)
            if category == 'delivery_sequential_lot_pickup' or category == 'delivery_area_pickup':
                # Store/update the RFID number found in description
                cart_rfid = description.get('cart_rfid')
                pickup_zone = description.get('pickup_zone')
                if cart_rfid is None or pickup_zone is None:
                    # Invalid pick up request, exit
                    self.node.get_logger().info(
                        'Insufficient information provided, unable to perform this action,'
                        ' ignoring...')
                    execution.finished()
                    return
                if pickup_zone not in self.zone_waypoints:
                    # Invalid pick up zone, exit
                    self.node.get_logger().info(
                        'Requested pick up zone is not configured for this fleet, ignoring...')
                self.cart_hunt(execution, category, cart_rfid, pickup_zone)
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
            # If custom action that is stored as mission in robot
            else:

                mission_queue_id = self.queue_mission_by_name(category)
                if not mission_queue_id:
                    error_str = f'Action category {category} not supported, ignoring'
                    self.node.get_logger().error(error_str)
                    execution.error(error_str)
                    return

                def _check_task_completion():
                    return self.mission_completed(mission_queue_id)

                # Keep track of perform action
                self.action = Action(
                    category,
                    description,
                    self.node.get_clock().now(),
                    execution,
                    _check_task_completion)
                self.node.get_logger().info(f"Robot [{self.name}] starts [{category}] action")

    def check_perform_action(self):
        self.node.get_logger().info(f'Executing perform action: {self.action.category}')
        action_ok = self.action.execution.okay()
        if self.action.check_task_completion() or not action_ok:
            if action_ok:
                self.node.get_logger().info(
                    f"action [{self.action.category}] is completed")
                self.action.execution.finished()
            else:
                self.node.get_logger().warn(
                    f"action [{self.action.category}] is killed/canceled")
            self.action = None
            return

        # Still executing perform action
        # TODO(AA): Update accurate remaining time
        self.action.execution.update_remaining_time(timedelta(seconds=10.0))
        # TODO(AA): Update self.action.execution state

    ##########################################################################
    # INIT METHODS
    ##########################################################################
    def load_mir_missions(self):
        if self.dry_run:
            self.node.get_logger().info(f'{self.name}: DRY_RUN LOAD MISSIONS')
            return

        self.node.get_logger().info(f'{self.name}: Retrieving MiR Missions...')
        robot_missions_ls = self.mir_api.missions_get()
        for i in robot_missions_ls:
            if i['name'] not in self.mir_missions:
                self.mir_missions[i['name']] = i
            else:
                if "move_coordinate" in i['name']:
                    print("removing {}".format(i['name']))
                    self.mir_api.missions_guid_delete(i['guid'])

        self.node.get_logger().info(
            f'retrieved {len(self.mir_missions)} missions'
        )

    def load_mir_positions(self):
        if self.dry_run:
            self.node.get_logger().info(f'{self.name}: DRY_RUN LOAD POSITIONS')
            return

        self.node.get_logger().info(f'{self.name}: Retrieving MiR Positions...')
        count = 0

        for pos in self.mir_api.positions_get():
            if (
                pos['name'] not in self.mir_positions
                or pos['guid'] != self.mir_positions[pos['name']]['guid']
            ):
                if (
                    pos['type_id'] == MiRPositionTypes.ROBOT
                    or pos['type_id'] == MiRPositionTypes.SHELF
                    or pos['type_id'] == MiRPositionTypes.CHARGING_STATION_ENTRY
                    or pos['type_id'] == MiRPositionTypes.ELEVATOR
                    or pos['type_id'] == MiRPositionTypes.CART
                ):
                    self.mir_positions[pos['name']] = (
                        self.mir_api.positions_guid_get(pos['guid'])
                    )
                    count += 1
        self.node.get_logger().info(f'updated {count} positions')

    def load_mir_maps(self, mir_config):
        if not self.mir_api:
            return
        self.node.get_logger().info(f'{self.name}: Retrieving MiR Maps...')
        count = 0
        mir_maps = self.mir_api.maps_get()
        self.rmf_to_mir_maps = {}
        for m in mir_maps:
            rmf_map = None
            for k, v in mir_config['maps'].items():
                if v == m['name']:
                    rmf_map = k
                    count += 1
            # rmf_map = mir_config['maps'].get(m['name'], None)
            if rmf_map is None:
                print(f'MiR map {m["name"]} has no mapping to RMF map')
                continue
            self.rmf_to_mir_maps[rmf_map] = m['guid']
        self.node.get_logger().info(f'retrieved {count} maps')

    def load_delivery_config(self, delivery_config):
        self.waypoint_to_marker = delivery_config['waypoint_to_marker']
        self.rfid_plc_id = delivery_config['rfid_plc_id']
        self.latch_plc_id = delivery_config['latch_plc_id']
        self.unlatch_plc_id = delivery_config['unlatch_plc_id']
        self.retries = delivery_config['retries']
        self.search_timeout = delivery_config['search_timeout']
        self.wait_timeout = delivery_config['wait_timeout']
        self.zone_waypoints = delivery_config['zones']

    ##########################################################################
    # MISSION METHODS
    ##########################################################################
    def queue_rmf_move_coordinate_mission(self, mir_location):
        mission_params = [
                {'id': 'X', 'value': mir_location.x, 'label': f'{mir_location.x:.3f}'},
                {'id': 'Y', 'value': mir_location.y, 'label': f'{mir_location.y:.3f}'},
                {'id': 'Orientation', 'value': mir_location.yaw, 'label': f'{mir_location.yaw:.3f}'}
            ]
        mission_queue_id = self.queue_mission_by_name(self.mir_rmf_move_mission,
                                                      mission_params)
        if not mission_queue_id:
            self.node.get_logger().error(
                f'{self.name}: Failed to call rmf_move_mission to '
                f'[{mir_location.x:3f}_{mir_location.y:.3f}]!'
            )
        return mission_queue_id

    def queue_dock_and_charge_mission(self):
        if self.mir_dock_and_charge_mission is None:
            self.node.get_logger().error('No dock and charge mission defined in MiR config.')
            return

        dock_and_charge_mission_guid = \
            self.mir_missions[self.mir_dock_and_charge_mission]['guid']
        try:
            response = self.mir_api.mission_queue_post(dock_and_charge_mission_guid)
            return response
        except Exception:
            self.node.get_logger().error(
                f'{self.name}: Failed to call dock and charge mission '
                f'{self.mir_dock_and_charge_mission}'
            )

    ##########################################################################
    # RMF CORE INTERACTION METHODS
    ##########################################################################
    def get_position(self, rmf=True, api_response=None, as_dimensions=False):
        """Get MiR or RMF robot location from the MiR REST API."""
        if api_response is None:
            if not self.dry_run:
                api_response = self.mir_api.status_get()
            else:
                if as_dimensions:
                    return [[0.0], [0.0], [0.0]]
                else:
                    return [0.0, 0.0, 0.0]

        mir_pos = [api_response['position']['x'], api_response['position']['y']]
        mir_ori = api_response['position']['orientation']

        # Output is [x, y, yaw]
        if rmf:
            rmf_pos = self.transforms[self.rmf_map_name]['mir_to_rmf'].transform(mir_pos)
            rmf_ori = (math.radians(mir_ori % 360)
                       + self.transforms[self.rmf_map_name]['mir_to_rmf'].get_rotation())
            output = [*rmf_pos, rmf_ori]
        else:
            output = [*mir_pos, mir_ori]

        if as_dimensions:
            return [[x] for x in output]
        else:
            return output

    # Priority...
    # 1. update_position(waypoint, orientation) [At waypoint]
    # 2. update_position(position, lanes) [In transit]
    # 3. update_position(position, target_waypoint) [In transit, unknown lane]
    # 4. update_position(map_name, position) [Lost]
    def update_position(self, api_response=None):
        """Update position using the MiR status location."""
        if api_response is None:
            if not self.dry_run:
                api_response = self.mir_api.status_get()
            else:
                self.rmf_updater.update_lost_position(
                    self.rmf_map_name, [0.0, 0.0, 0.0]
                )
                self.node.get_logger().info("[DRYRUN] Updated Position: "
                                            "pos: [0, 0] | ori: [0]")
                return

        mir_pos = [api_response['position']['x'], api_response['position']['y']]
        mir_ori = api_response['position']['orientation']

        rmf_pos = self.transforms[self.rmf_map_name]['mir_to_rmf'].transform(mir_pos)
        rmf_ori = (math.radians(mir_ori % 360)
                   + self.transforms[self.rmf_map_name]['mir_to_rmf'].get_rotation())

        rmf_3d_pos = [*rmf_pos, rmf_ori]

        # print("Updating")

        # At waypoint
        # States: (0, 1, 0)
        if self.rmf_current_waypoint_index is not None:
            self.rmf_updater.update_current_waypoint(
                self.rmf_current_waypoint_index, rmf_ori
            )
            # DEBUG VARIABLES
            update_type = 0
            # if update_type != self.last_update_type:
            #     print(f"Update Type: 0 Current Waypoint: {self.rmf_current_waypoint_index}, Orientation: {rmf_ori}")

        # In Transit or Idle in Lane
        # States: (1, 0, 0), (1, 0, 1)
        elif self.rmf_current_lane_index is not None:
            self.rmf_updater.update_current_lanes(
                rmf_3d_pos, self.rmf_current_lane_index
            )

            # DEBUG VARIABLES
            update_type = 1
            if update_type != self.last_update_type:
                print(f"Update Type: 1 Current Location: {rmf_3d_pos}, Current Lane Index: {self.rmf_current_lane_index}")

        # In Transit, Unknown Lane
        # States: (0, 0, 1)
        elif self.rmf_target_waypoint_index is not None:  # In Unknown Lane
            self.rmf_updater.update_off_grid_position(
                rmf_3d_pos, self.rmf_target_waypoint_index
            )

            # DEBUG VARIABLES
            update_type = 2
            if update_type != self.last_update_type:
                print(f"Update Type: 2 Current Location: {rmf_3d_pos}, Target Waypoint Index: {self.rmf_target_waypoint_index}")

        # Lost or MiR Commanded
        # States: (0, 0, 0)
        else:
            self.rmf_updater.update_lost_position(
                self.rmf_map_name, rmf_3d_pos
            )

            # DEBUG VARIABLES
            update_type = 3
            if update_type != self.last_update_type:
                print(f"Update Type: 3 Current Map Name: {self.rmf_map_name}, Current Location: {rmf_3d_pos}")

        if self.next_arrival_updater:
            self.next_arrival_updater(rmf_3d_pos)

        # self.node.get_logger().info(f"Updated Position: pos: {rmf_pos} | "
        #                             f"ori: {rmf_ori}")

    def update_internal_location_trackers(self):
        """Traverses the state machine to help manage robot location."""
        state_tuple = (self.rmf_current_lane_index is not None,
                       self.rmf_current_waypoint_index is not None,
                       self.rmf_target_waypoint_index is not None)

        # In the absence of a state, treat it as paused
        if self.robot_state:
            robot_mode = self.robot_state.mode.mode
        else:
            robot_mode = RobotMode.MODE_PAUSED

        # SEMANTIC STATE INFERENCE AND ADJUSTMENT =============================
        # See docs for more information on the state transitions

        # MiR_Move: Non-RMF Commanded Move-To-Coordinate
        # (0, 1, 0) and (1, 0 ,0) --> (0, 0, 0)
        # When robot is done moving, robot will be IdleAtUnknown
        if not self.rmf_path_requested and robot_mode == RobotMode.MODE_MOVING:
            # Unset all
            self.rmf_current_lane_index = None
            self.rmf_current_waypoint_index = None
            self.rmf_target_waypoint_index = None

        # RMF_ReachedWaypoint -> IdleAtWaypoint
        # Set current to target's value, unset target and lane
        # (0, 0, 1) and (1, 0, 1) --> (0, 1, 0)
        if (state_tuple == (0, 0, 1) or state_tuple == (1, 0, 1)
                and robot_mode == RobotMode.MODE_IDLE
                and not self.rmf_path_requested):
            self.rmf_current_waypoint_index = self.rmf_target_waypoint_index
            self.rmf_target_waypoint_index = None
            self.rmf_current_lane_index = None

        # IdleAtWaypoint/Lane/Unknown -> RMF_Move
        #
        # Defined in self.follow_new_path's path_following_closure
        # and called during path following execution

    def update_internal_robot_state(self, api_response=None):
        """Update internal robot state message. Does not publish!"""

        # NOTE(CH3): You might need to use robot.mir_name depending
        # on whether you want to use the config yaml name or MiR server
        # name whereever the FleetState message is intended to be used
        robot_state = RobotState()  # Temporary msg to avoid race conditions
        robot_state.name = self.name

        # NOTE(CH3): Presuming model here means robot model, not sim model
        robot_state.model = "MiR100"

        if self.dry_run:
            self.robot_state = robot_state
            return

        try:
            if api_response is None:
                api_response = self.mir_api.status_get()

            #now_sec, now_ns = math.modf(
            #    self.node.get_clock().now().seconds_nanoseconds())
            now_sec, now_ns = self.node.get_clock().now().seconds_nanoseconds()

            # Populate Location message
            rmf_location = Location()
            rmf_location.x, rmf_location.y, rmf_location.yaw = (
                self.get_position(rmf=True, api_response=api_response)
            )

            rmf_location.level_name = self.rmf_map_name
            # self.node.get_logger().info(f'The rmf map name: {self.rmf_map_name}')
            # Populate RobotState message
            robot_state.task_id = str(self.current_task_id)
            robot_state.battery_percent = api_response['battery_percentage']

            robot_state.location = rmf_location
            robot_state.path = self.rmf_robot_state_path_locations
            robot_state.location.t.sec = now_sec
            robot_state.location.t.nanosec = now_ns

            if api_response['mission_text'].startswith('Charging'):  # Charging
                robot_state.mode.mode = RobotMode.MODE_CHARGING
                self.mir_state = MiRState.READY
            elif api_response['state_id'] == MiRState.PAUSE:  # Paused/Pre-empted
                self.pause()
                robot_state.mode.mode = RobotMode.MODE_PAUSED
                self.mir_state = MiRState.PAUSE
            elif (api_response['state_id'] == MiRState.EXECUTING  # Moving
                  and not api_response['mission_text'].startswith('Charging')):
                self.resume()
                robot_state.mode.mode = RobotMode.MODE_MOVING
                self.mir_state = MiRState.EXECUTING
            elif api_response['state_id'] == MiRState.READY:  # Idle/Moved
                self.resume()
                robot_state.mode.mode = RobotMode.MODE_IDLE
                self.mir_state = MiRState.READY

            if self.rmf_docking_requested:
                if self.rmf_docking_executed:  # Docked
                    if api_response['state_id'] == MiRState.READY:
                        robot_state.mode.mode = RobotMode.MODE_IDLE
                    else:  # Docking
                        robot_state.mode.mode = RobotMode.MODE_DOCKING

            # Update internal RobotState
            self.robot_state = robot_state

            self.last_robot_state_update = (
                self.node.get_clock().now().nanoseconds / 1e9
            )
        except Exception as e:
            self.node.get_logger().warn(f'Exception: {e}')

    ##########################################################################
    # USEFUL METHODS TO BE OVERLOADED IF NECESSARY
    ##########################################################################
    def update_mir_map(self, waypoints):
        # FIXME(koonpeng): When exiting from a lift, RMF may instruct the robot to go to a
        # temporary waypoint with no graph index. There is no known way to find the
        # level for this waypoint. This uses a (possibly) hacky solution by looking for the
        # first waypoint with a graph index.
        first_non_none_wp = next(x for x in waypoints if x.graph_index is not None)
        wp_map_name = self.rmf_graph.get_waypoint(first_non_none_wp.graph_index).map_name
        if wp_map_name != self.rmf_map_name:
            self.node.get_logger().info(f'Changing map to {wp_map_name}')
            map_id = self.rmf_to_mir_maps.get(wp_map_name)
            if not map_id:
                self.node.get_logger().info(f'Failed to change map (cannot find corresponding MiR map for {wp_map_name})')
                exit(1)

            # tell MiR the new robot location
            # FIXME(koonpeng): This only works if the MiR maps for each levels are aligned.
            # A proper fix would require us to know the initial robot position on the new
            # map, which RMF doesn't seem to provide. The first waypoint after a map change
            # is the temp lift exit waypoint. Even if we look at the last waypoint of the previous
            # path, we can't find the "connected" waypoint on the new map as vertex properties
            # are not exposed to the python API. Fiducials are also not exposed.
            new_pos = self.transforms[wp_map_name]['rmf_to_mir'].transform(
                (self.robot_state.location.x, self.robot_state.location.y)
            )
            ori = math.degrees(self.get_position(rmf=True)[2] + self.transforms[wp_map_name]['rmf_to_mir'].get_rotation())
            # adapted from https://stackoverflow.com/questions/2320986/easy-way-to-keeping-angles-between-179-and-180-degrees
            ori = ori % 360
            ori = (ori + 360) % 360
            if (ori > 180):
                ori -= 360

            if self.mir_map_switch_mission is not None:
                mission_actions = self.mir_api.missions_mission_id_actions_get(
                    self.mir_missions[self.mir_map_switch_mission]['guid'])
                mission_params = None
                for d in mission_actions:
                    if 'action_type' in d and d['action_type'] == 'switch_map':
                        mission_params = d['parameters']
                        break
                current_map_lift_marker_name = self.mir_elevator_positions[wp_map_name]
                for p in mission_params:
                    if 'input_name' in p and p['input_name'] == 'map_elevator_position':
                        p['value'] = self.mir_positions[current_map_lift_marker_name]['guid']
                        break
                self.queue_mission_by_name(self.mir_map_switch_mission, mission_params)
            else:
                # TODO(XY): check that this updates the mir robot's internal map properly
                self.mir_api.status_put({
                    'map_id': map_id,
                    'position': {
                        'x': new_pos[0],
                        'y': new_pos[1],
                        'orientation': ori,
                    }
                })
                self.mir_api.mission_queue_post(self.mir_missions[self.mir_localize_mission]['guid'])

            self.rmf_map_name = wp_map_name
    
    def get_transformation(self, key, pos, map_name=None):
        """Returns the transformed pose and orientation for the current
           map or a specified map given a dictionary key (direction of
           transformation)"""
        new_pos = pos
        new_ori = 0.0

        # If map is specified, check that it exists
        if map_name is not None and map_name not in self.transforms:
            print(f'Map [{map_name}] not found in fleet config.yaml, returning'
                  f' original pose')
            return new_pos, new_ori
        # If map not specified, use current rmf_map_name
        elif map_name is None:
            map_name = self.rmf_map_name

        if key not in self.transforms[map_name]:
            print(f'Direction of transformation not found in fleet config.yaml'
                  f', returning original pose')
            return new_pos, new_ori

        new_pos = self.transforms[map_name][key].transform(pos[0], pos[1])
        new_ori = self.transforms[map_name][key].get_rotation()
        return new_pos, new_ori

    def rmf_to_mir_pose(self, rmf_location):
        assert len(rmf_location) > 1
        mir_goal_pose = self.transforms[self.rmf_map_name]['rmf_to_mir'].transform(
            [
                rmf_location[0],
                rmf_location[1]
            ]
        )
        rmf_yaw = 0.0
        if len(rmf_location) > 2:
            rmf_yaw = rmf_location[2]

        mir_ori_rad = rmf_yaw + \
            self.transforms[self.rmf_map_name]['rmf_to_mir'].get_rotation()
        mir_ori = math.degrees(mir_ori_rad % (2*math.pi))

        if mir_ori > 180.0:
            mir_ori -= 360.0
        elif mir_ori <= -180.0:
            mir_ori += 360.0

        mir_location = MiRLocation(
            x=mir_goal_pose[0],
            y=mir_goal_pose[1],
            yaw=mir_ori
        )
        return mir_location

    def queue_mission_by_name(self, mission_name, mission_params=None):
        # missions = self.mir_api.missions_get()
        mir_mission = self.mir_missions.get(mission_name)
        # for m in missions:
        #     if m['name'] == mission_name:
        #         mission_guid = m['guid']
        #         break
        if mir_mission is None:
            return None
        mission_guid = mir_mission['guid']

        mission_description = None
        if mission_params:
            mission_description = {
                "mission_id": mission_guid,
                "message": "string",
                "parameters": mission_params,
                "priority": 0,
                "description": "string"}
            # self.node.get_logger().info(f'Mission name: {mission_name}')
            # self.node.get_logger().info(f'Mission params: {mission_params}')

        response = self.mir_api.mission_queue_post(mission_guid, mission_description)
        # self.node.get_logger().info(f'Queue mission response: {response}')
        if response is None:
            return None
        mission_queue_id = response['id']
        return mission_queue_id

    def mission_completed(self, mission_queue_id):
        mission_status = self.mir_api.mission_queue_id_get(mission_queue_id)
        if 'finished' in mission_status and mission_status['finished'] is not None:
            return True
        # if 'state' in mission_status and mission_status['state'] == 'Done':
        #     return True
        return False

    ##########################################################################
    # INTERNAL UPDATE LOOP
    ##########################################################################

    def execute_updates(self, api_response=None):
        if api_response is None:
            api_response = self.mir_api.status_get()

        self.update_internal_robot_state(api_response=api_response)
        self.update_internal_location_trackers()
        self.update_position(api_response=api_response)

        if (self.action):
            self.check_perform_action()
        if (self.pickup):
            self.check_pickup()
        if (self.dropoff):
            self.check_dropoff()

        self.state_update_timer.reset()


    def lock_and_execute_updates(self):
        with self._update_mutex:
            self.execute_updates()


    def get_map_name(self, graph_index):
        self.node.get_logger().info(str(self.rmf_graph.get_waypoint(graph_index)))
        return self.rmf_graph.get_waypoint(graph_index).map_name

    ##########################################################################
    # DELIVERY AND ACTION CALLBACKS
    ##########################################################################

    def dispenser_request_cb(self, msg: DispenserRequest):
        if msg.target_guid is None or msg.request_guid is None or len(msg.items) < 1:
            return
        if self.pickup is not None:
            return
        # Check if robot's latch is open
        value = self.mir_api.read_plc(self.latch_plc_id)['value']
        if int(value) == 1:
            # Latch is open, unable to perform pickup
            self.node.get_logger().info(f'[Dispenser Request] Cart latch is open, unable to perform pickup')
            return

        cart_number = msg.items[0].type_guid # We only have 1 item guid - cart number
        self.node.get_logger().info(f'New pickup requested for cart [{cart_number}]')

        # We need to clear the missions queued (rmf_move) first
        self.node.get_logger().info(f'Clearing any existing missions...')
        self.mir_api.mission_queue_delete()

        handler = msg.target_guid
        self.node.get_logger().info(f'Currently at dispenser [{handler}]')
        self.pickup = Pickup(
            state=PickupState.AT_PICKUP, # We are already at pickup point when DispenserRequest is published
            hunt_type=None,
            pickup_zone=None,
            pickup_points=[handler],
            cart_rfid=cart_number,
            execution=None,
            mission_start_time=None,
            mission_queue_id=None,
            alert=None,
            request_guid=msg.request_guid)
        self.node.get_logger().info(f'Creating Pickup object for cart [{cart_number}]')

    def ingestor_request_cb(self, msg: IngestorRequest):
        if msg.request_guid is None:
            return
        if self.dropoff is not None:
            return
        # Check if robot's latch is closed
        value = self.mir_api.read_plc(self.unlatch_plc_id)['value']
        if int(value) == 1:
            # Latch is closed, unable to perform dropoff
            self.node.get_logger().info(f'Cart latch is closed, unable to perform dropoff')
            return

        self.node.get_logger().info(f'New dropoff requested!')
        self.dropoff = Dropoff(
            execution=None,
            mission_queue_id=None)

        result = IngestorResult()
        result.time.sec = msg.time.sec + 1
        result.request_guid = msg.request_guid
        result.status = IngestorResult.SUCCESS
        self.ingestor_result_pub.publish(result)

    def cart_hunt(self, execution, hunt_type, cart_rfid, pickup_zone):
        if self.pickup is not None:
            self.node.get_logger().info(f'There is an ongoing pickup in progress, please try '
                                        f'to submit this action at a later time. Ignoring...')
            execution.finished()
            return

        # Check if robot's latch is open
        value = self.mir_api.read_plc(self.latch_plc_id)['value']
        if int(value) == 1:
            # Latch is open, unable to perform pickup
            self.node.get_logger().info(f'Cart latch is open, unable to perform pickup')
            return

        pickup_points = []
        zone_lots = self.zone_waypoints[pickup_zone]
        # For sequential hunting, we only have one pickup point, which is
        # the next lot from the last dispatched lot
        if hunt_type == 'delivery_sequential_lot_pickup':
            dispatched_idx = 0 # default - for new zones and zones that reached the last lot
            if pickup_zone in self.last_dispatched_lot:
                last_lot_idx = self.last_dispatched_lot[pickup_zone]
                if last_lot_idx < len(zone_lots) - 1:
                    # If not last lot, set as next lot instead
                    dispatched_idx = last_lot_idx + 1
            self.last_dispatched_lot[pickup_zone] = dispatched_idx
            pickup_pt = zone_lots[dispatched_idx]
            pickup_points.append(pickup_pt)
        # For area hunting, we follow the standard list of pickup points
        elif hunt_type == 'delivery_area_pickup':
            pickup_points = copy.deepcopy(zone_lots)

        self.node.get_logger().info(f'New pickup requested for cart [{cart_rfid}]')
        self.pickup = Pickup(
            state=PickupState.PICKUP_ALLOCATED,
            hunt_type=hunt_type,
            pickup_zone=pickup_zone,
            pickup_points=pickup_points,
            cart_rfid=cart_rfid,
            execution=execution,
            mission_start_time=None,
            mission_queue_id=None,
            alert=None,
            request_guid=None)
        return

    def check_pickup(self):
        # If this is a PerformAction pickup, check that the action is underway and valid
        if self.pickup.execution is not None:
            if not self.pickup.execution.okay():
                self.node.get_logger().info(f'[{self.pickup.hunt_type}] action is killed/canceled')
                self.pickup = None
                return

        # Start state machine check
        self.node.get_logger().info(f'PickupState: {self.pickup.state.name}')
        match self.pickup.state:
            case PickupState.INITAL_STATE:
                # Allocate pickup point
                pass
            case PickupState.PICKUP_ALLOCATED:
                # Move to first pickup point on the list
                pickup_point = self.pickup.pickup_points[0]
                self.node.get_logger().info(f'Pickup point: {pickup_point}')
                # Find mir location of this pickup point
                rmf_pickup_pose = self.rmf_graph.find_waypoint(pickup_point).location
                mir_pickup_pose = self.rmf_to_mir_pose(rmf_pickup_pose)
                # Queue move mision and save the mission_queue_id
                self.pickup.mission_queue_id = self.queue_rmf_move_coordinate_mission(mir_pickup_pose)
                self.pickup.state = PickupState.MOVE_REQUESTED
                self.execute_updates()
            case PickupState.MOVE_REQUESTED:
                # Make sure that there is an rmf_move mission issued
                if self.pickup.mission_queue_id is None:
                    self.node.get_logger().info(f'No mission queue ID stored for this pickup mission! Returning to PICKUP_ALLOCATED state.')
                    self.pickup.state = PickupState.PICKUP_ALLOCATED
                    return
                # Check if we have arrived at pickup point
                if self.mission_completed(self.pickup.mission_queue_id):
                    self.pickup.mission_queue_id = None
                    self.pickup.state = PickupState.AT_PICKUP
            case PickupState.AT_PICKUP:
                # Send rmf_pickup_cart mission
                assert self.mir_pickup_mission is not None
                mission_actions = self.mir_api.missions_mission_id_actions_get(
                    self.mir_missions[self.mir_pickup_mission]['guid'])
                mission_params = None
                for d in mission_actions:
                    if 'action_type' in d and d['action_type'] == 'load_mission':
                        mission_params = d['parameters']
                        break
                current_wp_name = self.pickup.pickup_points[0]
                cart_marker_name = self.waypoint_to_marker[current_wp_name]
                for p in mission_params:
                    if 'input_name' in p and p['input_name'] == 'cart_marker':
                        p['value'] = self.mir_positions[cart_marker_name]['guid']
                        # Let's only include this mission param to avoid error
                        mission_params = [p]
                        break
                mission_queue_id = self.queue_mission_by_name(self.mir_pickup_mission, mission_params)
                if not mission_queue_id:
                    error_str = f'Mission {self.mir_pickup_mission} not supported, ignoring'
                    self.node.get_logger().error(error_str)
                    return
                self.node.get_logger().info(f'Mission {self.mir_pickup_mission} added to queue.')
                self.pickup.mission_queue_id = mission_queue_id
                self.pickup.state = PickupState.MISSION_REQUESTED
                self.node.get_logger().info(f'Pickup mission requested with mission queue id {mission_queue_id}')
            case PickupState.MISSION_REQUESTED:
                # Make sure that there is an rmf_pickup_cart mission issued
                if self.pickup.mission_queue_id is None:
                    self.node.get_logger().info(f'No mission queue ID stored for this pickup mission! Returning to AT_PICKUP state.')
                    self.pickup.state = PickupState.AT_PICKUP
                    return
                # Check mission completed
                if self.mission_completed(self.pickup.mission_queue_id):
                    self.node.get_logger().info(f'Pickup mission {self.pickup.mission_queue_id} completed!')
                    self.pickup.mission_queue_id = None
                    self.pickup.state = PickupState.MISSION_COMPLETED
                    return

                # Mission not yet completed, we check the timeout status to decide if we need to publish any alert
                if self.pickup.mission_start_time is None:
                    self.pickup.mission_start_time = self.node.get_clock().now().nanoseconds / 1e9
                now = self.node.get_clock().now().nanoseconds / 1e9
                seconds_passed = now - self.pickup.mission_start_time
                # Publish update every 10 seconds just to monitor
                if round(seconds_passed)%10 == 0:
                    self.node.get_logger().info(f'{seconds_passed} seconds have passed since pickup mission requested.')
                # Mission timeout, cart not found
                if seconds_passed > self.search_timeout:
                    # Mark mission as completed, but we'll know that cart is missing since RFID read is 0
                    self.pickup.state = PickupState.MISSION_COMPLETED
                    # # If this is A to B or sequential pickup, publish warning alert
                    # if self.pickup.hunt_type is None or self.pickup.hunt_type == 'delivery_sequential_lot_pickup':
                    #     self.node.get_logger().info(f'Pickup mission search timeout, publishing warning alert')
                    #     self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.WARNING, None)
                    #     self.pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                    # # If this is area pickup
                    # elif self.pickup.hunt_type == 'delivery_area_pickup':
                    #     # If there are more lots left, reset pickup state
                    #     self.pickup.pickup_points.pop(0)
                    #     if len(self.pickup.pickup_points) > 0:
                    #         # Cancel the current mission first
                    #         self.mir_api.mission_queue_id_delete(self.pickup.mission_queue_id)
                    #         # Reset mir state
                    #         self.mir_api.status_put(state_id=MiRState.READY, clear_error=True)
                    #         self.node.get_logger().info(f'[Area Hunt] No cart detected, checking next lot...')
                    #         self.pickup.state = PickupState.PICKUP_ALLOCATED
                    #         self.pickup.mission_queue_id = None
                    #         self.pickup.mission_start_time = None
                    #     # If no more lots left, task failed, send error alert and cancel task
                    #     else:
                    #         self.node.get_logger().info(f'Area Hunting task failed, publishing error alert and canceling task')
                    #         self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.ERROR, None)
                    #         self.pickup.state = PickupState.CANCEL_TASK
                return
            case PickupState.MISSION_COMPLETED:
                # We are done picking up! Now we check if the RFID is correct
                current_id = self.mir_api.read_plc(self.rfid_plc_id)['value']
                current_id = str(int(current_id))
                # ------------------------------------------------------------
                # TODO(XY): FOR TESTING WITHOUT RFID TAGS ONLY
                # This should be an impossible scenario, but add it in just in case
                # If there are no carts, the pickup mission wouldn't succeed
                # ------------------------------------------------------------
                if current_id == self.pickup.cart_rfid:
                    self.pickup.state = PickupState.PICKUP_SUCCESS
                    return
                # TODO If cart is missing
                elif current_id == '0':
                    self.node.get_logger().info(f'Cart cannot be found!')
                    # ------------------------------------------------
                    # If this is A to B or sequential pickup, publish warning alert
                    if self.pickup.hunt_type is None or self.pickup.hunt_type == 'delivery_sequential_lot_pickup':
                        self.node.get_logger().info(f'Pickup mission search timeout, publishing warning alert')
                        self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.WARNING, None)
                        self.pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                    # If this is area pickup
                    elif self.pickup.hunt_type == 'delivery_area_pickup':
                        # If there are more lots left, reset pickup state
                        self.pickup.pickup_points.pop(0)
                        if len(self.pickup.pickup_points) > 0:
                            # Cancel the current mission first
                            self.mir_api.mission_queue_id_delete(self.pickup.mission_queue_id)
                            # Reset mir state
                            self.mir_api.status_put(state_id=MiRState.READY, clear_error=True)
                            self.node.get_logger().info(f'[Area Hunt] No cart detected, checking next lot...')
                            self.pickup.state = PickupState.PICKUP_ALLOCATED
                            self.pickup.mission_queue_id = None
                            self.pickup.mission_start_time = None
                        # If no more lots left, task failed, send error alert and cancel task
                        else:
                            self.node.get_logger().info(f'Area Hunting task failed, publishing error alert and canceling task')
                            self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.ERROR, None)
                            self.pickup.state = PickupState.CANCEL_TASK
                    # ------------------------------------------------
                    return
                # If wrong RFID
                self.node.get_logger().info(
                    f'Wrong cart in pickup lot, detected [{current_id}] instead '
                    f'of target RFID [{self.pickup.cart_rfid}]')
                self.pickup.mission_queue_id = None # Use this to signal that cart is picked up successfully
                if self.pickup.hunt_type is None or self.pickup.hunt_type == 'delivery_sequential_lot_pickup':
                    # Publish warning alert
                    self.node.get_logger().info(f'Wrong cart found, publishing warning alert to RMF Web')
                    self.pickup.alert =self.publish_alert(AlertCategory.WRONG, AlertTier.WARNING, current_id)
                    self.pickup.state = PickupState.WARNING_ALERT_PUBLISHED
                # If it's area hunt, further check
                elif self.pickup.hunt_type == 'delivery_area_pickup':
                    # If there are more lots left, reset pickup state
                    self.pickup.pickup_points.pop(0)
                    if len(self.pickup.pickup_points) > 0:
                        self.node.get_logger().info(f'[Area Hunt] Wrong cart detected, checking next lot...')
                        self.pickup.state = PickupState.PICKUP_ALLOCATED
                        self.pickup.mission_queue_id = None
                    # If no more lots left, task failed, send error alert and cancel task
                    else:
                        self.node.get_logger().info(f'Area Hunting task failed, publishing error alert and canceling task')
                        self.pickup.alert = self.publish_alert(AlertCategory.MISSING, AlertTier.ERROR, None)
                        self.pickup.state = PickupState.CANCEL_TASK
                    return
            case PickupState.WARNING_ALERT_PUBLISHED:
                if self.pickup.alert is None:
                    return
                if self.pickup.mission_start_time is None:
                    return
                # Check if time exceeded wait timeout, if yes we publish an error alert
                now = self.node.get_clock().now().nanoseconds / 1e9
                seconds_passed = now - self.pickup.mission_start_time
                if seconds_passed > self.wait_timeout:
                    self.node.get_logger().info(f'No user responded to warning alert, publishing error alert instead')
                    alert_category = self.pickup.alert['category']
                    self.pickup.alert = self.publish_alert(alert_category, AlertTier.ERROR, None)
                    self.pickup.state = PickupState.CANCEL_TASK
                    return
                # If not exceeded wait timeout, poll RMF web to check on user response
                alert_id = self.pickup.alert['id']
                user_action = self.web_api.get_alert_action(alert_id)
                wrong_cart = self.pickup.alert['category'] == 'wrong'
                missing_cart = self.pickup.alert['category'] == 'missing'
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
                    # We cancel the task from our end
                    self.pickup.state = PickupState.CANCEL_TASK
                elif user_action == 'override' and wrong_cart:
                    # Continue delivery with the mismatched cart, mark pickup as completed
                    if self.pickup.execution is not None:
                        self.pickup.execution.finished()
                    self.node.get_logger().info(f'Received OVERRIDE action from user, proceeding to deliver mismatched cart.')
                    self.pickup.state = PickupState.PICKUP_SUCCESS
                    return
                elif user_action == 'resume':
                    self.node.get_logger().info(f'Received RESUME action from user, attempting delivery again...')
                    # TODO(XY): still not clearing???
                    self.mir_api.clear_error()
                    self.mir_api.status_put(state_id=MiRState.READY)
                    self.node.get_logger().info(f'Set MiRState to READY')
                    if wrong_cart:
                        self.pickup.state = PickupState.PICKUP_SUCCESS
                    elif missing_cart:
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
                self.mir_api.status_put(state_id=MiRState.READY, clear_error=True)
                # If error comes from wrong RFID, we need to send a dropoff mission first
                if self.pickup.mission_queue_id is None:
                    self.node.get_logger().info(f'Dropping off cart with wrong RFID')
                    self.dropoff = Dropoff(None, None)
                    self.pickup.mission_queue_id = None

                result = DispenserResult()
                # result.time.sec = self.node.get_clock().now().seconds()
                result.request_guid = self.pickup.request_guid
                result.status = DispenserResult.FAILED
                self.dispenser_result_pub.publish(result)

                # Cancel task
                self.cancel_task(self.task_id)
                # Complete action
                if self.pickup.execution is not None:
                    self.pickup.execution.finished()
                # Reset pickup
                self.pickup = None
            case PickupState.PICKUP_SUCCESS:
                # Correct ID, we can end the delivery now
                # Acknowledge dispenser request
                result = DispenserResult()
                result.time.sec = 1
                result.request_guid = self.pickup.request_guid
                result.status = DispenserResult.SUCCESS
                self.dispenser_result_pub.publish(result)
                # If this is a PerformAction, we end the action
                if self.pickup.execution is not None:
                    self.pickup.execution.finished()
                self.node.get_logger().info(f'Successfully received cart, ending mission.')
                self.pickup = None
                return

    def check_dropoff(self):
        # No mission queued yet
        if self.dropoff.mission_queue_id is None:
            assert self.mir_dropoff_mission is not None
            mission_queue_id = self.queue_mission_by_name(self.mir_dropoff_mission)
            if not mission_queue_id:
                error_str = f'Mission {self.mir_dropoff_mission} not supported, ignoring'
                self.node.get_logger().error(error_str)
                return
            self.node.get_logger().info(f'Mission {self.mir_dropoff_mission} added to queue.')
            self.dropoff.mission_queue_id = mission_queue_id
            self.node.get_logger().info(f'Dropoff mission requested with mission queue id {mission_queue_id}')

        # Mission queued, check completion
        else:
            if self.mission_completed(self.dropoff.mission_queue_id):
                self.node.get_logger().info(f'Dropoff mission completed!')
                self.dropoff = None
            else:
                self.node.get_logger().info(f'Dropoff mission in progress...')

    def publish_alert(self,
                      category: AlertCategory,
                      tier: AlertTier,
                      detected_cart: str | None):

        goal_cart = self.pickup.cart_rfid
        pickup_type = self.pickup.hunt_type
        pickup_lot = self.pickup.pickup_points[0]
        pickup_zone = self.pickup.pickup_zone

        pickup_place = ''
        delivery_type = ''
        if pickup_type is None:
            delivery_type = 'an A to B'
            pickup_place = f'Lot [{pickup_lot}]'
        elif pickup_type == 'delivery_sequential_lot_pickup':
            delivery_type = 'a Sequential'
            pickup_place = f'Lot [{pickup_lot}]'
        elif pickup_type == 'delivery_area_pickup':
            delivery_type = 'an Area'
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

        alert = self.web_api.post_alert(category, tier, self.task_id, msg)
        return alert

    def cancel_task(self, task_id):
        self.node.get_logger().info(f'--------> Called cancel task!')
        def _on_cancel():
            self.node.get_logger().info(f'Found task [{task_id}], cancelling...')
        # TODO(XY): Use Easy API when updated: self.update_handle.more().cancel_task()
        self.rmf_updater.cancel_task(task_id, _on_cancel())

    def fleet_states_cb(self, msg: FleetState):
        for robot in msg.robots:
            if robot.name == self.name:
                self.task_id = robot.task_id
                return
