# Copyright 2021 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from rclpy.duration import Duration

import rmf_adapter as adpt
import rmf_adapter.plan as plan
import rmf_adapter.schedule as schedule

from rmf_fleet_msgs.msg import DockSummary

import numpy as np

import threading
import math
import copy
import enum
import time

from datetime import timedelta


# States for RobotCommandHandle's state machine used when guiding robot along
# a new path
class RobotState(enum.IntEnum):
    IDLE = 0
    WAITING = 1
    MOVING = 2


class RobotCommandHandle(adpt.RobotCommandHandle):
    def __init__(self,
                 name,
                 fleet_name,
                 config,
                 node,
                 graph,
                 vehicle_traits,
                 transforms,
                 map_name,
                 start,
                 position,
                 charger_waypoint,
                 update_frequency,
                 adapter,
                 api):
        adpt.RobotCommandHandle.__init__(self)
        self.name = name
        self.fleet_name = fleet_name
        self.config = config
        self.node = node
        self.graph = graph
        self.vehicle_traits = vehicle_traits
        self.transforms = transforms
        self.map_name = map_name
        # Get the index of the charger waypoint
        waypoint = self.graph.find_waypoint(charger_waypoint)
        assert waypoint, f"Charger waypoint {charger_waypoint} \
          does not exist in the navigation graph"
        self.charger_waypoint_index = waypoint.index
        self.charger_is_set = False
        self.update_frequency = update_frequency
        self.update_handle = None  # RobotUpdateHandle
        self.battery_soc = 1.0
        self.api = api
        self.position = position  # (x,y,theta) in RMF coordinates (meters, radians)
        self.initialized = False
        self.state = RobotState.IDLE
        self.dock_name = ""
        self.adapter = adapter

        self.requested_waypoints = []  # RMF Plan waypoints
        self.remaining_waypoints = []
        self.path_finished_callback = None
        self.next_arrival_estimator = None
        self.path_index = 0
        self.docking_finished_callback = None

        # RMF location trackers
        self.last_known_lane_index = None
        self.last_known_waypoint_index = None
        # if robot is waiting at a waypoint. This is a Graph::Waypoint index
        self.on_waypoint = None
        # if robot is travelling on a lane. This is a Graph::Lane index
        self.on_lane = None
        self.target_waypoint = None  # this is a Plan::Waypoint
        # The graph index of the waypoint the robot is currently docking into
        self.dock_waypoint_index = None

        # Threading variables
        self._lock = threading.Lock()
        self._follow_path_thread = None
        self._quit_path_event = threading.Event()
        self._dock_thread = None
        self._quit_dock_event = threading.Event()

        self.node.get_logger().info(
            f"The robot is starting at: [{self.position[0]:.2f}, "
            f"{self.position[1]:.2f}, {self.position[2]:.2f}]")

        # Update tracking variables
        if start.lane is not None:  # If the robot is on a lane
            self.last_known_lane_index = start.lane
            self.on_lane = start.lane
            self.last_known_waypoint_index = start.waypoint
        else:  # Otherwise, the robot is on a waypoint
            self.last_known_waypoint_index = start.waypoint
            self.on_waypoint = start.waypoint

        self.state_update_timer = self.node.create_timer(
            1.0 / self.update_frequency,
            self.update)

        self.initialized = True

    def sleep_for(self, seconds):
        goal_time =\
          self.node.get_clock().now() + Duration(nanoseconds=1e9*seconds)
        while (self.node.get_clock().now() <= goal_time):
            time.sleep(0.001)

    def clear(self):
        with self._lock:
            self.requested_waypoints = []
            self.remaining_waypoints = []
            self.path_finished_callback = None
            self.next_arrival_estimator = None
            self.docking_finished_callback = None
            self.state = RobotState.IDLE
            # Anchor the robot to the last known waypoint so update_state()
            # never falls through to update_lost_position() after a stop.
            if self.on_waypoint is None and self.last_known_waypoint_index is not None:
                self.on_waypoint = self.last_known_waypoint_index

    def stop(self):
        # Stop the robot. Tracking variables should remain unchanged.
        while True:
            self.node.get_logger().info("Requesting robot to stop...")
            if self.api.stop():
                break
            self.sleep_for(0.1)
        if self._follow_path_thread is not None:
            self._quit_path_event.set()
            if self._follow_path_thread.is_alive():
                self._follow_path_thread.join()
            self._follow_path_thread = None
            self.clear()

    def follow_new_path(
        self,
        waypoints,
        next_arrival_estimator,
        path_finished_callback):

        self.node.get_logger().info("------------------***---------------------   Received new path to follow...")
        print(f" ----- waypoints: {waypoints}")


        print(self.state)
        self.stop()
        self._quit_path_event.clear()

        
        self.remaining_waypoints = self.get_remaining_waypoints(waypoints) # (waypoints if len(waypoints) <= 1 else waypoints[0])
        assert next_arrival_estimator is not None
        assert path_finished_callback is not None
        self.next_arrival_estimator = next_arrival_estimator
        self.path_finished_callback = path_finished_callback

        def _follow_path():
            target_pose = []
            while (
                self.remaining_waypoints or
                self.state == RobotState.MOVING or
                self.state == RobotState.WAITING):
                print(f"{self.state} , remaining waypoints [{self.remaining_waypoints}]")
                # Check if we need to abort
                if self._quit_path_event.is_set():
                    self.node.get_logger().info("Aborting previously followed "
                                                "path")
                    return
                if not self.remaining_waypoints and self.state == RobotState.MOVING:
                    with self._lock:
                        self.state = RobotState.IDLE
                    continue
                # State machine
                if self.state == RobotState.IDLE:
                    # Assign the next waypoint
                    
                    self.target_waypoint = self.remaining_waypoints[0][1]
                    print(self.target_waypoint)
                    self.path_index = self.remaining_waypoints[0][0]
                    # Move robot to next waypoint
                    target_pose = self.target_waypoint.position
                    print(f"----------target pose {target_pose}-----------------")
                    [x, y] = self.transforms[self.map_name]["rmf_to_robot"].transform(
                        target_pose[:2])
                    theta = target_pose[2] + \
                        self.transforms[self.map_name]['orientation_offset']
                    # ------------------------ #
                    # IMPLEMENT YOUR CODE HERE #
                    # Ensure x, y, theta are in units that api.navigate() #
                    # ------------------------ #
                    location_name = self.target_waypoint.graph_index

                    if location_name is None:
                        self.remaining_waypoints = self.remaining_waypoints[1:]
                        # self.state = RobotState.MOVING
                        self.state = RobotState.IDLE
                    else:
                        self.node.get_logger().info("\n\n\n------------------***---------------------   Received next target waypoint from RMF Fleet Adapter: %s \n\n\n" %location_name)

                        print(f"----------waypoint location name / graph index {location_name}-----------------")

                        graph_waypoint=self.graph.get_waypoint(location_name)
                        print(f"----------graph waypoint {graph_waypoint}-----------------")

                        graph_waypoint_map = graph_waypoint.map_name
                        print(f"----------map name {graph_waypoint_map}-----------------")

                        graph_waypoint_location = graph_waypoint.location
                        print(f"----------location name {graph_waypoint_location}-----------------")

                        target_waypoint_name = graph_waypoint.waypoint_name
                        print(f"----------location name {target_waypoint_name}-----------------")

                        if target_waypoint_name is None:
                            print("no location name")
                            response = True # robot cannot go to x, y; so we ignore this point until it sends 
                                            # a point on the nav graph
                        else:
                            # there is a point on the nav graph
                            if(graph_waypoint_map != self.map_name):
                                # time_now = self.adapter.now()
                                # waypoint_wait_time = self.target_waypoint.time
                                if self.path_index is not None:
                                    self.node.get_logger().info(
                                        f"Waiting for additional 10s for map change")
                                    self.next_arrival_estimator(
                                        self.path_index, timedelta(seconds=10.0))
                                else:
                                    print("psth index is none")
                            prevMap = self.map_name
                            self.map_name = graph_waypoint_map
                            response = self.api.navigate(self.name,
                                                    target_waypoint_name,
                                                    graph_waypoint_map,
                                                    prevMap)

                        if response:
                            self.remaining_waypoints = self.remaining_waypoints[1:]
                            # Clear waypoint lock so fleet state uses live pose while moving.
                            self.on_waypoint = None
                            self.on_lane = None
                            self.state = RobotState.MOVING
                        else:
                            self.node.get_logger().info(
                                f"Robot {self.name} failed to navigate to "
                                f"[{x:.3f}, {y:.3f}, {theta:.3f}] coordinates. "
                                f"Retrying...")
                            self.sleep_for(0.1)

                elif self.state == RobotState.WAITING:
                    # Honor the RMF traffic-schedule wait at the current named
                    # waypoint. MQTT can only command "goto waypoint" (no
                    # mid-lane pause), so deconfliction happens by holding here
                    # until the scheduled departure time before issuing the next
                    # goto. While waiting, keep reporting zero remaining arrival
                    # time so the schedule does not assume we are en route.
                    self.sleep_for(0.1)
                    time_now = self.adapter.now()
                    with self._lock:
                        if self.target_waypoint is not None:
                            waypoint_wait_time = self.target_waypoint.time
                            if (waypoint_wait_time < time_now):
                                self.state = RobotState.IDLE
                            else:
                                if self.path_index is not None:
                                    self.node.get_logger().info(
                                        f"Waiting for "
                                        f"{(waypoint_wait_time - time_now).seconds}s")
                                    self.next_arrival_estimator(
                                        self.path_index, timedelta(seconds=0.0))
                        else:
                            self.state = RobotState.IDLE

                elif self.state == RobotState.MOVING:
                    self.sleep_for(0.1)
                    # Check if we have reached the target
                    with self._lock:
                        target_waypoint_name= self.graph.get_waypoint(self.target_waypoint.graph_index).waypoint_name
                        print(f"****************----     MOVING:    target_waypoint_name {self.target_waypoint.graph_index} and {target_waypoint_name}------------------************")
                        if target_waypoint_name == None:
                            print("No vertex name in nav graph, advancing position to this vertex")
                            # Advance on_waypoint so RMF plans next segment from here,
                            # not from the charger.
                            if self.target_waypoint.graph_index is not None:
                                self.on_waypoint = self.target_waypoint.graph_index
                                self.last_known_waypoint_index = self.on_waypoint
                            self.state = RobotState.IDLE
                        elif (self.api.navigation_completed(target_waypoint_name)):
                            self.node.get_logger().info(
                                f"Robot [{self.name}] has reached its target "
                                f"waypoint")
                            # Enter WAITING so the schedule-honoring hold runs
                            # before the next goto (traffic deconfliction).
                            self.state = RobotState.WAITING
                            if (self.target_waypoint.graph_index is not None):
                                print(" -----> self.target_waypoint.graph_index is not None")
                                self.on_waypoint = \
                                    self.target_waypoint.graph_index
                                print (f"-----My current on_waypoint: {self.on_waypoint}")
                                self.last_known_waypoint_index = \
                                    self.on_waypoint
                            else:
                                self.on_waypoint = None  # still on a lane
                        else:
                            # Update the lane the robot is on
                            self.node.get_logger().info("--------navigation not completed")
                            lane = self.get_current_lane()
                            if lane is not None:
                                self.on_waypoint = None
                                self.on_lane = lane
                            else:
                                self.node.get_logger().info("--------lane is not None")
                                # The robot may either be on the previous
                                # waypoint or the target one
                                if self.target_waypoint.graph_index is not \
                                    None and self.dist(self.position, target_pose) < 0.5:
                                    self.on_waypoint = self.target_waypoint.graph_index
                                    self.node.get_logger().info(f"--------self.target_waypoint.graph_index is not None {self.target_waypoint.graph_index}" )
                                elif self.last_known_waypoint_index is not \
                                    None and self.dist(
                                    self.position, self.graph.get_waypoint(
                                      self.last_known_waypoint_index).location) < 0.5:
                                    self.on_waypoint = self.last_known_waypoint_index
                                    self.node.get_logger().info("--------self.last_known_waypoint_index is not None")
                                else:
                                    self.on_lane = None  # update_off_grid()
                                    self.on_waypoint = None
                                    self.node.get_logger().info("--------go into else case")
                        # ------------------------ #
                        # IMPLEMENT YOUR CODE HERE #
                        # If your robot does not have an API to report the
                        # remaining travel duration, replace the API call
                        # below with an estimation
                        # ------------------------ #

                        # from KJ
                        # graph_index = self.target_waypoint.graph_index
                        # graph_waypoint = self.graph.get_waypoint(graph_index)
                        # wayppoint_name = graph_waypoint.key
                        # print(f"[FROM KJ]:              {graph_index}, {graph_waypoint}")
                        target_waypoint_name= self.graph.get_waypoint(self.target_waypoint.graph_index).waypoint_name
                        target_waypoint_pose = self.transforms[self.map_name]["rmf_to_robot"].transform([self.target_waypoint.position[0],self.target_waypoint.position[1]])
                        duration = self.api.navigation_remaining_duration(target_waypoint_pose)
                        duration = 0 if duration < 1e-1 else duration
                        if self.path_index is not None:
                            self.next_arrival_estimator(
                                self.path_index, timedelta(seconds=duration))
                            print("Updated estimated duration.")
                        else:
                            print ("path_index is none.")
            self.path_finished_callback()
            self.node.get_logger().info(
                f"Robot {self.name} has successfully navigated along "
                f"requested path.")
            #self.clear()

        self._follow_path_thread = threading.Thread(
            target=_follow_path)
        self._follow_path_thread.start()

    def dock(
            self,
            dock_name,
            docking_finished_callback):
        ''' Docking is very specific to each application. Hence, the user will
            need to customize this function accordingly. In this example, we
            assume the dock_name is the same as the name of the waypoints that
            the robot is trying to dock into. We then call api.start_process()
            to initiate the robot specific process. This could be to start a
            cleaning process or load/unload a cart for delivery.
        '''
        print("Calling for dock()")
        # self._quit_dock_event.clear()
        # if self._dock_thread is not None:
        #     self._dock_thread.join()

        # self.dock_name = dock_name
        # assert docking_finished_callback is not None
        # self.docking_finished_callback = docking_finished_callback

        # # Get the waypoint that the robot is trying to dock into
        # dock_waypoint = self.graph.find_waypoint(self.dock_name)
        # assert(dock_waypoint)
        # self.dock_waypoint_index = dock_waypoint.index

        # def _dock():
        #     # Request the robot to start the relevant process
        #     self.node.get_logger().info(
        #         f"Requesting robot {self.name} to dock at {self.dock_name}")
        #     self.api.start_process(self.name, self.dock_name, self.map_name)

        #     with self._lock:
        #         self.on_waypoint = None
        #         self.on_lane = None
        #     self.sleep_for(0.1)
        #     # ------------------------ #
        #     # IMPLEMENT YOUR CODE HERE #
        #     # With whatever logic you need for docking #
        #     # ------------------------ #
        #     while (not self.api.docking_completed(self.name)):
        #         # Check if we need to abort
        #         if self._quit_dock_event.is_set():
        #             self.node.get_logger().info("Aborting docking")
        #             return
        #         self.node.get_logger().info("Robot is docking...")
        #         self.sleep_for(0.1)

        #     with self._lock:
        #         self.on_waypoint = self.dock_waypoint_index
        #         self.dock_waypoint_index = None
        #         self.docking_finished_callback()
        #         self.node.get_logger().info("Docking completed")

        # self._dock_thread = threading.Thread(target=_dock)
        # self._dock_thread.start()
        return True

    def get_position(self):
        ''' This helper function returns the live position of the robot in the
        RMF coordinate frame'''
        position = self.api.position(self.name)
        if position is not None:
            x, y = self.transforms[self.map_name]['robot_to_rmf'].transform(
                [position[0], position[1]])
            theta = math.radians(position[2]) - \
                self.transforms[self.map_name]['orientation_offset']
            # ------------------------ #
            # IMPLEMENT YOUR CODE HERE #
            # Ensure x, y are in meters and theta in radians #
            # ------------------------ #
            # Wrap theta between [-pi, pi]. Else arrival estimate will
            # assume robot has to do full rotations and delay the schedule
            print(self.state)
            if theta > np.pi:
                theta = theta - (2 * np.pi)
            if theta < -np.pi:
                theta = (2 * np.pi) + theta
            return [x, y, theta]
        else:
            self.node.get_logger().error(
                "Unable to retrieve position from robot.")
            return self.position

    def get_battery_soc(self):
        battery_soc = self.api.battery_soc(self.name)
        if battery_soc is not None:
            return battery_soc
        else:
            self.node.get_logger().error(
                "Unable to retrieve battery data from robot.")
            return self.battery_soc

    def update(self):
        self.position = self.get_position()
        self.battery_soc = self.get_battery_soc()
        if self.update_handle is not None:
            self.update_state()

    def update_state(self):
        self.update_handle.update_battery_soc(self.battery_soc)
        if not self.charger_is_set:
            if ("max_delay" in self.config.keys()):
                max_delay = self.config["max_delay"]
                self.node.get_logger().info(
                    f"Setting max delay to {max_delay}s")
                self.update_handle.set_maximum_delay(max_delay)
            if (self.charger_waypoint_index < self.graph.num_waypoints):
                self.update_handle.set_charger_waypoint(
                    self.charger_waypoint_index)
            else:
                self.node.get_logger().warn(
                    "Invalid waypoint supplied for charger. "
                    "Using default nearest charger in the map")
            self.charger_is_set = True

        with self._lock:
            state = self.state
            if state == RobotState.MOVING and self.on_lane is not None:
                forward_lane = self.graph.get_lane(self.on_lane)
                entry_index = forward_lane.entry.waypoint_index
                exit_index = forward_lane.exit.waypoint_index
                reverse_lane = self.graph.lane_from(exit_index, entry_index)
                lane_indices = [self.on_lane]
                if reverse_lane is not None:
                    lane_indices.append(reverse_lane.index)
                self.update_handle.update_current_lanes(
                    self.position, lane_indices)
            else:
                merge_index = None
                if state == RobotState.MOVING and self.target_waypoint is not None:
                    merge_index = self.target_waypoint.graph_index
                elif self.on_waypoint is not None:
                    merge_index = self.on_waypoint
                elif (self.target_waypoint is not None and
                      self.target_waypoint.graph_index is not None):
                    merge_index = self.target_waypoint.graph_index
                elif self.dock_waypoint_index is not None:
                    merge_index = self.dock_waypoint_index
                elif self.last_known_waypoint_index is not None:
                    merge_index = self.last_known_waypoint_index

                if merge_index is not None:
                    self.update_handle.update_off_grid_position(
                        self.position, merge_index)
                else:
                    self.update_handle.update_lost_position(
                        self.map_name, self.position)

        # Show 'working' whenever a path-follow thread is active (covers both
        # the MOVING segments and the brief IDLE gaps between them while the
        # robot executes an RMF task).  Only report 'charging' when the robot
        # is genuinely idle at its charger waypoint.
        has_active_path = (
            self._follow_path_thread is not None
            and self._follow_path_thread.is_alive()
        )
        if self._quit_path_event.is_set():
            self.update_handle.override_status('idle')
        elif has_active_path:
            self.update_handle.override_status('working')
        elif state == RobotState.IDLE and self.on_waypoint == self.charger_waypoint_index:
            self.update_handle.override_status('charging')
        else:
            self.update_handle.override_status('idle')

    def get_current_lane(self):
        def projection(current_position,
                       target_position,
                       lane_entry,
                       lane_exit):
            px, py, _ = current_position
            p = np.array([px, py])
            t = np.array(target_position)
            entry = np.array(lane_entry)
            exit = np.array(lane_exit)
            return np.dot(p - t, exit - entry)

        if self.target_waypoint is None:
            return None
        approach_lanes = self.target_waypoint.approach_lanes
        # Spin on the spot
        if approach_lanes is None or len(approach_lanes) == 0:
            return None
        # Determine which lane the robot is currently on
        for lane_index in approach_lanes:
            lane = self.graph.get_lane(lane_index)
            p0 = self.graph.get_waypoint(lane.entry.waypoint_index).location
            p1 = self.graph.get_waypoint(lane.exit.waypoint_index).location
            p = self.position
            before_lane = projection(p, p0, p0, p1) < 0.0
            after_lane = projection(p, p1, p0, p1) >= 0.0
            if not before_lane and not after_lane:  # The robot is on this lane
                return lane_index
        return None

    def dist(self, A, B):
        ''' Euclidian distance between A(x,y) and B(x,y)'''
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)

    def get_remaining_waypoints(self, waypoints: list):
        '''
        The function returns a list where each element is a tuple of the index
        of the waypoint and the waypoint present in waypoints. This function
        may be modified if waypoints in a path need to be filtered.
        '''
        assert(len(waypoints) > 0)
        remaining_waypoints = []
        prev_graph_index = None
        first = True

        for i in range(len(waypoints)):
            wp = waypoints[i]
            graph_index = wp.graph_index

            # Skip waypoints that are exactly where we already are.
            if first:
                first = False
                if (
                    graph_index is not None
                    and self.on_waypoint is not None
                    and graph_index == self.on_waypoint
                ):
                    prev_graph_index = graph_index
                    continue

            # Deduplicate consecutive identical graph waypoints. These can be
            # produced by planner transitions around mutex checkpoints and may
            # trigger duplicate goto/arrival cycles that destabilize the adapter.
            if (
                graph_index is not None
                and prev_graph_index is not None
                and graph_index == prev_graph_index
            ):
                continue

            remaining_waypoints.append((i, wp))
            if graph_index is not None:
                prev_graph_index = graph_index
        return remaining_waypoints
