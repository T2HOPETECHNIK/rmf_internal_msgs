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

import requests
from datetime import datetime
import pytz
from .PuduRmfUtils import PuduRmfUtils

'''
    The RobotAPI class is a wrapper for API calls to the robot. Here users
    are expected to fill up the implementations of functions which will be used
    by the RobotCommandHandle. For example, if your robot has a REST API, you
    will need to make http request calls to the appropriate endpoints within
    these functions.
'''


class RobotAPI:
    # The constructor below accepts parameters typically required to submit
    # http requests. Users should modify the constructor as per the
    # requirements of their robot's API
    def __init__(self, env_path, topic_prefix=None):
        self.connected = False
        self.robot_rmf_utils = PuduRmfUtils(env_path, topic_prefix=topic_prefix)
        # Test connectivity
        connected = self.check_connection()
        if connected:
            print("Successfully able to query API server")
            self.connected = True
        else:
            print("Unable to query API server")

    def getCurrentTime(self):
        # helper function
        # returns the current datetime
        return datetime.now(pytz.timezone('Asia/Singapore'))

    def check_connection(self):
        ''' Return True if connection to the robot API server is successful'''
        # ------------------------ #
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        return self.robot_rmf_utils.checkConnection()

    def position(self, robot_name:str): # TODO: changed signature
        ''' Return [x, y, theta] expressed in the robot's coordinate frame or
            None if any errors are encountered'''
        # ------------------------ #
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        try:
            return [self.robot_rmf_utils.x, self.robot_rmf_utils.y, self.robot_rmf_utils.angle]
        except:
            print("There is a problem with getting the robot position, sending previous location")
            return [self.robot_rmf_utils.x, self.robot_rmf_utils.y, self.robot_rmf_utils.angle]

    def navigate(self, name: str, location_name, map_name: str, current_map_name: str): # TODO: changed signature
        ''' Request the robot to navigate to pose:[x,y,theta] where x, y and
            and theta are in the robot's coordinate convention. This function
            should return True if the robot has accepted the request,
            else False'''
        try:
            print(f'navigate: {name} -> {location_name} (map={map_name})')
            # If robot is already at this location and reported arrival, treat it
            # as accepted/completed and avoid re-sending a duplicate goto.
            if (
                self.robot_rmf_utils.navigation_location == location_name
                and self.robot_rmf_utils.robotArrived()
            ):
                print(f"navigate: already at {location_name}, skipping duplicate goto")
                return True

            # Always send the goto command. The old prev_navigation_location
            # early-return caused navigation_completed() to return True before
            # the robot physically arrived, making the fleet adapter issue the
            # next goto while the robot was still mid-travel — causing diagonal
            # path shortcuts through walls and the robot getting stuck.
            self.robot_rmf_utils.goToLocation(location_name)
            return True
        except Exception as e:
            print(f"Failed to navigate: {e}")
            return False

    def start_process(self, name: str, process): # TODO: changed signature
        ''' Request the robot to begin a process. This is specific to the robot
            and the use case. For example, load/unload a cart for Deliverybot
            or begin cleaning a zone for a cleaning robot.
            Return True if the robot has accepted the request, else False'''
        # ------------------------ # 
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        raise NotImplementedError

    def stop(self): #todo: changed signature
        ''' Command the robot to stop.
            Return True if robot has successfully stopped. Else False'''
        # ------------------------ #
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        try:
            self.robot_rmf_utils.stopGoTo()
            return True
        except Exception as e:
            print("There was a problem stopping the robot from going to location")
            print(e)
            return False

    def navigation_remaining_duration(self, pose):
        ''' Return the number of seconds remaining for the robot to reach its
            destination'''
        # ------------------------ #
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        # TODO: construct a time estimate table and sum the paths from IN_PROGRESS onwards
        print(pose)
        if pose is None:
            # Robot has no target to go to, and we treat as completed, so the estimate is trivial
            return 0
        return self.robot_rmf_utils.getEstimateTime(pose)

    def navigation_completed(self, location_name):
        ''' Return True if the robot has successfully completed its previous
            navigation request. Else False.'''
        try:
            # Only declare arrival when the robot actually reports Arrive/Success
            # for this specific location. Do NOT use prev_navigation_location as
            # a shortcut — that caused the adapter to advance to the next waypoint
            # before the robot physically arrived, producing diagonal path cuts
            # through walls and leaving the robot stuck mid-corridor.
            arrived = (
                self.robot_rmf_utils.robotArrived()
                and self.robot_rmf_utils.navigation_location == location_name
            )
            print(
                f"navigation_completed({location_name!r}): "
                f"status={self.robot_rmf_utils.navigation_status}, "
                f"loc={self.robot_rmf_utils.navigation_location}, "
                f"arrived={arrived}"
            )
            return arrived
        except Exception as e:
            print(f"navigation_completed error: {e}")
            return False

    def process_completed(self, robot_mac: str, device_id: str):
        ''' Return True if the robot has successfully completed its previous
            process request. Else False.'''
        # ------------------------ #
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        return NotImplementedError

    def battery_soc(self, robot_mac: str):
        ''' Return the state of charge of the robot as a value between 0.0
            and 1.0. Else return None if any errors are encountered'''
        # ------------------------ #
        # IMPLEMENT YOUR CODE HERE #
        # ------------------------ #
        try:
            return self.robot_rmf_utils.battery_status / 100.0
        except:
            print("There is an error when trying to read robot power")
        return None
