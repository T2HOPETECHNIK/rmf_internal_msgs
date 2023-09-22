import requests
import json
from urllib.error import HTTPError


__all__ = [
    "MirAPI"
]


class MirAPI:
    def __init__(self, prefix, headers, timeout=10.0, debug=False):
        #HTTP connection
        self.prefix =  prefix
        self.debug = False
        self.headers = headers
        self.timeout = timeout
        self.connected = False

        # Test connectivity
        try:
            response = requests.get(self.prefix + 'wifi/connections', headers=self.headers, timeout=self.timeout, verify=False)
            self.connected = True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Retrieves the current status of the robot
    # Required for obtaining information (robot pose, battery, etc.)
    # ------------------------------------------------------------------------
    def status_get(self):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + f'status', headers=self.headers, timeout=self.timeout, verify=False)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Retrieves a list of missions stored in the robot
    # Required for queueing missions easily
    # ------------------------------------------------------------------------
    def missions_get(self):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'missions', headers=self.headers, timeout=self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Checks all the relevant marker positions stored in the MiR map
    # Used retrieve the name and GUID of cart, lift and robot waypoints.
    # Needed to fill in as mission parameters.
    # ------------------------------------------------------------------------
    def positions_get(self):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'positions' , headers=self.headers, timeout=self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Checks the mission status given the mission queue ID
    # Used to check if a mission is completed
    # ------------------------------------------------------------------------
    def mission_queue_id_get(self, mission_queue_id):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + f'mission_queue/{mission_queue_id}', headers = self.headers, timeout=self.timeout, verify=False)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other here error: {err}")

    # ------------------------------------------------------------------------
    # Appends a mission to the current queue using mission ID and description
    # Used for all mission queueing
    # ------------------------------------------------------------------------
    def mission_queue_post(self, mission_id, full_mission_description=None):
        if not self.connected:
            return
        data = {'mission_id': mission_id}
        if full_mission_description is not None:
            # print(f'---------->>> {full_mission_description}')
            data = full_mission_description
            if mission_id != full_mission_description['mission_id']:
                print(f'Inconsistent mission id, provided [{mission_id}], full_mission_description: [{full_mission_description}]')
                return

        try:
            response = requests.post(self.prefix + 'mission_queue' , headers = self.headers, data=json.dumps(data), timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other here error: {err}")

    # ------------------------------------------------------------------------
    # NOT USED
    # ------------------------------------------------------------------------
    # def missions_mission_id_actions_post(self,mission_id,body):
    #     if not self.connected:
    #         return
    #     try:
    #         response = requests.post(self.prefix + 'missions/' + mission_id +'/actions' , headers = self.headers, data=json.dumps(body), timeout = self.timeout)
    #         if self.debug:
    #             print(f"Response: {response.json()}")
    #             print(response.status_code)
    #         return response.json()
    #     except HTTPError as http_err:
    #         print(f"HTTP error: {http_err}")
    #     except Exception as err:
    #         print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Retrieves the action type of a mission
    # Used to verify against our desired mission to obtain its parameters
    # ------------------------------------------------------------------------
    def missions_mission_id_actions_get(self, mission_id):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'missions/' + mission_id +'/actions' , headers = self.headers, timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.json()}")
                print(response.status_code)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # NOT USED
    # ------------------------------------------------------------------------
    # def missions_post(self, mission):
    #     if not self.connected:
    #         return
    #     try:
    #         response = requests.post(self.prefix + 'missions' , headers = self.headers, data=mission, timeout = self.timeout)
    #         if self.debug:
    #             print(f"Response: {response.json()}")
    #         return response.json()
    #     except HTTPError as http_err:
    #         print(f"HTTP error: {http_err}")
    #     except Exception as err:
    #         print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Get information about a specific marker via its GUID
    # Used for loading marker positions information
    # ------------------------------------------------------------------------
    def positions_guid_get(self, guid):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'positions/'+ guid, headers=self.headers, timeout=self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Updates the MiR's robot status
    # Used for setting MirStates and current map* (*optional, can use rmf_switch_map mission instead)
    # Same endpoint but diff info - only 1 command per call
    # ------------------------------------------------------------------------
    def status_put(self, state_id):
        if not self.connected:
            return
        data = {"state_id": state_id}
        try:
            response = requests.put(self.prefix + 'status', headers = self.headers, data=json.dumps(data), timeout=self.timeout, verify=False)
            if self.debug:
                  print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def clear_error(self):
        if not self.connected:
            return
        data = {"clear_error": True}
        try:
            response = requests.put(self.prefix + 'status', headers = self.headers, data=json.dumps(data), timeout=self.timeout, verify=False)
            if self.debug:
                  print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    # ------------------------------------------------------------------------
    # Clears the current mission queue
    # ------------------------------------------------------------------------
    def mission_queue_delete(self):
        if not self.connected:
            return
        try:
            response = requests.delete(self.prefix + 'mission_queue' , headers = self.headers, timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.headers}")
            return True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return False
        except Exception as err:
            print(f"Other error: {err}")
            return False

    # ------------------------------------------------------------------------
    # Deletes a specific mission in the queue
    # ------------------------------------------------------------------------
    def mission_queue_id_delete(self, mission_queue_id):
        if not self.connected:
            return
        try:
            response = requests.delete(self.prefix + f'mission_queue/{mission_queue_id}' , headers = self.headers, timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.headers}")
            return True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return False
        except Exception as err:
            print(f"Other error: {err}")
            return False

    # ------------------------------------------------------------------------
    # Used to delete a very specific mission - unnecessary?
    # ------------------------------------------------------------------------
    def missions_guid_delete(self, guid):
        if not self.connected:
            return
        try:
            response = requests.delete(self.prefix + 'missions/' +guid , headers = self.headers, timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.headers}")
            return True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return False
        except Exception as err:
            print(f"Other  error: {err}")
            return False

    # ------------------------------------------------------------------------
    # Retrieves all the maps stored on the robot
    # Useful for map switching (after moving across levels on the elevator)
    # ------------------------------------------------------------------------
    def maps_get(self):
        if not self.connected:
            return []
        try:
            response = requests.get(self.prefix + 'maps', headers = self.headers, timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.headers}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return []
        except Exception as err:
            print(f"Other  error: {err}")
            return []

    # ------------------------------------------------------------------------
    # Returns a specific PLC reading
    # Used for scanning cart RFID
    # ------------------------------------------------------------------------
    def read_plc(self, register_id):
        if not self.connected:
            return None
        try:
            response = requests.get(self.prefix + f'registers/{register_id}', headers = self.headers, timeout = self.timeout, verify=False)
            if self.debug:
                print(f"Response: {response.headers}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return None
        except Exception as err:
            print(f"Other  error: {err}")
            return None
