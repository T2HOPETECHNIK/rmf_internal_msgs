from collections import namedtuple
import copy
import enum
import math
import requests
import json
from urllib.error import HTTPError

from rmf_adapter.easy_full_control import RobotState

__all__ = [
    "MirAPI"
]

MiRLocation = namedtuple("MiRLocation", ['x', 'y', 'yaw'])


class MiRStateCode(enum.IntEnum):
    READY = 3
    PAUSE = 4
    EXECUTING = 5
    MANUAL_CONTROL = 11
    ERROR = 12


class MiRPositionTypes(enum.IntEnum):
    ROBOT = 0
    CHARGING_STATION = 7
    CHARGING_STATION_ENTRY = 8
    CART = 23
    ELEVATOR = 25


LocalizationParamPosition = 'position_estimate'

class MapConversions:
    def __init__(self, rmf_to_mir: dict):
        self.rmf_to_mir = rmf_to_mir
        self.mir_to_rmf = {v: k for k, v in rmf_to_mir}


class MirStatus:
    def __init__(self, response: dict, map_conversions: MapConversions):
        self.response = response
        p = response['position']
        self.state = RobotState(
            map_conversions.mir_to_rmf[response['map_id']],
            [p['x'], p['y'], math.radians(p['orientation'])],
            response['battery_percentage']/100,
        )


class MirAPI:
    def __init__(self, prefix, headers, conversions, timeout=10.0, debug=False):
        #HTTP connection
        self.prefix =  prefix
        self.debug = False
        self.headers = headers
        self.timeout = timeout
        self.connected = False
        self.map_conversions = MapConversions(conversions['maps'])
        self.known_missions = {}
        self.known_positions = {}
        self.mission_keys: dict = conversions['missions']
        self.attempt_connection()

    def attempt_connection(self):
        try:
            requests.get(self.prefix + 'wifi/connections', headers=self.headers, timeout=self.timeout)
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return
        except Exception as err:
            print(f"Other error: {err}")
            return

        self.load_missions()

        move_key = 'move'
        assert move_key in self.mission_keys, (
            f'{move_key} mission must be specified in fleet config file under '
            f'conversions -> missions'
        )
        self.move_mission: str = self.mission_keys[move_key]
        assert self.move_mission in self.known_missions, (
            f'RMF move mission [{self.move_mission}] has not yet been '
            f'defined as a mission in the MiR robot [{self.prefix}]'
        )

        dock_and_charge_key = 'dock_and_charge'
        assert dock_and_charge_key in self.mission_keys, (
            f'{dock_and_charge_key} mission must be specified in fleet config '
            f'file under conversions -> missions'
        )
        self.dock_and_charge_mission: str = self.mission_keys[dock_and_charge_key]
        assert self.dock_and_charge_mission in self.known_missions, (
            f'RMF dock and charge mission [{self.dock_and_charge_mission}] '
            f'has not yet been defined as a mission in the MiR robot '
            f'[{self.prefix}]'
        )

        def make_optional_mission(key):
            target_mission = None
            if key in self.mission_keys:
                target_mission = self.mission_keys[key]
                assert target_mission in self.known_missions, (
                    f'RMF {key} mission [{target_mission}] has not yet been '
                    f'defined as a mission in the MiR robot [{self.prefix}]'
                )
            return target_mission

        self.localize_mission: str | None = make_optional_mission('localize')
        self.pickup_mission: str | None = make_optional_mission('pickup')
        self.dropoff_mission: str | None = make_optional_mission('dropoff')

        if self.localize_mission is not None:
            localize_actions = self.missions_mission_id_actions_get(
                self.known_missions[self.localize_mission]['guid']
            )
            assert localize_actions is not None, (
                f'{self.localize_mission} mission does not have any actions'
            )
            self.localize_params = None
            for action in localize_actions:
                if action.get('action_type') == 'switch_map':
                    self.localize_params = action['parameters']
                    break
            assert self.localize_params is not None, (
                f'No switch_map action in the mission {self.localize_mission}:\n'
                f'{localize_actions}'
            )
            found_position_estimate_param = False
            for param in self.localize_params:
                if param.get('input_name') == LocalizationParamPosition:
                    found_position_estimate_param = True
            assert found_position_estimate_param, (
                f'No {LocalizationParamPosition} parameter found in the '
                f'mission {self.localize_mission}:\n{localize_actions}'
            )


        self.created_by_id = self.me_get()['guid']

        self.connected = True

    def update_known_positions(self):
        self.known_positions = {}
        for pos in self.positions_get():
            if pos['type_id'] == MiRPositionTypes.ROBOT:
                self.known_positions[pos['name']] = (
                    self.positions_guid_get(pos['guid'])
                )

    def navigate(self, destination):
        position = destination.position
        mission_params = [
            {'id': 'X', 'value': position[0], 'label': f'{position[0]:.3f}'},
            {'id': 'Y', 'value': position[1], 'label': f'{position[1]:.3f}'},
            {'id': 'Orientation', 'value': position[2], 'label': f'{position[2]:.3f}'}
        ]
        return self.queue_mission_by_name(self.move_mission, mission_params)

    def localize(self, map, estimate, index):
        if self.localize_mission is None:
            raise Exception(
                'The fleet was not configured with a localize mission'
            )

        if index is not None:
            position_name = f'rmf_localize_{index}'
        else:
            p = estimate
            position_name = f'rmf_localize_{map}_{p[0]:.2f}_{p[1]:.2f}'
        map_id = self.map_conversions.rmf_to_mir[map]
        position_guid = self.get_position_guid(position_name, map_id, estimate)
        if position_guid is None:
            raise Exception('Unable to set a localization position on the MiR')
        mission_params = copy.copy(self.localize_params)
        for param in mission_params:
            if param.get('input_name') == LocalizationParamPosition:
                param['value'] = position_guid

        return self.queue_mission_by_name(
            self.localize_mission,
            mission_params=mission_params
        )


    def get_position_guid(self, name, map_id, location):
        attempts = 0
        max_attempts = 10
        while True:
            attempts +=1
            if attempts >= max_attempts:
                print(
                    f'Too many attempts [{max_attempts}] to set a localization '
                    'position.'
                )
                return None

            # We keep cycling through these attempts until we can confirm that
            # the MiR server has an acceptable position for us to use for
            # localization
            position = self.known_positions.get(name)

            def position_matches(pos):
                if abs(pos['pos_x'] - location[0]) > 0.01:
                    return False
                if abs(pos['pos_y'] - location[1]) > 0.01:
                    return False
                if pos['map_id'] != map_id:
                    return False
                return True

            if position is None:
                # The position does not exist so we need to create a new one
                position_guid = self.positions_post(name, map_id, location)
                if position_guid is not None:
                    return position_guid
                # For some reason posting the new position failed. Maybe there
                # was a timeout or an argument error. We will update the known
                # positions and retry this loop.
                self.update_known_positions()
            elif not position_matches(position):
                if self.positions_put(position['guid'], name, map_id, location):
                    return position['guid']
            else:
                return position['guid']


    def queue_mission_by_name(self, mission_name, mission_params=None):
        mir_mission = self.mir_missions.get(mission_name)
        if mir_mission is None:
            return None
        mission_guid = mir_mission['guid']

        mission_description = None
        if mission_params:
            mission_description = {
                'mission_id': mission_guid,
                'message': 'string',
                'parameters': mission_params,
                'priority': 0,
                'description': 'string'
            }

        response = self.mission_queue_post(mission_guid, mission_description)
        if response is None:
            return None
        mission_queue_id = response['id']
        return mission_queue_id

    def positions_post(self, name, map_id, location):
        data = {
            'created_by_id': self.created_by_id,
            'map_id': map_id,
            'name': name,
            'orientation': math.degrees(location[2]),
            'pos_x': location[0],
            'pos_y': location[1],
            'type_id': MiRPositionTypes.ROBOT
        }

        try:
            response = requests.post(
                self.prefix + "positions",
                headers=self.headers,
                data=json.dumps(data),
                timeout=self.timeout
            ).json()
            if self.debug:
                print(f'Response: {response}')
            self.known_positions[response['name']] = response
            return response['guid']
        except:
            pass

    def positions_put(self, guid, name, map_id, location):
        data = {
            'map_id': map_id,
            'name': name,
            'orientation': math.degrees(location[2]),
            'pos_x': location[0],
            'pos_y': location[1],
            'type_id': MiRPositionTypes.ROBOT
        }

        try:
            response = requests.put(
                self.prefix + f'positions/{guid}',
                headers=self.headers,
                data=data,
                timeout=self.timeout
            ).json()
            if self.debug:
                print(f'Response: {response}')
            self.known_positions[response['name']] = response
            return response['guid']
        except:
            pass

    def status_get(self) -> MirStatus:
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + f'status', headers=self.headers, timeout=self.timeout)
            return MirStatus(response.json(), self.map_conversions)
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def load_missions(self):
        robot_missions = self.missions_get()
        for mission in robot_missions:
            if 'move_coordinate' in mission['name']:
                self.missions_guid_delete(mission['guid'])
            else:
                self.known_missions[mission['name']] = mission

    def me_get(self):
        try:
            response = requests.get(self.prefix + 'users/me', headers=self.headers, timeout=self.timeout)
            if self.debug:
                print(f'Response: {response.json()}')
            return response.json
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')

    def missions_get(self):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'missions', headers=self.headers, timeout=self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def positions_get(self):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'positions' , headers=self.headers, timeout=self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def mission_queue_id_get(self, mission_queue_id):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + f'mission_queue/{mission_queue_id}', headers = self.headers, timeout=self.timeout)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other here error: {err}")

    def mission_queue_post(self, mission_id, full_mission_description=None):
        if not self.connected:
            return
        data = {'mission_id': mission_id}
        if full_mission_description is not None:
            print(f'---------->>> {full_mission_description}')
            data = full_mission_description
            if mission_id != full_mission_description['mission_id']:
                print(f'Inconsistent mission id, provided [{mission_id}], full_mission_description: [{full_mission_description}]')
                return

        try:
            response = requests.post(self.prefix + 'mission_queue' , headers = self.headers, data=json.dumps(data), timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other here error: {err}")

    def missions_mission_id_actions_post(self,mission_id,body):
        if not self.connected:
            return
        try:
            response = requests.post(self.prefix + 'missions/' + mission_id +'/actions' , headers = self.headers, data=json.dumps(body), timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
                print(response.status_code)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def missions_mission_id_actions_get(self, mission_id):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'missions/' + mission_id +'/actions' , headers = self.headers, timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
                print(response.status_code)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def missions_post(self, mission):
        if not self.connected:
            return
        try:
            response = requests.post(self.prefix + 'missions' , headers = self.headers, data=mission, timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def positions_guid_get(self, guid):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + 'positions/'+ guid, headers=self.headers, timeout=self.timeout)
            if self.debug:
                print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def status_put(self, state_id):
        if not self.connected:
            return
        data = {"state_id": state_id}
        try:
            response = requests.put(self.prefix + 'status', headers = self.headers, data=data, timeout=self.timeout)
            if self.debug:
                  print(f"Response: {response.json()}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def mission_queue_id_delete(self, mission_queue_id):
        if not self.connected:
            return
        try:
            response = requests.delete(
                self.prefix + 'mission_queue/' + mission_queue_id,
                headers = self.headers,
                timeout = self.timeout
            )
            if self.debug:
                print(f"Response: {response.headers}")
            return True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return False
        except Exception as err:
            print(f"Other error: {err}")
            return False

    def missions_guid_delete(self, guid):
        if not self.connected:
            return
        try:
            response = requests.delete(self.prefix + 'missions/' +guid , headers = self.headers, timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.headers}")
            return True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return False
        except Exception as err:
            print(f"Other  error: {err}")
            return False

    def maps_get(self):
        if not self.connected:
            return []
        try:
            response = requests.get(self.prefix + 'maps', headers = self.headers, timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.headers}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return []
        except Exception as err:
            print(f"Other  error: {err}")
            return []

    def read_plc(self, register_id):
        if not self.connected:
            return None
        try:
            response = requests.get(self.prefix + f'registers/{register_id}', headers = self.headers, timeout = self.timeout)
            if self.debug:
                print(f"Response: {response.headers}")
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
            return None
        except Exception as err:
            print(f"Other  error: {err}")
            return None
