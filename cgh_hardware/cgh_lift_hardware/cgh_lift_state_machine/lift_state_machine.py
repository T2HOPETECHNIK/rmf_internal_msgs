import os
import sys
import copy
import yaml
import json
import time
import enum
import threading
import argparse
from transitions import Machine

sys.path.append(os.path.join(os.path.dirname(__file__), '..'))

from api.MQTTClientAPI import MQTTClientAPI
from api.CustomLiftStates import ServiceMode, DoorState, LiftDirection, RobotState

import logging
logging.basicConfig()


class LiftStatus:
    """
    The custom LiftStatus class interprets lift parameters from Orio.
    """

    def __init__(self, lift_name, orio_config):
        """
        The LiftStatus class initializer.

        @param lift_name    The name of the lift.
        @param orio_config  The configuration file that contains orio
                            parameters such as endpoints and pin numbers.
        """

        self.name = lift_name
        self.front_door = None
        # Currently not supporting rear door
        self.rear_door = None
        self.current_mode = None
        self.available_mode = []
        self.current_floor = 0 # Note: temp fix for cgh
        self.available_floors = []
        self.destination = None
        self.direction = None

        for mode in orio_config['orio']['read']['service']:
            self.available_mode.append(mode)
        # if there's a lookup table, use that instead to look for floors
        if 'lookup' in orio_config and 'position' in orio_config['lookup']:
            for floor in orio_config['lookup']['position']:
                self.available_floors.append(floor)
        else:
            for floor in orio_config['orio']['read']['position']:
                if floor == 'type':
                    continue
                self.available_floors.append(floor)

        print(f'Available modes: {self.available_mode}')
        print(f'Available floors: {self.available_floors}')
        print(f'--------------------------------')


class States(enum.Enum):
    OFFLINE = 0
    IDLE = 1
    STANDBY = 2
    NOT_AT_DESTINATION = 3
    AT_DESTINATION = 4


transitions = [
    # Online/offline transitions
    ['online', States.OFFLINE, States.IDLE],
    ['offline', '*', States.OFFLINE],
    ['idle', '*', States.IDLE],

    # Floor request received
    ['standby', [States.IDLE, States.AT_DESTINATION], States.STANDBY],
    ['request_given', [States.STANDBY, States.AT_DESTINATION], States.NOT_AT_DESTINATION],
    ['not_at_destination', '*', States.NOT_AT_DESTINATION],

    # Lift moving to destination floor
    {
        'trigger': 'at_destination',
        'source': States.NOT_AT_DESTINATION,
        'dest': States.AT_DESTINATION,
        'conditions': ['on_destination_floor', 'is_stationary'],
    },
]


class Lift(object):
    """
    The Lift class.

    Contains the variables and parameters specific to individual lifts and sets
    up the state transitions during lift requests.
    """
    def __init__(self, name):
        """
        The Lift class initializer.

        @param name  The name of the lift.
        """

        ## The name of the lift.
        self.name = name

        ## The LiftStatus that is read from Orio.
        self.status = None

        ## Whether a robot has initialized and took control of the lift.
        self.control = False

        ## Name of the robot initialized with this lift.
        self.current_robot = None

        ## State of the robot that is configured with this lift.
        self.robot_state = RobotState.IDLE

        ## Time of the last robot_state update
        self.last_robot_state_time = None

        ## Configuration file containing Orio endpoints and pins
        self.orio_config = None

        ## The last read LiftStatus data from Orio
        self.last_read = None

        ## The last write request sent to Orio
        self.last_call = None

        ## Time of the last write request to Orio
        self.last_call_time = None

        ## Check if write request was sent successfully after x seconds
        self.timeout = 5

        ## Lookup table matching Orio parameters
        self.lookup_table = None

    def robot_is_waiting(self) -> bool:
        """
        Retrieves whether the robot state is WAITING.

        @return A boolean of whether the robot is waiting.
        """

        return self.robot_state == RobotState.WAITING

    def robot_is_transiting(self) -> bool:
        """
        Retrieves whether the robot state is TRANSITING.

        @return A boolean of whether the robot is in transit.
        """

        return self.robot_state == RobotState.TRANSITING

    def robot_is_idle(self) -> bool:
        """
        Retrieves whether the robot state is IDLE.

        @return A boolean of whether the robot is idle.
        """

        return self.robot_state == RobotState.IDLE

    def is_door_open(self) -> bool:
        """
        Retrieves whether the lift door is open.

        @return A boolean of whether the lift door is open.
        """

        if self.status:
            return self.status.front_door
        return False

    def is_stationary(self) -> bool:
        """
        Retrieves whether the lift is stationary.

        @return A boolean of whether the lift is stationary.
        """

        if self.status and self.status.direction == LiftDirection.STATIONARY:
            return True
        return False

    def on_destination_floor(self) -> bool:
        """
        Retrieves whether the lift's current floor is the destination.

        @return A boolean of whether the lift is at its destination.
        """

        return self.status.current_floor == self.status.destination

    def current_state(self):
        """
        Retrieves the lift's current state.

        @return A State object indicating the lift's current state.
        """

        return self.state

    def _assert_state(self, state):
        """
        Check whether the intended lift state is valid.

        @param state  The lift state to be checked against.
        """

        assert self.state is state

    def _set_robot_state(self, state):
        """
        Sets the robot state.

        @param state  The robot state to be set to.
        """

        self.robot_state = state

    def reset(self):
        """
        Resets the Lift by re-initializing certain parameters.
        """

        if self.status is not None:
            self.status.destination = None
        self.last_call = None
        self.last_call_time = None
        self.last_robot_state_time = None
        self.control = None
        self.current_robot = None
        self.idle()
        self._set_robot_state(RobotState.IDLE)


class LiftSM:
    """
    The Lift state machine class.

    Sets up the lift MQTT connection and provides the state transition logic.
    """

    def __init__(self, name, mqtt_config):
        """
        The LiftSM class initializer.

        @param name         The name of the lift.
        @param mqtt_config  The configuration file needed for setting up the
                            MQTT client.
        """

        ## The name of the lift.
        self.name = name

        ## The time gap between each update in seconds
        self.update_gap = mqtt_config['lift'].get('update_gap', 0.5) # seconds

        self.logger = logging.getLogger(name)
        self.logger.setLevel(logging.INFO)

        ## The Lift object initialized for this state machine.
        self.lift = None
        lift_name = mqtt_config['lift']['name']
        self.lift = Lift(lift_name)
        machine = Machine(self.lift, states=States, transitions=transitions,
                          initial=States.OFFLINE)
        self.lift._assert_state(States.OFFLINE)

        # Currently only configured for one lift request at a time
        self._lift_request_thread = None
        self._quit_request_event = threading.Event()

        self.last_valid_read_time = None
        timeout = mqtt_config['lift']['timeout']
        self.invalid_data_allowed_gap = timeout*60 # no. of seconds allowed for invalid data, if exceeded we'll kill the programme
        self.floor_requested_time = None
        hardware_timeout_sec = mqtt_config['lift'].get('hardware_timeout', 5)
        self.hardware_timeout = hardware_timeout_sec*60  # no. of seconds allowed for hardware inactivity/lack of response, if exceeded we'll release control

        def _on_message(client, userdata, msg):
            payload = json.loads(msg.payload.decode())

            # Handle orio bridge's response
            if msg.topic == self.mqtt_client.bridge_response_topic:

                if self.lift is not None:
                    self.lift.last_robot_state_time = time.time()

                # Receive orio config
                if payload['response'] == 'config':
                    if not self.lift:
                        return
                    self.logger.info(f'Received Orio Config')
                    self.lift.orio_config = payload['data']
                    if not self.lift.orio_config:
                        return
                    if 'lookup' in self.lift.orio_config:
                        self.lift.lookup_table = {}
                        for function, table in \
                                self.lift.orio_config['lookup'].items():
                            for k in table:
                                if table[k]:
                                    table[k] = table[k].split(',')
                            self.lift.lookup_table[function] = table
                            self.logger.info(f'Lookup {function}: {table}')

                # Receive lift status
                elif payload['response'] == 'read':
                    # Check that received lift status matches the configured
                    # lift in this state machine
                    if not ('name' in payload and
                            payload['name'] == self.lift.name):
                        payname = payload['name']
                        self.logger.info(
                            f'Received lift status from unknown lift '
                            f'[{payname}], ignoring...')
                        return
                    # If this was the first read, bring lift online
                    if not self.lift.last_read:
                        self.lift.online()
                        self.lift._assert_state(States.IDLE)
                    # If this data doesn't contain any status information
                    if 'data' not in payload or payload['data'] is None:
                        return
                    # Update last read lift data
                    self.lift.last_read = payload['data']
                    self.last_valid_read_time = time.time()

                # Receive response from write requests
                elif payload['response'] == 'write':
                    write_response = payload['data']

            # Handle fleet manager update/requests
            elif msg.topic == self.mqtt_client.fleet_topic:

                # Received fleet manager request
                if 'request' in payload and 'robot' in payload:
                    # Received control request
                    if payload['request'] == 'control' and 'data' in payload:
                        response = self.handle_control_request(payload)
                    # Received floor request
                    elif 'destination' in payload:
                        response = self.handle_lift_request(payload)
                    else:
                        return

                    time.sleep(self.update_gap)
                    self.mqtt_client.publish(
                        self.mqtt_client.sm_response_topic, response)

            # Unknown payloads, ignore
            else:
                self.logger.info(f'Invalid payload')

        ## The MQTT client for this module.
        self.mqtt_client = MQTTClientAPI(name,
                                         mqtt_config,
                                         _on_message)
        self.mqtt_client.subscribe(self.mqtt_client.bridge_response_topic,
                                   self.mqtt_client.fleet_topic)
        self.mqtt_client.mqtt_client.loop_start()
        self.request_config(self.lift.name)
        self.request_read(self.lift.name)

        self.update_thread = threading.Thread(target=self.update)
        self.update_thread.start()

    def request_config(self, name):
        """
        Publishes an MQTT message to request for the Orio configuration.

        @param name  The name of the lift.
        """

        msg = {
            'name': name,
            'request': 'config'
        }
        self.mqtt_client.publish(self.mqtt_client.sm_request_topic, msg)

    def request_read(self, name):
        """
        Publishes an MQTT message requesting for the latest Orio pin states.

        @param name  The name of the lift
        """

        msg = {
            'name': name,
            'request': 'read'
        }
        self.mqtt_client.publish(self.mqtt_client.sm_request_topic, msg)

    def request_write(self, name, state, function, parameter):
        """
        Publishes an MQTT message requesting to write to the Orio states.

        @param name  The name of the lift.
        @param state      A boolean for setting the pin state.
        @param function   The function defining the request type (call or door)
        @param parameter  The parameter of the write request (floor number)
        """

        # Publish command
        msg = {
            'name': name,
            'request': 'write',
        }
        write_data = {'state': state,
                      'function': function,
                      'parameter': parameter}
        msg['data'] = write_data
        self.mqtt_client.publish(self.mqtt_client.sm_request_topic, msg)
        self.lift.last_call = write_data
        self.lift.last_call_time = time.time()

        # CGH OT/Fujitec-specific: Keep call true until next request or end control
        # Keep track of when the call was made
        if function == 'call':
            self.floor_requested_time = time.time()

    def check_last_call(self, function, parameter=None, state=None):
        """
        Checks if the last write request to Orio matches the input.

        @param function   Function of the write request
        @param parameter  Parameter of the write request

        @return A boolean stating whether the last write request matches the
                input parameters.
        """

        if self.lift is None or self.lift.last_call is None:
            return False
        if self.lift.last_call['function'] == function:
            if parameter is None:
                return True
            if state is None:
               return parameter == self.lift.last_call['parameter']
            if parameter == self.lift.last_call['parameter'] and state == self.lift.last_call['state']:
                return True
        return False

    def publish_lift_status(self):
        """
        Publishes the LiftStatus to the fleet manager or translator.
        """

        if self.lift and self.lift.status:
            lift_status = self.lift.status
            msg = {
                'update': 'lift_status',
                'data': {
                    'lift_name': self.lift.name,
                    'front_door': lift_status.front_door,
                    'rear_door': lift_status.rear_door,
                    'current_mode': lift_status.current_mode,
                    'current_floor': lift_status.current_floor,
                    'direction': lift_status.direction,
                    'destination_floor': lift_status.destination,
                    'available_floors': lift_status.available_floors}}
            self.logger.info(f'State: {msg}')
            self.mqtt_client.publish(self.mqtt_client.sm_response_topic, msg)

    def handle_control_request(self, payload):
        """
        Processes the incoming lift control request from the fleet manager.

        @param payload  MQTT payload sent to the fleet topic

        @return Response payload to the fleet manager indicating whether the
                control request was successful.
        """

        payload_robot = payload['robot']
        control_request = payload['data']
        response = {
            'response': payload['request'],
            'robot': payload['robot'],
            'success': False,
            'msg': None
        }

        # Received request to get control
        if control_request:
            # REJECT: Lift is not initialized or no lift status received
            if self.lift is None or self.lift.status is None:
                msg = f'No lift initialized.'
                self.logger.info(f'Rejected lift control request from '
                                 f'[{payload_robot}]: {msg}')
                response['msg'] = msg
            # ACCEPT: Repeated control request
            elif (self.lift.current_robot is not None and
                    payload_robot == self.lift.current_robot):
                msg = f'Control request [get] granted.'
                response['msg'] = msg
                response['success'] = True
            # REJECT: Another robot already in control
            elif (self.lift.current_robot is not None and self.lift.control):
                msg = f'Lift already in control by another robot [{self.lift.current_robot}].'
                self.logger.info(f'Rejected lift control request from '
                                 f'[{payload_robot}]: {msg}')
                response['msg'] = msg
            # ACCEPT: Lift is initialized and not controlled by any robot
            else:
                self.grant_lift_control(payload_robot)
                self.logger.info(f'Configuring lift state machine with new '
                                 f'robot [{payload_robot}]. Ready to receive '
                                 f'floor requests.')
                msg = f'Control request [get] is accepted.'
                response['msg'] = msg
                response['success'] = True

        # Received request to release control
        else:
            # Let's grant the release control request regardless
            self.reset_lift_request()
            self.reset_state_machine()
            self.logger.info(f'Robot [{payload_robot}] released control of'
                                f' lift [{self.lift.name}].')
            msg = f'Control request [release] is accepted.'
            response['msg'] = msg
            response['success'] = True

        return response

    def handle_lift_request(self, payload):
        """
        Processes the incoming lift request from the fleet manager.

        @param payload  MQTT payload sent to the fleet topic

        @return Response payload to the fleet manager indicating whether the
                lift request was successful.
        """

        destination = payload['destination']
        payload_robot = payload['robot']
        response = {
            'response': payload['request'],
            'robot': payload['robot'],
            'success': False,
            'msg': None
        }

        # REJECT: Received a new request before any robot is initialized
        if self.lift.current_robot is None:
            msg = f'Received floor request without any initialized robot.'
            self.logger.info(f'{msg}, ignoring request')
            response['msg'] = f'Floor request to [{destination}] rejected: {msg}'
        # REJECT: Received a new request from a different robot
        elif payload_robot != self.lift.current_robot:
            msg = f'Elevator is currently serving another robot [{self.lift.current_robot}]'
            self.logger.info(f'{msg}, ignoring request')
            response['msg'] = \
                f'Floor request to [{destination}] rejected: {msg}'
        # REJECT: Received a new request when lift is not ready
        elif not (self.lift.state == States.STANDBY or self.lift.state == States.AT_DESTINATION):
            self.logger.info(f'Lift {self.lift.name} is not ready to receive a new floor request.')
            response['msg'] = \
                f'Floor request to [{destination}] rejected: ' + \
                f'Elevator is not available.'
        # REJECT: No lift status from Orio (should not reach here, but added
        #         for safety)
        elif self.lift.status is None:
            msg = f'No lift initialized!'
            self.logger.info(msg)
            response['msg'] = \
                f'Floor request to [{destination}] rejected: {msg}'
        # ACCEPT: Lift is ready and robot state is ready
        elif (self.lift.state == States.STANDBY or (self.lift.state == States.AT_DESTINATION and self.lift.robot_is_transiting())):
            self.reset_lift_request()
            self.start_lift_request(destination)
            msg = f'Received floor request is accepted.'
            self.logger.info(msg)
            response['msg'] = msg
            response['success'] = True
        else:
            msg = f'Received floor request cannot be processed. Lift state is [{self.lift.current_state()}]. Robot state is [{self.lift.robot_state}].'
            self.logger.info(msg)
            response['msg'] = \
                f'Floor request to [{destination}] rejected: {msg}'

        return response

    def grant_lift_control(self, robot_name: str):
        """
        Updates Lift variables when control is granted to a robot.

        @param robot_name  The name of the robot in control of the lift.
        """
        self.lift.control = True
        self.lift.current_robot = robot_name
        self.lift.standby()

        # Write lift's service mode to AGV
        self.set_agv_mode(True)

    def notify_request_completed(self):
        msg = {'update': 'reached_destination',
               'data': True}
        self.mqtt_client.publish(self.mqtt_client.sm_response_topic, msg)

    def start_lift_request(self, destination: int):
        """
        Initiates a lift requests and lift state transitions.

        @param destination  An integer indicating the destination floor.
        """

        # Release last call first
        self.clear_last_call()

        # Change lift state
        self.lift.request_given()
        self.lift._assert_state(States.NOT_AT_DESTINATION)

        # Update current destination
        self.lift.status.destination = destination
        self.logger.info(f'Received a new lift request to [{destination}]')

        def _move_lift():
            available_floors = self.lift.status.available_floors
            destination_str = available_floors[destination]
            # We make a call to the destination once first regardless of where the lift is
            self.request_write(self.lift.name,
                                        True,
                                        'call',
                                        destination_str)

            while (destination is not None):

                lift = self.lift

                # If lift receives new request (most likely when done boarding)
                if self._quit_request_event.is_set():
                    return

                # Let's do this systematically
                if lift.current_state() == States.NOT_AT_DESTINATION:
                    # If lift is already at the destination floor, update state
                    if lift.on_destination_floor():
                        lift.at_destination()

                    # Call the destination floor
                    lift._set_robot_state(RobotState.WAITING)

                    if not self.floor_requested_time:
                        # This should not be empty, but we populate it just in case
                        self.floor_requested_time = time.time()
                    # Check if hardware took too long to send lift to destination
                    now = time.time()
                    if (now > self.floor_requested_time + self.hardware_timeout):
                        self.logger.info(f'Hardware did not send lift to destination floor within timeout! '
                                         f'Exiting loop and releasing control...')
                        break

                    # If we already made this call, we don't repeat it
                    if self.check_last_call('call', destination_str):
                        continue
                    # If not at destination yet, call to destination floor
                    self.request_write(lift.name,
                                        True,
                                        'call',
                                        destination_str)

                elif lift.current_state() == States.AT_DESTINATION:
                    # Check if lift is on the correct floor;
                    # sometimes it moves away too fast before the robot boards
                    if not lift.on_destination_floor():
                        lift.not_at_destination()
                        continue

                    if lift.is_door_open():
                        # If door is open, update the robot state
                        lift._set_robot_state(RobotState.TRANSITING)
                        if self.floor_requested_time:
                            self.floor_requested_time = None
                    else:
                        lift._set_robot_state(RobotState.WAITING)
                        # If door not open, keep door open
                        # CGH OT/Fujitec-specific: Do nothing

                # If robot is idle without being in the state transition,
                # exit loop
                elif lift.robot_is_idle():
                    break

                time.sleep(self.update_gap)

            # Clean up after exiting while loop
            self.reset_lift_request()
            self.reset_state_machine()

        self._lift_request_thread = threading.Thread(target=_move_lift)
        self._lift_request_thread.start()

    def reset_state_machine(self):
        self.lift.reset()
        self.set_agv_mode(False)

    def reset_lift_request(self):
        # Reset any lift request threads ongoing
        if self._lift_request_thread is not None:
            self._quit_request_event.set()
            if self._lift_request_thread.is_alive():
                try:
                    self._lift_request_thread.join()
                except RuntimeError as err:
                    self.logger.info(f'Runtime error [{err}]: unable to join lift request thread.')
            self._lift_request_thread = None
        self._quit_request_event.clear()

        # Ensure that all calls are released
        self.clear_all_calls()

    def set_agv_mode(self, mode: bool):
        self.request_write(self.lift.name, mode, 'control', 'agv')

    def clear_last_call(self):
        last_call = self.lift.last_call
        if last_call is None:
            return
        func = last_call['function']
        if func == 'control':
            # We don't clear control requests unless specifically set via set_agv_mode()
            return
        param = last_call['parameter']
        state = last_call['state']
        if state is True:
            self.request_write(self.lift.name, False, func, param)
            self.logger.info(f'Cleared last call, set [{func}] [{param}] to False')

    def clear_all_calls(self):
        # Make sure all calls are set to False before ending request
        outputs = self.lift.last_read['outputs']
        for func, param_list in outputs.items():
            for param, switch in param_list.items():
                # We skip the agv control, which will be toggled according to control
                if func == 'control' and param == 'agv':
                    continue
                if switch is True:
                    self.request_write(self.lift.name, False, func, param)

    def check_for_exception(self):
        """
        Checks whether the lift calls are being processed successfully.
        """

        # Exception handling for different scenarios
        now = time.time()
        # If a lift call is requested, but lift not in AGV mode after 5 seconds
        if self.lift.last_call_time is not None and \
                self.lift.status.destination is not None:
            if now - self.lift.last_call_time > self.lift.timeout and\
                    self.check_last_call('call') and \
                    self.lift.status.current_mode != ServiceMode.AGV:
                self.logger.info(f'Lift call not processed by Orio, '
                                 f'resubmitting write request')
                self.request_write(self.lift.name,
                                   True,
                                   'call',
                                   self.lift.last_call['parameter'])
        # Not an exception but will just add it here
        # [Optional] If no robot request for more than X seconds when
        #            lift is under control, reset lift
        if self.lift.current_robot is not None and \
                self.lift.last_robot_state_time is not None and \
                now - self.lift.last_robot_state_time > self.invalid_data_allowed_gap:
            self.reset_lift_request()
            self.reset_state_machine()

        # [Optional] If we haven't received read data in X seconds, exit
        # if self.last_valid_read_time is not None and \
        #         (now - self.last_valid_read_time > self.invalid_data_allowed_gap):
        #     # Exit state machine
        #     self.exit_program()

    def exit_program(self):
        if self.lift is not None:
            self.reset_lift_request()
            self.reset_state_machine()
        if self.update_thread is not None:
            if self.update_thread.is_alive():
                try:
                    self.update_thread.join()
                except RuntimeError as err:
                    self.logger.info(f'Runtime error: unable to join update thread.')
                self.update_thread = None
        self.logger.info("Exiting the program...")
        sys.exit(1)

    def update(self):
        """
        Starts a while loop that constantly updates the class with the read
        LiftStatus.
        """

        try:
            while True:
                # Exception handling
                self.check_for_exception()

                if not self.lift:
                    self.logger.info(f'Lift is not initialized...')
                    time.sleep(self.update_gap)
                    continue
                elif not self.lift.orio_config:
                    self.logger.info(f'No orio config found, requesting...')
                    self.request_config(self.lift.name)
                    time.sleep(self.update_gap)
                    continue
                elif not self.lift.last_read:
                    self.logger.info(f'No last read data found, requesting...')
                    self.request_read(self.lift.name)
                    time.sleep(self.update_gap)
                    continue

                # Initialize LiftStatus with orio config
                if self.lift.orio_config and not self.lift.status:
                    self.lift.status = LiftStatus(
                        self.name, self.lift.orio_config)
                    if 'outputs' in self.lift.last_read:
                        # Make sure all calls are set to False before starting
                        self.clear_all_calls()
                    self.logger.info(f'Lift {self.lift.name} initialized!')
                if self.lift.status is not None:
                    if not self.update_state(self.lift.status):
                        self.lift.status.current_mode = ServiceMode.OFFLINE
                    self.publish_lift_status()

                time.sleep(self.update_gap)
        except KeyboardInterrupt:
            pass
        except Exception as e:
            self.logger.info(f"An error occurred: {e}")
            self.exit_program()

    def update_state(self, lift_status):
        """
        Requests the latest LiftStatus from Orio and prints them to the
        terminal.
        """

        self.request_read(self.lift.name)
        success = True

        # ----------------------------------------------------------------------
        #                           UPDATE LIFT STATUS
        # ----------------------------------------------------------------------

        # Update door state
        door = self.lift.last_read['inputs']['door']
        if door['open']:
            lift_status.front_door = DoorState.OPEN
        else:
            lift_status.front_door = DoorState.CLOSED

        # Update position
        pos = self.lift.last_read['inputs']['position']
        self.logger.info(f'Positions:{pos}')
        if 'type' in pos and pos['type'] == 'injective':
            num_pos_true = sum(v for v in pos.values() if isinstance(v, bool))
            self.logger.info(f'Number of pos true: {num_pos_true}')
            if num_pos_true == 0:
                self.logger.info(f'Error: Current position of Lift {self.name}'
                                 f' is unknown')
                success = False
            elif num_pos_true > 1:
                self.logger.info(f'Error: Lift {self.name} is indicated to be'
                                 f' at multiple floors')
                success = False
            else:
                for floor, val in pos.items():
                    if val and isinstance(val, bool):
                        if floor not in lift_status.available_floors:
                            self.logger.info(f'Error: Lift {self.name} is '
                                             f'on a non-existent floor')
                            success = False
                        lift_status.current_floor = \
                            lift_status.available_floors.index(floor)
                        break
        elif self.lift.lookup_table and 'position' in self.lift.lookup_table:
            lookup_position = self.lift.lookup_table['position']
            present_keys = []
            # Collate the keys that are True
            for key, val in pos.items():
                if val:
                    present_keys.append(key)

            def _check_same_contents(l1, l2):
                for x in set(l1 + l2):
                    if l1.count(x) != l2.count(x):
                        return False
                return True

            # Clear current floor at every check
            self.lift.status.current_floor = None
            for floor, lookup_list in lookup_position.items():
                if _check_same_contents(present_keys, lookup_list):
                    self.lift.status.current_floor = \
                        self.lift.status.available_floors.index(floor)
            # No matching keys found!
            if self.lift.status.current_floor is None:
                self.logger.info(f'Error: Current position of Lift {self.name}'
                                 f' is unknown')
                success = False
        else:
            self.logger.info(
                f'Error: Unable to read position of Lift {self.name}')
            success = False

        # Update mode
        service_states = self.lift.last_read['inputs']['service']
        self.logger.info(f'Service states: {service_states}')
        if 'normal' in service_states:
            # ---------------------------------------------------------------------
            # It's possible for multiple pins to be true. This has to be tailored
            # to the use case.
            if 'fire' in service_states and service_states['fire']:
                lift_status.current_mode = ServiceMode.FIRE
            elif 'emergency' in service_states and service_states['emergency']:
                lift_status.current_mode = ServiceMode.EMERGENCY
            elif 'agv' in service_states and service_states['agv']:
                lift_status.current_mode = ServiceMode.AGV
            elif 'normal' in service_states and service_states['normal']:
                lift_status.current_mode = ServiceMode.NORMAL
            else:
                lift_status.current_mode = ServiceMode.OFFLINE
            # ---------------------------------------------------------------------
            success = True
            pass
        elif self.lift.lookup_table and 'service' in self.lift.lookup_table:
            lookup_service = self.lift.lookup_table['service']
            for mode in lookup_service:
                if lookup_service[mode] is None:
                    if sum(service_states.values()) == 0:
                        lift_status.current_mode = ServiceMode[mode]
                        break
                elif len(lookup_service[mode]) != sum(service_states.values()):
                    continue
                elif len(lookup_service[mode]) == sum(service_states.values()):
                    stop = False
                    for state in lookup_service[mode]:
                        if not service_states[state]:
                            stop = True
                            break
                    if stop:
                        continue
                lift_status.current_mode = ServiceMode[mode]
        if lift_status.current_mode is None:
            self.logger.info(
                f'Error: Unable to read service mode of Lift {self.name}')
            lift_status.current_mode = ServiceMode.OFFLINE
            success = False

        # Update lift direction
        if lift_status.front_door == DoorState.OPEN:
            lift_status.direction = LiftDirection.STATIONARY
        elif self.lift.last_read['inputs']['direction']['up']:
            lift_status.direction = LiftDirection.UP
        elif self.lift.last_read['inputs']['direction']['down']:
            lift_status.direction = LiftDirection.DOWN
        elif (self.lift.last_read['inputs']['direction']['up'] and
                self.lift.last_read['inputs']['direction']['down']):
            self.logger.info(f'Error: Lift {self.name} is indicated to be'
                             f' travelling in both directions')
            lift_status.direction = LiftDirection.STATIONARY
            success = False
        else:
            lift_status.direction = LiftDirection.STATIONARY

        # Print out updates for monitoring
        if lift_status.destination is None:
            destination = None
        else:
            destination = \
                lift_status.available_floors[lift_status.destination]
        if lift_status.current_floor is None:
            current = None
        else:
            current = \
                lift_status.available_floors[lift_status.current_floor]
        self.logger.info(
            f'Current robot: {self.lift.current_robot}')
        self.logger.info(
            f'Robot state: {self.lift.robot_state.name}')
        self.logger.info(
            f'Door state: {lift_status.front_door.name}')
        self.logger.info(
            f'Current floor: {current}')
        self.logger.info(
            f'Current mode: {lift_status.current_mode.name}')
        self.logger.info(
            f'Destination floor: {destination} '
            f'[{lift_status.destination}]')
        self.logger.info(
            f'Available floors: {lift_status.available_floors}')
        self.logger.info(
            f'Direction: {lift_status.direction.name}')
        self.logger.info(
            f'Lift state: {self.lift.current_state().name}'
        )
        self.logger.info(f'--------------------------------')

        # If anything is wrong with the lift status, we set the door state as closed,
        # so that if needed the state machine can request to open it
        if not success:
            lift_status.front_door = DoorState.CLOSED
        return success


def main(argv=sys.argv):
    parser = argparse.ArgumentParser()
    parser.add_argument('-c', '--client_config_file', type=str, required=True,
                        help='Path to the client configuration file for this lift')
    args = parser.parse_args(argv[1:])
    client_config_file = args.client_config_file

    with open(client_config_file, 'r') as config:
        try:
            config = yaml.load(config, Loader=yaml.SafeLoader)
        except yaml.YAMLError as exc:
            print(exc)

    orio_state_machine = LiftSM(config['lift']['name'] + '_state_machine', config)


if __name__ == '__main__':
    main(sys.argv)
