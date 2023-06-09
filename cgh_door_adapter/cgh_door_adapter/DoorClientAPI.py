import requests
from urllib.error import HTTPError
import json
import time
import enum
import paho.mqtt.client as mqtt
from rmf_door_msgs.msg import DoorMode


class DoorStates(enum.Enum):
    CLOSED = 0
    OPEN = 1
    MOVING = 2
    OFFLINE = 3


class DoorClientAPI:
    def __init__(self, mqtt_config):
        self.id = mqtt_config['id']
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False

        # Set up MQTT
        self.door_request_topic = mqtt_config['door_request_topic']
        self.door_response_topic = mqtt_config['door_response_topic']
        self.door_response = None
        self.door_state = False  # set some initial door state

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            if msg.topic == self.door_response_topic:
                payload = json.loads(msg.payload.decode())
                if not ('response' in payload and 'data' in payload):
                    return
                # Response for open/close door request
                if payload['response'] == 'open' or payload['response'] == 'close':
                    self.door_response = payload['data']
                # Response for read request
                elif payload['response'] == 'read':
                    self.door_state = payload['data']

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'Door [{self.id}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'Door [{self.id}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client(f'{self.id}_door_adapter')
        self.mqtt_client.username_pw_set(mqtt_config['user'],
                                         mqtt_config['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['server_url'])
        self.mqtt_client.subscribe(self.door_response_topic)
        self.mqtt_client.loop_start()

        count = 0
        while not self.check_connection():
            if count >= self.timeout:
                print('Unable to connect to door client API.')
                break
            else:
                print('Unable to connect to door client API. Attempting to reconnect...')
                count += 1
            time.sleep(1)

    def check_connection(self):
        ''' Return True if connection to the door API server is successful'''
        if not self.connected:
            return False
        return True

    def open_door(self):
        msg = {'id': self.id,
               'request': 'open'}
        json_msg = json.dumps(msg)
        print(f'Requesting door open...')
        self.mqtt_client.publish(self.door_request_topic, json_msg)

        # Wait up to x seconds for response from Orio MQTT bridge
        count = 0
        while count < self.timeout:
            if self.door_response:
                print(f'[{self.id}] Door close request success!')
                self.door_response = None
                return True
            elif self.door_response is False:
                print(f'[{self.id}] Door close request failed!')
                self.door_response = None
            count += 1
            time.sleep(1)
        # No response given
        print(f'[{self.id}] Failed to submit door close request.')
        return False

    def close_door(self):
        msg = {'id': self.id,
               'request': 'close'}
        json_msg = json.dumps(msg)
        print(f'Requesting door close...')
        self.mqtt_client.publish(self.door_request_topic, json_msg)

        # Wait up to x seconds for response from Orio MQTT bridge
        count = 0
        while count < self.timeout:
            if self.door_response:
                print(f'[{self.id}] Door close request success!')
                self.door_response = None
                return True
            elif self.door_response is False:
                print(f'[{self.id}] Door close request failed!')
                self.door_response = None
            count += 1
            time.sleep(1)
        # No response given
        print(f'[{self.id}] Failed to submit door close request.')
        return False

    def get_mode(self):
        msg = {'id': self.id,
               'request': 'read'}
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.door_request_topic, json_msg)

        if self.door_state == True:
            return DoorMode.MODE_OPEN
        elif self.door_state == False:
            return DoorMode.MODE_CLOSED
        elif self.door_state is None:
            return DoorMode.MODE_OFFLINE
        else:
            return DoorMode.MODE_UNKNOWN
