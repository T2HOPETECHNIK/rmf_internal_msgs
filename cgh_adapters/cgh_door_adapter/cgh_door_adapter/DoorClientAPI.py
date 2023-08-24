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
    def __init__(self, config):
        self.name = 'cgh_door_adapter'
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False

        self.door_response = {}
        self.door_states = {}
        self.door_req_topics = {}

        # Set up MQTT
        self.mqtt_sub_topics = []
        for id, data in config['doors'].items():
            # Assign MQTT accordingly
            req_topic = data['door_request_topic']
            resp_topic = data['door_response_topic']
            self.mqtt_sub_topics.append((resp_topic, 0))
            self.door_req_topics[id] = req_topic

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            for topic in self.mqtt_sub_topics:
                if msg.topic in topic:
                    payload = json.loads(msg.payload.decode())
                    if not ('id' in payload and 'response' in payload and
                            'data' in payload):
                        return
                    door_id = payload['id']
                    # Response for open/close door request
                    if payload['response'] == 'open' or payload['response'] == 'close':
                        self.door_response[door_id] = payload['data']
                    # Response for read request
                    elif payload['response'] == 'read':
                        self.door_states[door_id] = payload['data']
                    break

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'[{self.name}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'[{self.name}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client(self.name)
        self.mqtt_client.username_pw_set(config['mqtt']['user'],
                                         config['mqtt']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(config['mqtt']['server_url'])
        self.mqtt_client.subscribe(self.mqtt_sub_topics)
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

    def open_door(self, door_id):
        self.toggle_door(door_id, 'open')

    def close_door(self, door_id):
        self.toggle_door(door_id, 'close')

    def toggle_door(self, door_id, toggle: str):
        msg = {'id': door_id,
               'request': toggle}
        json_msg = json.dumps(msg)
        print(f'Requesting door {toggle}...')
        door_request_topic = self.door_req_topics.get(door_id)
        self.mqtt_client.publish(door_request_topic, json_msg)

        # Wait up to x seconds for response from Orio MQTT bridge
        count = 0
        while count < self.timeout:
            door_response = self.door_response.get(door_id)
            if door_response:
                print(f'[{door_id}] Door {toggle} request success!')
                del self.door_response[door_id]
                return True
            elif door_response is False:
                print(f'[{door_id}] Door {toggle} request failed!')
                del self.door_response[door_id]
            count += 1
            time.sleep(1)
        # No response given
        print(f'[{door_id}] Failed to submit door {toggle} request.')
        return False

    def get_mode(self, door_id):
        msg = {'id': door_id,
               'request': 'read'}
        json_msg = json.dumps(msg)
        door_request_topic = self.door_req_topics.get(door_id)
        self.mqtt_client.publish(door_request_topic, json_msg)

        door_state = self.door_states.get(door_id)
        if door_state == True:
            return DoorMode.MODE_OPEN
        elif door_state == False:
            return DoorMode.MODE_CLOSED
        elif door_state is None:
            return DoorMode.MODE_OFFLINE
        else:
            return DoorMode.MODE_UNKNOWN
