import json
import time
import math
import requests
from urllib.error import HTTPError
import paho.mqtt.client as mqtt


class BeaconClientAPI:
    def __init__(self, config):
        self.name = 'cgh_beacon_adapter'
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False

        self.web_prefix = 'http://' + config['web']['ip'] + \
                          ':' + str(config['web']['port'])
        self.mqtt_topic_suffix = config['mqtt']['beacon_request_topic']
        self.mqtt_response_topic = config['mqtt']['beacon_response_topic']

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            if self.mqtt_response_topic in msg.topic:
                payload = json.loads(msg.payload.decode())
                if not 'data' in payload:
                    return
                # Post beacon status to web
                self.update_web(payload)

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
        self.mqtt_client.loop_start()

        count = 0
        while not self.check_connection():
            if count >= self.timeout:
                print('Unable to connect to beacon client API.')
                break
            else:
                print('Unable to connect to beacon client API. Attempting to reconnect...')
                count += 1
            time.sleep(1)

        # Set up beacons
        self.beacons = {}
        assert 'beacons' in config
        self.alert_radius = config['alert_radius']
        # Map beacon to its location and robot within vicinity if any
        for id, loc in config['beacons'].items():
            self.beacons[id] = [loc, None]

    def check_connection(self):
        ''' Return True if connection to the beacon API server is successful'''
        if not self.connected:
            return False
        return True

    def update_beacon(self, robot_name, robot_pos):
        if self.mqtt_client is None:
            # If no MQTT client is set up, means there's no beacon signalling system
            return

        def _beacon_on(beacon_id):
            # Make sure topic is the same as the beacon config
            mqtt_topic = f'cgh/{beacon_id}/{self.mqtt_topic_suffix}'
            msg = {'id': beacon_id,
                   'toggle': 1}
            json_msg = json.dumps(msg)
            self.mqtt_client.publish(mqtt_topic, json_msg)

        def _beacon_off(beacon_id):
            # Make sure topic is the same as the beacon config
            mqtt_topic = f'cgh/{beacon_id}/{self.mqtt_topic_suffix}'
            msg = {'id': beacon_id,
                   'toggle': 0}
            json_msg = json.dumps(msg)
            self.mqtt_client.publish(mqtt_topic, json_msg)

        def _dist(A, B):
            assert(len(A) > 1)
            assert(len(B) > 1)
            return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)

        for beacon_id, beacon_data in self.beacons.items():
            beacon_loc = beacon_data[0]
            current_robot = beacon_data[1]
            # Check if this robot was registered to be near a beacon
            if current_robot == robot_name:
                # If robot was near a beacon but not anymore, turn beacon off
                if _dist(beacon_loc, robot_pos) > self.alert_radius:
                    _beacon_off(beacon_id)
                    self.beacons[beacon_id][1] = None

            # If a robot is within radius, turn beacon on
            if _dist(beacon_loc, robot_pos) < self.alert_radius:
                _beacon_on(beacon_id)
                self.beacons[beacon_id][1] = robot_name

    def update_web(self, beacon_data):
        url = self.web_prefix + f'/beacons'
        data = {}
        data['beacon_id'] = beacon_data['id']
        data['online'] = beacon_data['data']['online']
        data['category'] = beacon_data['data']['category']
        data['activated'] = beacon_data['data']['activated']
        data['level'] = beacon_data['data']['level']

        try:
            response = requests.post(url, timeout=self.timeout, json=data)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return True
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return None
