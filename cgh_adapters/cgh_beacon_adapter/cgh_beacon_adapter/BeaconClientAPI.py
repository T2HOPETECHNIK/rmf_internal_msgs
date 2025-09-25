import json
import time
import math
import requests
from urllib.error import HTTPError
import paho.mqtt.client as mqtt

from rmf_fleet_msgs.msg import BeaconState, Location


class BeaconData:
    def __init__(self, name, location, map, robot=None):
        self.name = name
        self.location = location
        self.map = map
        self.robot = robot

class BeaconClientAPI:
    def __init__(self, config, update_pub):
        self.name = 'cgh_beacon_adapter'
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False
        self.update_pub = update_pub

        # Set up beacons
        self.beacons = {}
        self.beacon_req_topics = {}
        self.mqtt_sub_topics = []
        self.alert_radius = config.get('alert_radius', 5.0)
        self.hall_radius = 0.5*config.get('hallway_width', 3.0)
        self.check_radius = config.get('check_radius', False)
        assert 'beacons' in config
        for id, data in config['beacons'].items():
            # Map beacon to its location and robot within vicinity if any
            self.beacons[id] = BeaconData(name=id,
                                          location=data['location'],
                                          map=data['level_name'])
            # Assign MQTT topics accordingly
            req_topic = data['beacon_request_topic']
            resp_topic = data['beacon_response_topic']
            self.mqtt_sub_topics.append((resp_topic, 0))
            self.beacon_req_topics[id] = req_topic

        self.web_prefix = config['web']['url']

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            for topic in self.mqtt_sub_topics:
                if msg.topic in topic:
                    payload = json.loads(msg.payload.decode())
                    if not 'data' in payload:
                        return
                    # Post beacon status to web
                    # Removed temporarily in favor of ROS 2 publisher
                    # self.update_web(payload)
                    self.publish_update(payload)
                    break

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'[{self.name}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'[{self.name}] failed to connect, return code {rc}')

        def _on_disconnect(client, userdata, rc):
            print(f'[{self.name}] disconnected from MQTT broker, return code {rc}')
            self.connected = False  

        self.mqtt_client = mqtt.Client(self.name)
        self.mqtt_client.username_pw_set(config['mqtt']['user'],
                                         config['mqtt']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(config['mqtt']['server_url'])
        self.mqtt_client.on_disconnect  = _on_disconnect
        self.mqtt_client.subscribe(self.mqtt_sub_topics)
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

    def check_connection(self):
        ''' Return True if connection to the beacon API server is successful'''
        if not self.connected:
            return False
        return True
    
    def beacon_on(self, beacon_id):
        # Make sure topic is the same as the beacon config
        msg = {'id': beacon_id,
                'toggle': 1}
        json_msg = json.dumps(msg)
        beacon_request_topic = self.beacon_req_topics.get(beacon_id)
        self.mqtt_client.publish(beacon_request_topic, json_msg)

    def beacon_off(self, beacon_id):
        # Make sure topic is the same as the beacon config
        msg = {'id': beacon_id,
                'toggle': 0}
        json_msg = json.dumps(msg)
        beacon_request_topic = self.beacon_req_topics.get(beacon_id)
        self.mqtt_client.publish(beacon_request_topic, json_msg)

    def is_near(self,
                beacon_data: BeaconData,
                robot_data: Location):
        # If not on the same map, it is not near
        if beacon_data.map != robot_data.level_name:
            return False

        beacon_loc = beacon_data.location
        robot_pos = [robot_data.x, robot_data.y]
        # If "near" is defined by whether the robot is within the radius of the beacon,
        # just return that
        if self.check_radius:
            return self.dist(beacon_loc, robot_pos) < self.alert_radius

        # Otherwise, check if robot is within the vertical/horizontal boundary boxes
        # relative to the beacon
        if (beacon_loc[0] - self.alert_radius < robot_pos[0] < beacon_loc[0] + self.alert_radius) \
                and (beacon_loc[1] - self.hall_radius < robot_pos[1] < beacon_loc[1] + self.hall_radius):
            return True
        elif (beacon_loc[0] - self.hall_radius < robot_pos[0] < beacon_loc[0] + self.hall_radius) \
                and (beacon_loc[1] - self.alert_radius < robot_pos[1] < beacon_loc[1] + self.alert_radius):
            return True
        return False

    def update_beacon(self, robot_name, robot_loc: Location): 
        if self.mqtt_client is None:
            # If no MQTT client is set up, means there's no beacon signalling system
            return

        # if beacon client lost connection with the server, will not update beacon 
        if not self.connected: 
            return

        for beacon_id, beacon_data in self.beacons.items():
            current_robot = beacon_data.robot
            # Check if this robot was registered to be near a beacon
            if current_robot == robot_name:
                # If robot was near a beacon but not anymore, turn beacon off
                if not self.is_near(beacon_data, robot_loc):
                    self.beacon_off(beacon_id)
                    self.beacons[beacon_id].robot = None

            # If a robot is within radius, turn beacon on
            if self.is_near(beacon_data, robot_loc):
                self.beacon_on(beacon_id)
                self.beacons[beacon_id].robot = robot_name

    def publish_update(self, beacon_data):
        msg = BeaconState()
        msg.id = beacon_data['id']
        msg.online = beacon_data['data']['online']
        msg.category = beacon_data['data']['category']
        msg.activated = beacon_data['data']['activated']
        msg.level = beacon_data['data']['level']
        self.update_pub.publish(msg)

    def update_web(self, beacon_data):
        beacon_id = beacon_data['id']
        online = beacon_data['data']['online']
        category = beacon_data['data']['category']
        activated = beacon_data['data']['activated']
        level = beacon_data['data']['level']

        url = self.web_prefix + \
            f'/beacons?beacon_id={beacon_id}&online={online}&' + \
            f'category={category}&activated={activated}&level={level}'

        try:
            response = requests.post(url, timeout=self.timeout)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return True
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return None

    def dist(self, A, B):
        assert(len(A) > 1)
        assert(len(B) > 1)
        return math.sqrt((A[0] - B[0])**2 + (A[1] - B[1])**2)
