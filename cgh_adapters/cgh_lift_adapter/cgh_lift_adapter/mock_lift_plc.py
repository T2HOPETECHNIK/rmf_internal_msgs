import yaml
import argparse
import json
import time
import sys
import paho.mqtt.client as mqtt


class MockLiftPLC():
    def __init__(self, lift_name, mqtt_config, react):

        self.connected = False
        self.destination = None
        self.current_floor = 0
        self.lift_name = lift_name
        self.requested_time = None
        self.react = react

        name = 'mock_lift_plc'
        self.sm_response_topic = mqtt_config['topic']['state_machine_response']
        fleet_manager_topic = mqtt_config['topic']['fleet_manager']
        def _on_message(client, user_data, msg):
            # Receive response from Orio
            if msg.topic == fleet_manager_topic:
                payload = json.loads(msg.payload.decode())
                if 'request' in payload and 'robot' in payload:
                    if payload['request'] == 'control':
                        msg = {
                            'response': 'control',
                            'robot': payload['robot'],
                            'success': True,
                            'msg': None
                        }
                        json_msg = json.dumps(msg)
                        self.mqtt_client.publish(self.sm_response_topic, json_msg)
                        # If this is a release control request, set destination to None
                        if payload['data'] == False:
                            self.destination = None
                    elif 'destination' in payload:
                        # Accept request
                        msg = {
                            'response': payload['request'],
                            'robot': payload['robot'],
                            'success': True,
                            'msg': None
                        }
                        json_msg = json.dumps(msg)
                        self.mqtt_client.publish(self.sm_response_topic, json_msg)
                        # Update destination floor
                        self.destination = payload['destination']
                        self.requested_time = time.time()

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'[{name}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'[{name}] failed to connect, return code {rc}')

        # Set up MQTT client
        self.mqtt_client = mqtt.Client(name)
        self.mqtt_client.username_pw_set(mqtt_config['connect']['username'],
                                    mqtt_config['connect']['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['connect']['server_url'])
        self.mqtt_client.subscribe(fleet_manager_topic)
        self.mqtt_client.loop_start()

        now = time.time()
        while time.time() < now + 5.0 and not self.connected:
            print(f'Unable to connect to MQTT broker, attempting to reconnect...')
        if not self.connected:
            print(f'Failed to establish connection with MQTT broker.')
            sys.exit(1)

        # Start loop to update lift status
        try:
            while self.connected:
                self.update_lift_state()
                time.sleep(1)
        except KeyboardInterrupt:
            self.mqtt_client.loop_stop()
            self.connected = False

    def update_lift_state(self):
        msg = {
            'update': 'lift_status',
            'data': {
                'lift_name': 'cgh-mc-romi-lf001',
                'front_door': 1,
                'rear_door': 1,
                'current_mode': 4,
                'current_floor': self.current_floor,
                'direction': 2,
                'destination_floor': self.destination,
                'available_floors': ['CSSD_OT-B1',
                                     'CSSD_OT-L3',
                                     'CSSD_MC-B1',
                                     'CSSD_MC-L1',
                                     'CSSD_MC-L2',
                                     'CSSD_MC-L3',
                                     'CSSD_MC-L4']}}
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.sm_response_topic, json_msg)

        if self.current_floor != self.destination and \
                self.destination is not None and \
                self.requested_time is not None:
            now = time.time()
            if self.react:
                if now - self.requested_time > 10.0:
                    self.current_floor = self.destination


# ------------------------------------------------------------------------------
# Main
# ------------------------------------------------------------------------------
def main(argv=sys.argv):
    parser = argparse.ArgumentParser(
        prog="mock_lift_plc",
        description="Configure and spin up the mock lift server")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    parser.add_argument("-r", "--react", type=int, required=True,
                        help="Whether the lift reacts to a floor request")
    args = parser.parse_args(argv[1:])
    print(f"Starting mock lift server...")

    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    lift_server = MockLiftPLC(config['lift']['name'], config['mqtt'], args.react)


if __name__ == '__main__':
    main(sys.argv)
