import sys
import gpiod
import argparse
import json
import yaml
import time
import threading
import paho.mqtt.client as mqtt
import requests
from urllib.error import HTTPError

LED_CHIP = 2
LED_LINE_OFFSET = 8


class BeaconGPIOServer:
    def __init__(self, config):
        self.id = config['beacon']['name']
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False
        self.level = config['beacon']['level']
        self.prefix = 'http://' + config['beacon']['web_ip'] + \
                      ':' + str(config['beacon']['web_port'])

        def _get_led(chip, offset):
            chip = gpiod.chip(chip)
            led = chip.get_line(offset)
            config = gpiod.line_request()
            config.consumer = "Beacon"
            config.request_type = gpiod.line_request.DIRECTION_OUTPUT
            led.request(config)
            return led
        self.led = _get_led(LED_CHIP, LED_LINE_OFFSET)

        # Set up MQTT
        mqtt_server_url = config['beacon']['mqtt_server_url']
        mqtt_request_topic = config['beacon']['mqtt_request_topic']

        def _on_message(client, user_data, msg):
            if msg.topic != mqtt_request_topic:
                return
            payload = json.loads(msg.payload.decode())
            if payload['toggle']:
                print(f'Received signal to turn beacon on')
                self.toggle_beacon(1)
            else:
                print(f'Received signal to turn beacon off')
                self.toggle_beacon(0)

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'Beacon [{self.id}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'Beacon [{self.id}] failed to connect, return code {rc}')

        def _on_disconnect(client, userdata, rc):
            print(f'Disconnecting Beacon [{self.id}] due to {str(rc)}')
            client.connected_flag = False
            client.disconnect_flag = True
            self.connected = False

        self.mqtt_client = mqtt.Client(self.id)
        self.mqtt_client.username_pw_set(config['beacon']['mqtt_user'],
                                         config['beacon']['mqtt_password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_disconnect = _on_disconnect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_server_url)
        self.mqtt_client.subscribe(mqtt_request_topic)
        self.mqtt_client.loop_start()

        # Get it connecting
        count = 0
        while not self.connected:
            if count >= 10:
                print(f'Unable to connect to MQTT broker!')
                break
            else:
                print(f'Unable to connect to MQTT broker, attempting to reconnect...')
                count += 1
            time.sleep(1)

        try:
            while self.connected:
                self.post_data()
                time.sleep(1)
            # Exit while loop because of disconnect, we'll post data and restart the module
            self.post_data()
            sys.exit(1)
        except KeyboardInterrupt:
            self.mqtt_client.loop_stop()
            self.connected = False
            self.post_data()

    def toggle_beacon(self, value):
        self.led.set_value(value)

    def post_data(self):
        value = self.led.get_value()

        url = self.prefix + f'/beacons'
        data = {}
        data['beacon_id'] = self.id
        data['online'] = self.connected
        data['category'] = 'visual'
        data['activated'] = bool(value)
        data['level'] = self.level

        try:
            response = requests.post(url, timeout = self.timeout, json=data)
            response.raise_for_status()
            if self.debug:
                print(f'Response: {response.json()}')
            return True
        except HTTPError as http_err:
            print(f'HTTP error: {http_err}')
        except Exception as err:
            print(f'Other error: {err}')
        return None


# ------------------------------------------------------------------------------
# Main
# ------------------------------------------------------------------------------
def main(argv=sys.argv):
    parser = argparse.ArgumentParser(
        prog="cgh_beacon_server",
        description="Configure and spin up the beacon server")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    args = parser.parse_args(argv[1:])
    print(f"Starting beacon server...")

    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    beacon_server = BeaconGPIOServer(config)


if __name__ == '__main__':
    main(sys.argv)