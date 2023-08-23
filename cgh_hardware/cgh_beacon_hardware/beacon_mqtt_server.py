import sys
import gpiod
import argparse
import json
import yaml
import time
import paho.mqtt.client as mqtt

LED_CHIP = 2
LED_LINE_OFFSET = 8


class BeaconGPIOServer:
    def __init__(self, config):
        self.id = config['name']
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False
        self.level = config['level']
        self.dry_run = config['dry_run']

        if not self.dry_run:
            def _get_led(chip, offset):
                chip = gpiod.chip(chip)
                led = chip.get_line(offset)
                config = gpiod.line_request()
                config.consumer = "Beacon"
                config.request_type = gpiod.line_request.DIRECTION_OUTPUT
                led.request(config)
                return led
            self.led = _get_led(LED_CHIP, LED_LINE_OFFSET)
        else:
            self.led = 0

        # Set up MQTT
        mqtt_config = config['mqtt']
        mqtt_server_url = mqtt_config['server_url']
        mqtt_request_topic = mqtt_config['beacon_request_topic']
        self.mqtt_response_topic = mqtt_config['beacon_response_topic']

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
        self.mqtt_client.username_pw_set(mqtt_config['user'],
                                         mqtt_config['password'])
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
        if not self.dry_run:
            self.led.set_value(value)
        else:
            self.led = value
        print(f'Toggled beacon [{self.id}] value to [{value}]')

    def post_data(self):
        if not self.dry_run:
            value = self.led.get_value()
        else:
            value = self.led
        msg = {
            'id': self.id,
            'data': {
                'online': self.connected,
                'category': 'visual',
                'activated': bool(value),
                'level': self.level
            }
        }
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.mqtt_response_topic, json_msg)
        print(f'Posted data to beacon adapter: {msg}')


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

    beacon_server = BeaconGPIOServer(config['beacon'])


if __name__ == '__main__':
    main(sys.argv)