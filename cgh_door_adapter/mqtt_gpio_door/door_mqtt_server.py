import sys
import gpiod
import argparse
import json
import yaml
import time
import threading
import paho.mqtt.client as mqtt

# GPIO chip and offset values
LED_CHIP = 2
LED_LINE_OFFSET = 8


class DoorGPIOServer:
    def __init__(self, config):
        mqtt_config = config['door']['mqtt']
        self.id = mqtt_config['id']
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False

        def _get_led(chip, offset):
            chip = gpiod.chip(chip)
            led = chip.get_line(offset)
            config = gpiod.line_request()
            config.consumer = "Door"
            config.request_type = gpiod.line_request.DIRECTION_OUTPUT
            led.request(config)
            return led
        self.led = _get_led(LED_CHIP, LED_LINE_OFFSET)

        # Set up MQTT
        self.door_request_topic = mqtt_config['door_request_topic']
        self.door_response_topic = mqtt_config['door_response_topic']

        def _on_message(client, user_data, msg):
            # Receive response from Orio
            if msg.topic == self.door_request_topic:
                payload = json.loads(msg.payload.decode())
                if not 'request' in payload:
                    return
                if payload['request'] == 'open':
                    if self.get_value() == 1:
                        return
                    print(f'Received open request')
                    self.set_value(1)
                elif payload['request'] == 'close':
                    if self.get_value() == 0:
                        return
                    print(f'Received close request')
                    self.set_value(0)
                elif payload['request'] == 'read':
                    print(f'Received read request')
                    self.get_value()
                else:
                    unknown_request = payload['request']
                    print(f'Door [{self.id}] received unknown request: {unknown_request}')

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                print(f'Door [{self.id}] connected to MQTT broker!')
                self.connected = True
            else:
                print(f'Door [{self.id}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client(f'{self.id}_gpio_server')
        self.mqtt_client.username_pw_set(mqtt_config['user'],
                                         mqtt_config['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        self.mqtt_client.connect(mqtt_config['server_url'])
        self.mqtt_client.subscribe(self.door_request_topic)
        self.mqtt_client.loop_start()

        count = 0
        while not self.connected:
            if count >= self.timeout:
                print('Unable to connect to door client API.')
                break
            else:
                print('Unable to connect to door client API. Attempting to reconnect...')
                count += 1
            time.sleep(1)

        if self.connected:
            try:
                while True:
                    time.sleep(1)
            except KeyboardInterrupt:
                self.mqtt_client.loop_stop()


    def set_value(self, value):
        if value:
            request_str = 'open'
        else:
            request_str = 'close'
        msg = {'id': self.id,
               'response': request_str,
               'data': False}  # bool indicating success

        self.led.set_value(value)

        if self.led.get_value() == value:
            msg['data'] = True
            json_msg = json.dumps(msg)
            self.mqtt_client.publish(self.door_response_topic, json_msg)
            print(f'[{self.id}] Door {request_str} request success!')
        else:
            json_msg = json.dumps(msg)
            self.mqtt_client.publish(self.door_response_topic, json_msg)
            print(f'[{self.id}] Door {request_str} request failed!')

    def get_value(self):
        value = self.led.get_value()
        if value == 1:
            door_mode = 2
        else:
            door_mode = 0
        msg = {'id': self.id,
                'response': 'read',
                'data': door_mode}
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.door_response_topic, json_msg)


# ------------------------------------------------------------------------------
# Main
# ------------------------------------------------------------------------------
def main(argv=sys.argv):
    parser = argparse.ArgumentParser(
        prog="cgh_door_server",
        description="Configure and spin up the door server")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    args = parser.parse_args(argv[1:])
    print(f"Starting door server...")

    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    door_server = DoorGPIOServer(config)


if __name__ == '__main__':
    main(sys.argv)
