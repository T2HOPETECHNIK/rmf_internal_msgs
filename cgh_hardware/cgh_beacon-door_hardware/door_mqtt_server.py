import sys
import gpiod
import argparse
import json
import yaml
import time
import paho.mqtt.client as mqtt
import threading


class DoorGPIOServer:
    def __init__(self, config):
        mqtt_config = config['mqtt']
        self.id = config['name']
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = False
        self.dry_run = config['dry_run']
        self.output_state = 0
        self.run_thread = True
        self.led_write = None

        if not self.dry_run:
            def _get_led(chip, offset, direction):
                chip = gpiod.chip(chip)
                led = chip.get_line(offset)
                config = gpiod.line_request()
                config.consumer = "Door"
                config.request_type = direction
                led.request(config)
                return led
            self.led_read = _get_led(config['led_chip'],
                                     config['led_chip_read'],
                                     gpiod.line_request.DIRECTION_INPUT)
            self.led_write = _get_led(config['led_chip'],
                                      config['led_chip_write'],
                                      gpiod.line_request.DIRECTION_OUTPUT)

            def output_toggle_thread(self):
                while (self.run_thread):
                    if self.led_write is not None:
                        time.sleep(1)
                        self.led_write.set_value(self.output_state) #apply the latest output state
                        time.sleep(3)
                        self.led_write.set_value(0)
                    time.sleep(1)

            door_io_toggler_thread = threading.Thread(target=output_toggle_thread, args=(self,), daemon=True)
            door_io_toggler_thread.start()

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
                    if self.output_state == 1:
                        # If the output state we are using to toggle the pins is
                        # already 1, no need to set it again
                        return
                    print(f'Received open request')
                    self.output_state = 1
                elif payload['request'] == 'close':
                    if self.output_state == 0:
                        # If the output state we are using to toggle the pins is
                        # already 0, no need to set it again
                        return
                    print(f'Received close request')
                    self.output_state = 0 # pass the door state set value to thread
                elif payload['request'] == 'read':
                    print(f'Received read request')
                    self.post_data()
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

        try:
            while self.connected:
                self.post_data()
                time.sleep(1)
            # Exit while loop because of disconnect, we'll post data and restart the module
            self.post_data()
            self.run_thread = False
            sys.exit(1)
        except KeyboardInterrupt:
            self.mqtt_client.loop_stop()
            self.connected = False
            self.post_data()
            self.run_thread = False

    def get_value(self):
        if not self.dry_run:
            return self.led_read.get_value()
        else:
            return self.output_state

    def post_data(self):
        if not self.dry_run:
            value = self.led_read.get_value()
        else:
            value = self.output_state
        msg = {'id': self.id,
                'response': 'read',
                'data': value}
        json_msg = json.dumps(msg)
        self.mqtt_client.publish(self.door_response_topic, json_msg)
        print(f'Posted status to door adapter: {msg}')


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

    door_server = DoorGPIOServer(config['door'])


if __name__ == '__main__':
    main(sys.argv)
