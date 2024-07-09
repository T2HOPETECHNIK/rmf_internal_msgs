import sys
import gpiod
import argparse
import json
import yaml
import time
import paho.mqtt.client as mqtt
import threading

# GPIO chip and offset values
LED_CHIP = 2
LED_LINE_OFFSET = 8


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

        def output_toggle_thread(self):
            while (self.run_thread):
                self.led.set_value(self.output_state) #apply the latest output state
                time.sleep(3)
                self.led.set_value(0)
                time.sleep(1)
            

        if not self.dry_run:
            def _get_led(chip, offset):
                chip = gpiod.chip(chip)
                led = chip.get_line(offset)
                config = gpiod.line_request()
                config.consumer = "Door"
                config.request_type = gpiod.line_request.DIRECTION_OUTPUT
                led.request(config)
                return led
            self.led = _get_led(LED_CHIP, LED_LINE_OFFSET)

            door_io_toggler_thread = threading.Thread(target=output_toggle_thread, args=(self,), daemon=True)
            door_io_toggler_thread.start()

        else:
            self.led = 0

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
                    #self.set_value(0)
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

    def set_value(self, value):
        if value:
            request_str = 'open'
        else:
            request_str = 'close'
        msg = {'id': self.id,
               'response': request_str,
               'data': False}  # bool indicating success

        if not self.dry_run:
            #self.led.set_value(value)
            self.output_state = value # pass the door state set value to thread

            #if self.led.get_value() == value:
            if self.output_state == value:
                msg['data'] = True
                json_msg = json.dumps(msg)
                self.mqtt_client.publish(self.door_response_topic, json_msg)
                print(f'[{self.id}] Door {request_str} request success!')
            else:
                json_msg = json.dumps(msg)
                self.mqtt_client.publish(self.door_response_topic, json_msg)
                print(f'[{self.id}] Door {request_str} request failed!')
        else:
            self.led = value
            msg['data'] = True
            json_msg = json.dumps(msg)
            self.mqtt_client.publish(self.door_response_topic, json_msg)
            print(f'[{self.id}] Door {request_str} request success!')

    def get_value(self):
        if not self.dry_run:
            #return self.led.get_value()
            return self.output_state
        else:
            return self.led

    def post_data(self):
        if not self.dry_run:
            #value = self.led.get_value()
            value = self.output_state
        else:
            value = self.led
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
