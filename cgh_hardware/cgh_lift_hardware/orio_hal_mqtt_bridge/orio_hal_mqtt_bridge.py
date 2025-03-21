import os
import sys
import yaml
import json
import time
import argparse
from datetime import datetime, timedelta
import threading

sys.path.append(os.path.join(os.path.dirname(__file__), '..'))

from api.MQTTClientAPI import MQTTClientAPI
from api.OrioClientAPI import OrioClientAPI

import logging
logging.basicConfig()


class OrioMQTTBridge:
    """
    The OrioMQTTBridge class.

    Bridges communication between Orio REST endpoints and the state
    machine and other MQTT clients.
    """

    def __init__(self, name, config):
        """
        The OrioMQTTBridge class initializer.

        @param name    The name of the bridge.
        @param config  The configuration needed to initialize the MQTT client.
        """

        ## The Orio REST client
        self.orio_client = OrioClientAPI(config)

        ## The name of the hardware this bridge is managing.
        self.name = config['lift']['name']

        self.logger = logging.getLogger(name)
        self.logger.setLevel(logging.INFO)

        def _on_message(client, user_data, msg):
            payload = json.loads(msg.payload.decode())
            if payload['request'] == 'config':
                self.get_config()
            elif payload['request'] == 'read':
                self.read()
            elif payload['request'] == 'write':
                write_req = payload['data']
                if 'state' not in write_req:
                    self.logger.info(f'Invalid write request!')
                    return
                self.write(write_req)
            else:
                self.logger.info(f'Invalid payload')

        ## The MQTT client for this module.
        self.mqtt_client = MQTTClientAPI(name,
                                         config,
                                         _on_message)
        self.mqtt_client.subscribe(self.mqtt_client.sm_request_topic)
        self.mqtt_client.mqtt_client.loop_start()

        ## The time gap between each update in seconds
        self.update_gap = 0.1

        # Export config file
        # with open('../configs/orio_config_updated.yaml', 'w') as outfile:
        #     yaml.dump(self.orio_client.config, outfile,
        #               default_flow_style=False)

        self.update_gap = 0.1  # number of seconds between each update
        self.update_thread = threading.Thread(target=self.update)
        self.update_thread.start()

    def get_config(self):
        """
        Retrieves the Orio configuration and publishes it to the state machine.
        """

        config_data = self.orio_client.get_config()

        # Publish MQTT
        msg = {}
        msg['name'] = self.name
        msg['response'] = 'config'
        msg['data'] = config_data
        self.mqtt_client.publish(self.mqtt_client.bridge_response_topic, msg)
        # self.logger.info(f'Printing config data from HAL: {config_data}')

    def read(self):
        """
        Retrieves the Orio pin statuses and publishes it to the state
        machine.
        """

        read_data = self.orio_client.read()

        # Publish MQTT
        msg = {}
        msg['name'] = self.name
        msg['response'] = 'read'
        msg['data'] = read_data
        self.mqtt_client.publish(self.mqtt_client.bridge_response_topic, msg)
        # self.logger.info(f'Printing read data from HAL: {read_data}')

    def write(self, write_req):
        """
        Writes the desired pin states to Orio.
        """

        write_response = self.orio_client.write(write_req)
        # Publish MQTT
        msg = {}
        msg['name'] = self.name
        msg['response'] = 'write'
        msg['data'] = False
        if write_response:
            msg['data'] = True
        self.mqtt_client.publish(self.mqtt_client.bridge_response_topic, msg)

    def update(self):
        """
        Starts a while loop that constantly updates the bridge with Orio's pin
        states and re-logins when the authentication expires.
        """

        try:
            while True:
                start_time = time.time()
                if self.orio_client is None or self.orio_client.token_expiry is None:
                    continue
                if self.orio_client.token_expiry - datetime.now() < \
                        timedelta(minutes=self.orio_client.token_refresh):
                    self.logger.info(f'Orio authentication expiring in '
                                     f'{self.orio_client.token_refresh} '
                                     f'minutes, refreshing login...')
                    self.orio_client.login()
                self.orio_client.read()
                end_time = time.time()
                n = self.update_gap - (end_time - start_time)
                if n > 0:
                    time.sleep(n)
        except KeyboardInterrupt:
            pass


def main(argv=sys.argv):
    parser = argparse.ArgumentParser()
    parser.add_argument('-c', '--client_config_file', type=str, required=True,
                        help='Path to the client configuration file for this lift')
    args = parser.parse_args(argv[1:])
    client_config_file = args.client_config_file

    # Import config
    with open(client_config_file, 'r') as config:
        try:
            config = yaml.load(config, Loader=yaml.SafeLoader)
        except yaml.YAMLError as exc:
            print(exc)

    bridge = OrioMQTTBridge(config['lift']['name'] + '_orio_bridge', config)


if __name__ == '__main__':
    main(sys.argv)
