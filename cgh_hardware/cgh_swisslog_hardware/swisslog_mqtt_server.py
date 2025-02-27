import sys
import argparse
import json
import yaml
import paho.mqtt.client as mqtt
import socket
import time
import logging
from logging.handlers import RotatingFileHandler

class SwissLogUDPServer:
    def __init__(self, config, logger):
        self.logger = logger 
        self.logger.info("init swisslog server")
        swisslog_config = config['swisslog']
        udp_config = swisslog_config['UDP']
        mqtt_config = swisslog_config['mqtt']
        self.id = swisslog_config['name']
        self.timeout = 5  # seconds
        self.debug = False
        self.connected = True 
        self.dry_run = swisslog_config['dry_run']

        # Getting the 
        self.local_port = udp_config['port']
        self.buffer_size = udp_config['buffer_size']

        # Set up MQTT
        self.agv_response_topic = mqtt_config['agv_response_topic']
        def _on_message(client, user_data, msg):
            # Receive response from Orio
            self.logger.info("For debugging only, there should not be any response")

        def _on_connect(client, userdata, flags, rc):
            if rc == 0:
                self.logger.info(f'Swisslog [{self.id}] connected to MQTT broker!')
                self.connected = True
            else:
                logger.info(f'Swisslog [{self.id}] failed to connect, return code {rc}')

        self.mqtt_client = mqtt.Client()
        self.mqtt_client.username_pw_set(mqtt_config['user'],
                                         mqtt_config['password'])
        self.mqtt_client.on_connect = _on_connect
        self.mqtt_client.on_message = _on_message
        print(mqtt_config['server_url'])
        self.mqtt_client.connect(mqtt_config['server_url'])
        self.mqtt_client.loop_start()

        UDPServerSocket = socket.socket(family=socket.AF_INET, type=socket.SOCK_DGRAM)

        # Bind the socket to the IP address and port
        UDPServerSocket.bind(('', self.local_port))

        count = 0
        while not self.connected:
            if count >= self.timeout:
                print('Unable to connect to swisslog agv client API.')
                break
            else:
                print('Unable to connect to swisslog agv client API. Attempting to reconnect...')
                count += 1
            time.sleep(1)

        try:
            while self.connected:
                self.logger.warning("Starting to read UDP messages: %s" % self.local_port)
                bytesAddressPair = UDPServerSocket.recvfrom(self.buffer_size)
                message = bytesAddressPair[0]
                address = bytesAddressPair[1]

                self.logger.warning("Starting to read UDP messages: %s" %  message)
                my_json = message.decode('utf8').replace("'", '"')
                self.post_data(my_json)
                
                time.sleep(1)
            # Exit while loop because of disconnect, we'll post data and restart the module
            #self.post_data()
            sys.exit(1)
        except KeyboardInterrupt:
            logger.warning("Keyboard interrupt received")
            self.mqtt_client.loop_stop()
            self.connected = False
            
        except Exception as e: 
            self.mqtt_client.loop_stop()
            self.connected = False
            print(e)
            logger.error('Exception happened')
            #self.post_data("nothing")

    def get_value(self):
        if not self.dry_run:
            return self.led.get_value()
        else:
            return self.led

    def post_data(self, message):
        json_msg = json.dumps(message)
        self.mqtt_client.publish(self.agv_response_topic, message)
        self.logger.info("Posted message: " + message)

def initLogger():
    logging.basicConfig(
        level=logging.DEBUG,
        format='%(asctime)s.%(msecs)03d %(levelname)s %(module)s - %(funcName)s: %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S',
    )

    logger = logging.getLogger('swisslog_logger')

    handler = RotatingFileHandler('swisslog_UDP_MQTT_rotation.log', maxBytes=2000000, backupCount=10)
    logger.addHandler(handler)
    return logger

# ------------------------------------------------------------------------------
# Main
# ------------------------------------------------------------------------------
def main(argv=sys.argv):
    logger = initLogger()
    parser = argparse.ArgumentParser(
        prog="cgh_swisslog_server",
        description="Configure and spin up the swisslog_udb server")
    parser.add_argument("-c", "--config_file", type=str, required=True,
                        help="Path to the config.yaml file")
    args = parser.parse_args(argv[1:])
    logger.info(f"Starting swisslog mqtt server...")
    
    with open(args.config_file, "r") as f:
        config = yaml.safe_load(f)

    logger.warning("Started swisslog main")
    swisslog_server = SwissLogUDPServer(config, logger)


if __name__ == '__main__':
    main(sys.argv)
