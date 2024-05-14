#! /bin/bash

echo "ORIO multiappp image for door and beacon, no default application added to entrypoint, following are few possible applications that may be run:"

echo "- MQTT broker: mosquitto"
echo "- Beacon application: python3 /orio/beacon_mqtt_server.py -c /orio/configs/beacon_config.yaml"
echo "- Door application: python3 /orio/door_mqtt_server.py -c /orio/configs/door_config.yaml"

