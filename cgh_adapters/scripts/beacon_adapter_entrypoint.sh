#! /bin/bash

. /opt/ros/humble/setup.bash
. /root/cgh_ws/install/setup.bash
exec ros2 run cgh_beacon_adapter cgh_beacon_adapter -c /root/cgh_ws/src/configs/beacon_adapter_config.yaml