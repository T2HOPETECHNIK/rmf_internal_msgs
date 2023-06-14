#! /bin/bash

. /opt/ros/humble/setup.bash
. /root/cgh_ws/install/setup.bash
ros2 run cgh_door_adapter cgh_door_adapter -c /root/cgh_ws/src/configs/door_config.yaml