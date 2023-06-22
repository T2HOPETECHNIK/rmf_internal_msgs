#! /bin/bash

. /opt/ros/humble/setup.bash
. /root/cgh_ws/install/setup.bash
exec ros2 run cgh_lift_adapter cgh_lift_adapter -c /root/cgh_ws/src/configs/lift_config.yaml -n lift_1