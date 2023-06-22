#! /bin/bash

. /opt/ros/humble/setup.bash
. /root/cgh_ws/install/setup.bash
exec ros2 run cgh_fleet_adapter fleet_adapter_mirfm -c /root/cgh_ws/src/configs/mir_config.yaml -n /root/cgh_ws/src/configs/mir_nav.yaml