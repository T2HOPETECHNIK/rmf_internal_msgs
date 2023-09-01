#! /bin/bash

. /opt/ros/humble/setup.bash
. /root/cgh_ws/install/setup.bash
exec ros2 launch fleet_adapter_mir cgh_ot_test.launch.xml