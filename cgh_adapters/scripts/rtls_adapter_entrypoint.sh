#! /bin/bash

. /opt/ros/humble/setup.bash
. /root/cgh_ws/install/setup.bash
exec ros2 run cgh_rtls_adapter cgh_rtls_adapter -c /root/cgh_ws/src/cgh_rtls_adapter/configs/rtls_adapter_config.yaml