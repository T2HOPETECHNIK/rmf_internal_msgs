ARG TAG="latest"

FROM rmf:$TAG

RUN mkdir -p /opt/rmf/src/cgh
RUN mkdir -p /opt/rmf/src/cgh/configs/
RUN mkdir -p /opt/rmf/src/cgh_beacon_adapter
RUN mkdir -p /opt/rmf/src/cgh_door_adapter
RUN mkdir -p /opt/rmf/src/cgh_lift_adapter
RUN mkdir -p /opt/rmf/src/cgh_fleet_adapter_mir

COPY /local-build/rmf-site/rmf-site-src/cgh/cgh /opt/rmf/src/cgh
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_maps /opt/rmf/src/cgh_maps
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_beacon_adapter /opt/rmf/src/cgh_beacon_adapter
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_door_adapter /opt/rmf/src/cgh_door_adapter
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_lift_adapter /opt/rmf/src/cgh_lift_adapter
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_fleet_adapter_mir /opt/rmf/src/cgh_fleet_adapter_mir
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_mc_fleet_adapter_mir /opt/rmf/src/cgh_mc_fleet_adapter_mir
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_fleet_adapter_mir_actions /opt/rmf/src/cgh_fleet_adapter_mir_actions
COPY /local-build/rmf-site/rmf-site-src/cgh/cgh_adapters/cgh_fleet_adapter_mir_tasks /opt/rmf/src/cgh_fleet_adapter_mir_tasks

SHELL ["bash", "-c"]

WORKDIR /opt/rmf

RUN pip3 install nudged urllib3 requests paho-mqtt
RUN apt-get update && apt-get install -y python3-dev python3-pip libffi-dev libssl-dev cargo mosquitto mosquitto-clients apt-utils clang clang-tools lldb lld libstdc++-12-dev ros-humble-rmf-fleet-adapter-python ros-humble-rmf-fleet-msgs ros-humble-rmf-task-msgs
RUN apt-get update && apt-get install -y vim python3-websocket python3-websockets telnet
RUN apt-get update && apt-get install -y vim python3-icecream mosquitto-clients
RUN apt-get update && apt-get install -y gdb


RUN apt-get update \
    && apt-get upgrade -y 
#\
#    && rosdep update 
#\
#    && rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y

RUN . /opt/ros/$ROS_DISTRO/setup.sh \
  && /ros_entrypoint.sh \
  colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# This is temp for local dev, to be removed
#RUN rm -rf build devel src

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
