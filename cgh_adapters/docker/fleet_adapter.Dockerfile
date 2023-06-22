FROM ros:humble AS cgh_fleet_adapter

RUN mkdir -p /root/cgh_ws/src/configs/
COPY cgh_fleet_adapter /root/cgh_ws/src/cgh_fleet_adapter
COPY scripts /root/cgh_ws/src/scripts
COPY fleet_adapter_mir /root/cgh_ws/src/fleet_adapter_mir

SHELL ["bash", "-c"]

RUN apt-get update && apt-get install -y python3-dev python3-pip libffi-dev libssl-dev cargo mosquitto mosquitto-clients apt-utils ros-humble-rmf-fleet-adapter-python ros-humble-rmf-fleet-msgs ros-humble-rmf-task-msgs clang clang-tools lldb lld libstdc++-12-dev

RUN pip3 install nudged urllib3 requests paho-mqtt

RUN cd /root/cgh_ws && sudo rosdep update --rosdistro $ROS_DISTRO && sudo rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
RUN colcon mixin update default
RUN export CXX=clang++
RUN export CC=clang
RUN cd /root/cgh_ws && colcon build --mixin release lld --packages-up-to cgh_fleet_adapter

RUN cd /root/cgh_ws/
RUN ["chmod", "+x", "/root/cgh_ws/src/scripts/fleet_adapter_entrypoint.sh"]

WORKDIR /root/cgh_ws/
ENTRYPOINT ["/root/cgh_ws/src/scripts/fleet_adapter_entrypoint.sh"]