FROM rmf:latest AS cgh_fleet_adapter

RUN mkdir -p /root/cgh_ws/src/configs/
COPY cgh /root/cgh_ws/src/cgh
COPY cgh_maps /root/cgh_ws/src/cgh_maps
COPY cgh_adapters /root/cgh_ws/src/cgh_adapters

SHELL ["bash", "-c"]

WORKDIR /root/cgh_ws

RUN apt-get update && apt-get install -y python3-dev python3-pip libffi-dev libssl-dev cargo mosquitto mosquitto-clients apt-utils clang clang-tools lldb lld libstdc++-12-dev

RUN pip3 install nudged urllib3 requests paho-mqtt

RUN apt-get update \
    && apt-get upgrade -y \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -yr

RUN . /opt/ros/$ROS_DISTRO/setup.sh \
  && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-up-to cgh_fleet_adapter_mir cgh cgh_maps

RUN cd /root/cgh_ws/
RUN ["chmod", "+x", "/root/cgh_ws/src/cgh_adapters/scripts/fleet_adapter_entrypoint.sh"]

ENTRYPOINT ["/root/cgh_ws/src/cgh_adapters/scripts/fleet_adapter_entrypoint.sh"]