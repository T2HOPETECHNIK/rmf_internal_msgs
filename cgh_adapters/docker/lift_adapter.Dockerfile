FROM ros:humble AS cgh_lift_adapter

RUN mkdir -p /root/cgh_ws/src/
COPY cgh_lift_adapter /root/cgh_ws/src/cgh_lift_adapter
COPY scripts /root/cgh_ws/src/scripts

SHELL ["bash", "-c"]

RUN apt-get update && apt-get install -y python3-dev python3-pip libffi-dev libssl-dev cargo mosquitto mosquitto-clients apt-utils ros-humble-rmf-lift-msgs clang clang-tools lldb lld libstdc++-12-dev

RUN pip3 install requests urllib3 paho-mqtt

RUN cd /root/cgh_ws && sudo rosdep update --rosdistro $ROS_DISTRO && sudo rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
RUN colcon mixin update default
RUN export CXX=clang++
RUN export CC=clang
RUN cd /root/cgh_ws && colcon build --mixin release lld --packages-up-to cgh_lift_adapter

RUN cd /root/cgh_ws/
RUN ["chmod", "+x", "/root/cgh_ws/src/scripts/lift_adapter_entrypoint.sh"]

WORKDIR /root/cgh_ws/
ENTRYPOINT ["/root/cgh_ws/src/scripts/lift_adapter_entrypoint.sh"]