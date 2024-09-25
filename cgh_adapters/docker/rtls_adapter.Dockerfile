FROM ros:humble AS cgh_rtls_adapter

RUN mkdir -p /root/cgh_ws/src/
COPY cgh_rtls_adapter /root/cgh_ws/src/cgh_rtls_adapter
COPY scripts /root/cgh_ws/src/scripts

SHELL ["bash", "-c"]

# rmf-humble-fleet-msgs need to contain RTLSState.msg

# string message_number
# string event_type
# string entity_id
# string entity_name
# string date
# string last_loc_id
# string last_loc_name
# string previous_loc_id
# string entity_case
# string entity_type
# string entity_sub_type
# string entity_tag_id
# string ext_system_id
# string map_id
# float64 x
# float64 y
# float64 z
# float64 transformed_x
# float64 transformed_y

# TODO: fork the rmf_internal_msgs repo (https://github.com/open-rmf/rmf_internal_msgs) and add in this RTLSState.msg into rmf_fleet_msgs 

RUN apt-get update && apt-get install -y python3-dev python3-pip libffi-dev libssl-dev cargo mosquitto mosquitto-clients apt-utils ros-humble-rmf-fleet-msgs clang clang-tools lldb lld libstdc++-12-dev nano curl
RUN pip3 install paho-mqtt flask requests nudged

RUN cd /root/cgh_ws && sudo rosdep update --rosdistro $ROS_DISTRO && sudo rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
RUN colcon mixin update default
RUN export CXX=clang++
RUN export CC=clang

RUN bash -c "source /opt/ros/humble/setup.bash && cd /root/cgh_ws && colcon build --mixin release lld --packages-up-to cgh_rtls_adapter"

RUN cd /root/cgh_ws/
RUN ["chmod", "+x", "/root/cgh_ws/src/scripts/rtls_adapter_entrypoint.sh"]

WORKDIR /root/cgh_ws/
ENTRYPOINT ["/root/cgh_ws/src/scripts/rtls_adapter_entrypoint.sh"]