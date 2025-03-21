# Make lift calls with the -f flag
python3 fleet_managers/mqtt_fleet_manager.py -f 1
```
A list of all the custom robot states can be found in `CustomLiftStates`.


##### OPCUA
You may choose to test the OPCUA server with the sample fleet manager provided.
``` bash
# Request control of the lift
python3 fleet_managers/opcua_fleet_manager.py -c true

# Make lift request to Level 1
# Arguments: door_front, door_rear, floor, (optional) end_floor
python3 fleet_managers/opcua_fleet_manager.py -f true false 1

# Request front door open to indicate that robot is boarding the lift
# Arguments: door_front, door_rear, open
python3 fleet_managers/opcua_fleet_manager.py -d true false true

# Make lift request to Level 2
python3 fleet_managers/opcua_fleet_manager.py -f true false 2

# Request front door open to indicate that robot is exiting the lift
# Arguments: door_front, door_rear, open
python3 fleet_managers/opcua_fleet_manager.py -d true false true

# The robot state will automatically change to BOARDING once it reaches Level 2
# Release control of lift to indicate that the robot is done with the lift request
python3 fleet_managers/opcua_fleet_manager.py -c false
```


##### DDS (ROS2 msg)
DDS lift calls can be made by publishing ROS2 messages to specific topics. These topics can be found and modified in `configs/client_config.yaml`.
``` bash
# Request control of the lift
ros2 topic pub --once /lift_1/fleet_manager_control std_msgs/msg/Bool '{data: True}'

# Make a lift request to Level 1
ros2 topic pub --once /lift_1/fleet_manager_floor std_msgs/msg/Int32 '{data: 1}'

# Request front door open to indicate that robot is boarding the lift
ros2 topic pub --once /lift_1/fleet_manager_door std_msgs/msg/Bool '{data: True}'

# Make a lift request to Level 2
ros2 topic pub --once /lift_1/fleet_manager_floor std_msgs/msg/Int32 '{data: 2}'

# Request front door open to indicate that robot is exiting the lift
ros2 topic pub --once /lift_1/fleet_manager_door std_msgs/msg/Bool '{data: True}'

# Release control of lift to indicate that robot is done with the lift request
ros2 topic pub --once /lift_1/fleet_manager_control std_msgs/msg/Bool '{data: False}'
```


##### REST (FastAPI)
REST lift calls can be made by accessing the IP and endpoints specified in `configs/client_config.yaml` and `RESTServer.py` respectively. To test the provided REST server, you may use the interactive docs available at http://127.0.0.1:2211/docs.


## Multiple lift system with MQTT Broker Bridge

In a multiple lifts system, a MQTT broker bridge can be set up as a Lift Combiner and subscribe to the various MQTT topics published by all the lifts.

Add the following snippet to `/etc/mosquitto/conf.d/mosquitto.conf` after modifying the bridging broker address:
```
#connection
connection lift_combiner
address 192.168.0.131:1883


## Serve lift state machine pod start up

Right now, the lift state machine is hosted inside the server for the lift.

To start it, just to run  

```
python3 mqtt_state_machine/lift_state_machine.py -c /opt/rmf/install/adapter_configs/mc_lift_adapter_config.yaml
```
