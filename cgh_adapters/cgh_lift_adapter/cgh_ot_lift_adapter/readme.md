# General 

## Description 
Both files are copied from the cgh production server, which is running with OT, MC fleet apapters. 

It's also to resolve issues related to run two lift adapters with old lift Adapters. 


## testing locally 
illl 
## set up mqtt server 
## run script

### Preparation:

```shell 
    source /opt/ros/humble/setup.bash
    source ~/cgh_ws/install/setup.bash 
```

```shell
    ros2 run cgh_lift_adapter cgh_lift_adapter -c /home/hopetechnik/cgh_ws/src/SNW-CGH/cgh/config/ot_lift_adapter_config.yaml -n "lift001"
```

### normal mode 
```shell
mosquitto_pub -m '{"data":{"available_floors": ["1", "2"], "current_floor": 1, "destination_floor": 0, "direction": 0, "current_mode": 1}, "update": "xx"}' -t "orio/cgh-mb-romi
-lf001/sm_response_topic"
```

### firealarm mode 
```shell
mosquitto_pub -m '{"data":{"available_floors": ["1", "2"], "current_floor": 1, "destination_floor": 0, "direction": 0, "current_mode": 2}, "update": "xx"}' -t "orio/cgh-mb-romi
-lf001/sm_response_topic"
```