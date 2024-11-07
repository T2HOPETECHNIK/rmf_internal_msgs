# Swisslog UDB to MQTT converter 

## In house develepment and testing 

### Step 1：Build docker image

Build the docker image using the follwoing commands

```
# Navigate to the cgh_swisslog_hardware directory 
cd cgh_hardware/cgh_swisslog_hardware
# Build the docker image 
docker build -t orio-swisslog-cgh -f docker/Dockerfile .
```

### Step 2：Run docker compose to put up the 3 docker images

```
# Getting up the containers 
docker compose -f docker/docker-compose.yml up
```
We should be able to see the logs like this: 
```
swisslog-agv-app-MB-1  | 2024-11-05 09:20:01.624 INFO swisslog_mqtt_server - main: Starting swisslog mqtt server...
swisslog-agv-app-IB-1  | 2024-11-05 09:20:01.636 INFO swisslog_mqtt_server - main: Starting swisslog mqtt server...
swisslog-agv-app-MB-1  | 2024-11-05 09:20:01.642 WARNING swisslog_mqtt_server - main: Started swisslog main
swisslog-agv-app-MB-1  | 2024-11-05 09:20:01.642 INFO swisslog_mqtt_server - __init__: init swisslog server
swisslog-agv-app-IB-1  | 2024-11-05 09:20:01.644 WARNING swisslog_mqtt_server - main: Started swisslog main
swisslog-agv-app-IB-1  | 2024-11-05 09:20:01.645 INFO swisslog_mqtt_server - __init__: init swisslog server
swisslog-agv-app-MB-1  | 2024-11-05 09:20:01.650 WARNING swisslog_mqtt_server - __init__: Starting to read UDP messages: 11301
swisslog-agv-app-IB-1  | 2024-11-05 09:20:01.651 WARNING swisslog_mqtt_server - __init__: Starting to read UDP messages: 11300
swisslog-agv-app-IB-1  | 2024-11-05 09:20:02.663 INFO swisslog_mqtt_server - _on_connect: Swisslog [cgh-romi-swisslog] connected to MQTT broker!
```
### Step 3: Testing 

Start new terminals and run the UDP server for testing 
```
# Run UDP simulation server for IB: Port 11300
python3 UDP_client_IB.py

# Run UDP simulation server for IB: Port 11301
python3 UDP_client_MB.py
```
After that the terminal that dockers logs will show the swisslog messages

```
...
swisslog-agv-app-IB-1  |             "currentPose": {
swisslog-agv-app-IB-1  |                 "x": -82341,
swisslog-agv-app-IB-1  |                 "y": -71017,
swisslog-agv-app-IB-1  |                 "orientation": 0,
swisslog-agv-app-IB-1  |                 "level": 1
swisslog-agv-app-IB-1  |             },
swisslog-agv-app-IB-1  |             "checkpoints": [
swisslog-agv-app-IB-1  |                 {
swisslog-agv-app-IB-1  |                   
...
```

Testing in romi-h enviroment, starting the romi-h read only adaptors 

```
# source the romi-h enviroment 
source ~/cgh_ws/install/setup.bash 
cd cgh_adapters/cgh_mc_fleet_adapter_mir/cgh_mc_fleet_adapter_mir
# start read only adpators 
python3 read_only_fleet_driver.py -c ../../../cgh/config/cgh/read_only_config.yaml
```

After that we can check the rostopic using command in a different terminal 
```
# source the romit-h enviroment 
source ~/cgh_ws/install/setup.bash 
# list all the topics
ros2 topic list
```
We should be able to see one of the topic is 
```
/fleet_states
```
And after that, run the command below to see the topic details  
```
ros2 topic echo /fleet_states
```
The console should be able to print out all the topics 
```
...
    yaw: 0.10471975803375244
    obey_approach_speed_limit: false
    approach_speed_limit: 0.0
    level_name: CSSD_MC-B1
    index: 0
  path:
...
```

## Deployment on the orio box

Build the docker image in arm64 using the follow command

```
cd /cgh_hardware/cgh_swisslog_hardware
# if the command below fails, need to search online to get some plug for docker to resolve the issue 
docker build --platform linux/arm64 -t orio-swisslog-cgh -f docker/Dockerfile .
```

Export the docker image inside the same folder using command

```
docker save -o orio-swisslog-cgh.tar.gz orio-swisslog-cgh
```

Copy the entire cgh_swisslog_hardware folder to orio box for deployment 

```

cp cgh_swisslog_hardware /data/orio 
docker load -i cgh_swisslog_hardware.tar.gz
docker-compose -f docker/docker-compose.yml up 

```

We can still use the test file for testing purpose if not connected to the swisslog network

## Other references
[Ssh and password for orio](https://hope-amps.atlassian.net/wiki/spaces/SC/pages/5013712/Door+Beacon+End-to-End+Testing)
[Setup in orio](https://hope-amps.atlassian.net/wiki/spaces/S/pages/49053702/How+to+configure+ORIO+box+using+ethernet+cable)