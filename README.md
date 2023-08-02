# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)


## Set up

1. Create a workspace
    ```bash
    mkdir -p ~/cgh_ws/src
    ```

2. Clone the codebase
    ```bash
    cd ~/cgh_ws/src
    git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git -b xiyu/deploy
    ```

3. Import additional repos listed in cgh.repos
    ```bash
    vcs import . < romih-production-cgh/cgh.repos
    ```

Importing these repos ensures that you have [RMF](https://github.com/open-rmf/rmf) and [Orio](https://github.com/osrf/orio/tree/xiyu/state-machine) installed and sourced in your workspace. Make sure to follow the [Setup](https://github.com/open-rmf/rmf#setup) section to ensure that you have all dependencies before proceeding to install RMF.


## Docker and Run

<img src="./cgh_internal_testing.png">

All of the components can be run as Docker containers. The adapters and hardware components should be built and run separately.

### Important
**Note:** The images are currently tagged with the date of the last update. Do remember to modify this date accordingly when you build your Docker images at a later time.

**Note** Remember to update the config files for all adapters and hardware. Sample files can be found under the `configs/` folder.


### Adapters

You can build and run the adapter containers at one go, together with an MQTT broker, using this `docker-compose.yml`:
```bash
cd ~/cgh_ws/src/romih-production-cgh/docker/
docker-compose -f docker-compose.yml up
```

### Hardware

Upload the corresponding folders to the hardware.
- `cgh_beacon_hardware/` to beacons
- `cgh_door_hardware/` to doors
- `configs/` to both (you can selectively add/remove the relevant config files)

Each door and beacon will be assigned their own config file. **You will have to update the configs and upload them to the hardware in the appropriate directory, or modify the `docker-compose` file to set the correct file location.** You may then launch the `docker-compose` file found in the respective folders. This spins up a door/beacon MQTT server that allows the hardware components to receive commands from the adapters to switch its pins on or off.

Run the following on the appropriate hardware:

**Beacon MQTT server**
```bash
cd cgh_beacon_hardware/docker/
docker-compose -f docker-compose.yml up
```

**Door MQTT server**
```bash
cd cgh_door_hardware/docker/
docker-compose -f docker-compose.yml up
```

**ORio Lift**

For lift hardware integration, the relevant code can be found in the `orio` repository (which should be imported during Setup). Upload the codebase to the lift hardware, then navigate to its `docker/` folder and launch the `docker-compose` file found.

Like before, make sure to update the corresponding lift configs in the appropriate directory.

```bash
cd orio/docker/
docker-compose -f docker-compose.yml up
```


## Build

Alternatively if you would like to build them from source for testing purposes, install the required dependencies and build your workspace.
```bash
cd ~/cgh_ws

# Install dependencies
rosdep install --from-paths src --ignore-src --rosdistro humble -y

# Compile with clang as compiler and lld as linker
sudo apt update
sudo apt install clang clang-tools lldb lld libstdc++-12-dev

# Build
source /opt/ros/humble/setup.bash
export CXX=clang++
export CC=clang
colcon build --mixin release lld
```

**Note:** The hardware components should only be run as Docker containers on the hardware/simulators themselves.

## Test

These tests can be conducted with the appropriate hardware installed and the sample configs provided in `configs/`. You will also need to install Mosquitto for some of these tests:
```bash
sudo apt install mosquitto mosquitto-clients
```

### Beacon

With the beacon container running,

**Test with MQTT publisher**

Publish MQTT messages with parameters from your `beacon_config.yaml`. For example, with the sample config provided, run
```bash
mosquitto_pub -h localhost -t cgh/beacon_1/toggle_beacon_topic -m '{"id": "beacon_1", "toggle": true}' -u orio -P oriopw
```

Note: Currently we can only test with MQTT publishing as testing with the fleet adapter would require a MiR robot.

### Door

With the door container running,

**Test with MQTT publisher**

Publish MQTT messages with parameters from your `door_config.yaml`. For example, with the sample config provided, run
```bash
mosquitto_pub -h localhost -t cgh/coe_door/door_request_topic -m '{"id": "coe_door", "request": "open"}' -u orio -P oriopw
```

**Note:** Accepted fields for `request` include: `open`, `close`, or `read`

**Test with RMF Demos**

Door MQTT server can also be tested with `rmf_demos` Office world to observe how it works with RMF and the CGH door adapter.

**Note:** we are **not** driving the simulation doors with these commands, but mirroring the simulation and demonstrating how the door adapter can receive messages from RMF and translate them to the hardware.

1. Launch the Office demo world.
    ```bash
    # Make sure to have RMF and RMF Demos built and sourced
    # Also make sure that the local ROS_DOMAIN_ID matches the container ID
    ros2 launch rmf_demos_gz office.launch.xml
    ```
2. Ensure that the `cgh-door-adapter` container is up and running.
3. Send any patrol task that requires tinyRobot to navigate into the COE. The commands sent to `coe_door` will translate to the signals received by the door MQTT server via the door adapter.
    ```bash
    ros2 run rmf_demos_tasks dispatch_patrol -p tinyRobot1_charger coe -n 1 --use_sim_time
    ```

### Lift

**Test with ROS 2 message**

The integration between Orio and the lift adapter can be tested by publishing ROS 2 messages in the following sequence:
1. Request for control and send lift to level `1F` to pick up the robot
    ```bash
    ros2 topic pub /lift_requests rmf_lift_msgs/msg/LiftRequest '{lift_name: lift_1, request_type: 1, destination_floor: 1F, door_state: 2}' --once
    ```
2. Once the robot is in the lift, request the lift to go to level `2F`
    ```bash
    ros2 topic pub /lift_requests rmf_lift_msgs/msg/LiftRequest '{lift_name: lift_1, request_type: 1, destination_floor: 2F, door_state: 2}' --once
    ```
3. After the robot is done exiting the lift, end the lift session
    ```bash
    ros2 topic pub /lift_requests rmf_lift_msgs/msg/LiftRequest '{lift_name: lift_1, request_type: 0, door_state: 0}' --once
    ```
Make sure to have your `ROS_DOMAIN_ID` match that of the lift adapter container.

## Run

The various adapters help RMF to communicate with both the robot fleets and hardware. Refer to the instructions below on how you can get each component running:

### Fleet Adapter

The fleet adapter enables RMF to send navigation, docking and custom action requests to the mobile robot fleets, and also retrieve robot states to keep updated about the robot's whereabouts, battery level, etc. for task optimization.

**With hardware**

Ensure that the `mir_config.yaml` is updated accordingly.

To run the fleet adapter with actual MiR Fleet, you can launch it independently:
```bash
source ~/cgh_ws/install/setup.bash
ros2 run cgh_fleet_adapter fleet_adapter_mirfm -c <path_to_mir_config> -n <path_to_mir_nav>
```

### Door Adapter
```bash
source ~/cgh_ws/install/setup.bash
ros2 run cgh_door_adapter cgh_door_adapter -c <path_to_door_config>
```

### Lift Adapter
```bash
source ~/cgh_ws/install/setup.bash
ros2 run cgh_lift_adapter cgh_lift_adapter -c <path_to_lift_config>
```

## Simulation

**Note** This requires an active MQTT broker with configured authentication to work, as the fleet adapter helps to send signals to the beacon hardware via MQTT. You may wish to use the `docker-compose-mqtt.yml` in `cgh_adapters/docker/`.

To run the simulation (gz fortress) use the launch file:

```
# source workspace
source ~/cgh_ws/install/setup.bash

# launch simulation
ros2 launch cgh cgh_sim.launch.xml
```

You can use the `deliver_all.sh` script to submit a series of tasks to pickup and dropoff trolleys
