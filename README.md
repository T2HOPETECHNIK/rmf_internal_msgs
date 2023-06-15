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
    git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git
    ```

3. Import additional repos listed in rmf.repos
    ```bash
    vcs import . < romih-production-cgh/cgh.repos
    ```

Ensure that you have RMF installed and sourced in your workspace.


## Docker and Run

Most of these components can be run simultaneously as containers. Follow the linked instructions to build the Docker images for the [adapters](cgh_adapters/README.md) or the [hardware](cgh_hardware/README.md).

### Run all containers

The `docker-compose.yml` provided runs all containers (excluding hardware) at one go.
```bash
cd ~/cgh_ws/src/romih-production-cgh/docker/
docker-compose -f docker-compose.yml up
```


## Build

Alternatively if you would like to build them from source for testing purposes, install the required dependencies and build your workspace.
```bash
cd ~/cgh_ws

# Install dependencies
rosdep install --from-paths src --ignore-src --rosdistro humble -y

# Build
colcon build --mixin release lld
```

Note: The hardware components should only be run as Docker containers on the hardware/simulators themselves.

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

Note: Accepted fields for `request` include: `open`, `close`, or `read`

**Test with RMF Demos**

Door MQTT server can also be tested with `rmf_demos` Office world to observe how it works with RMF and the CGH door adapter.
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
Make sure to have your ROS_DOMAIN_ID match that of the lift adapter container.

## Run

The various adapters help RMF to communicate with both the robot fleets and hardware. Refer to the instructions below on how you can get each component running:

### Fleet Adapter

The fleet adapter enables RMF to send navigation, docking and custom action requests to the mobile robot fleets, and also retrieve robot states to keep updated about the robot's whereabouts, battery level, etc. for task optimization.

**Simulation**

To run the fleet adapter in simulation, we have prepared a launch file that launches both the simulation and the fleet adapter with a single command:
```bash
source ~/cgh_ws/install/setup.bash
TODO: Add instructions for simulation launch here
```

**With hardware**

To run the fleet adapter with actual MiR Fleet, you can launch it independently:
```bash
source ~/cgh_ws/install/setup.bash
ros2 run cgh_fleet_adapter fleet_adapter_mirfm -c <path_to_mir_config> -n <path_to_mir_nav>
```

**Note:** For both simulation and actual robot, ensure that the `mir_config.yaml` is updated accordingly.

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