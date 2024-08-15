# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)

<img src="./cgh_diagram.png">


This README provides steps to setup and conduct testing for each of these components **locally**. For debugging steps on HCloud, refer to the CGH Remote Support Guide.


## Set up

To run things locally, follow the steps below to set up a workspace with RMF and the existing deployment codebase.

### Pre-requisite

#### ROS 2 Humble
Make sure that you have ROS 2 Humble installed. You may either follow the steps [here](https://docs.ros.org/en/humble/Installation.html) to install it in an Ubuntu 22.04 Jammy Jellyfish environment, or create a docker container with the `ros:humble` image.

#### Non-ROS dependencies for RMF
You will also need to follow the steps in [Open-RMF setup](https://github.com/open-rmf/rmf#setup) to install the required packages for RMF.

You may stop before the `Binary installation` section, as we will be installing RMF a little differently.

### Setup CGH and Open-RMF

As we are currently undergoing active development for the deployment, it is encouraged to build and run RMF from source instead of installing its binaries.

1. Create a workspace
    ```bash
    mkdir -p ~/cgh_ws/src
    ```

2. Clone the codebase and import relevant RMF repos

   Depending on what you're running, you'd have to check out to different sets of branches of RMF and deployment code.

   **OT deployment**
   ```bash
   cd ~/cgh_ws/src
   git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git -b cgh/deploy
   cd ~/cgh_ws
   vcs import src < romih-production-cgh/ot.repos
   ```

   **MC deployment**
   ```bash
   cd ~/cgh_ws/src
   git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git -b cgh/deploy
   cd ~/cgh_ws
   vcs import src < romih-production-cgh/mc.repos
   ```

   **Simulation (Humble)**
   ```bash
   cd ~/cgh_ws/src
   git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git -b cgh/deploy
   cd ~/cgh_ws
   vcs import src < romih-production-cgh/sim_humble.repos
   ```

   **Simulation (Jazzy)**

   If you are running Ubuntu 24.04 Noble + ROS 2 Jazzy built RMF from source (all `main` branches), you may run the simulation with a different set of RMF repos:
   ```bash
   cd ~/cgh_ws/src
   git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git -b cgh/deploy
   cd ~/cgh_ws
   vcs import src < romih-production-cgh/sim.repos
   ```

3. Build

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

   If you are running ROS 2 Jazzy for simulation, replace `humble` with `jazzy`.

### Setup RMF Web

You should already have the `rmf-web` codebase imported to your workspace via `vcs import`. Navigate to the `rmf-web` directory and follow the [instructions](https://github.com/open-rmf/rmf-web) on the repository's README for setup. Note that you will be checked out to different branches depending on which deployment or simulation you are running.

To launch the dashboard,
```bash
cd ~/cgh_ws/src/rmf-web/packages/dashboard

pnpm run start:react
```

To launch the API server,
```bash
source ~/cgh_ws/install/setup.bash
cd ~/cgh_ws/src/rmf-web/packages/api-server

pnpm run start
```

## Run deployment locally

We are currently running each fleet individually, even though the MC deployment consists of three fleets in total. This is because when running locally, we typically only connect to one robot for testing purposes.

### RMF + fleet adapter

The launch files include the fleet adapter, mock door and lift adapters that accepts any door/lift requests sent to them, and other RMF components required for the deployment to work. If you would like to use RMF Web along with the deployment, follow the steps in the previous section to set it up.

Before launching any of these files, make sure that you have configured your connection to the robot properly in the respective MIR config files and re-built the `cgh` package.

Config files for
- OT: `cgh/config/cgh/ot_mir_config.yaml`
- MC Linen: `cgh/config/cgh/mc_mir_linen_config.yaml`
- MC CSSD Clean: `cgh/config/cgh/mc_mir_clean_config.yaml`
- MC CSSD Dirty: `cgh/config/cgh/mc_mir_dirty_config.yaml`

Source the workspace:
```bash
source ~/cgh_ws/install/setup.bash
```

To run the OT fleet:
```
ros2 launch cgh cgh_deploy.launch.xml
```

To run the MC Linen fleet:
```
ros2 launch cgh cgh_mc_linen_deploy.launch.xml
```

To run the MC CSSD Clean fleet:
```
ros2 launch cgh cgh_mc_clean_deploy.launch.xml
```

To run any fleet with RMF Web, ensure that you have the server URI appended. For example,
```
ros2 launch cgh cgh_deploy.launch.xml server_uri:="ws://localhost:8000/_internal
```

### Mock lift PLC

Since we do not have lift state updates from the actual lift when running things locally, we will need a mock lift PLC to provide us such lift states. Meanwhile, we will have to manually call for the lift.

Run the following script with the appropriate lift config file:
```bash
cd ~/cgh_ws/src/romih-production-cgh/

python cgh_adapters/cgh_lift_adapter/cgh_lift_adapter/mock_lift_plc.py -c path/to/lift/adapter/config -r 1
```

### Submit tasks

**From CLI**

Here are some examples of CLI commands for the various custom tasks for the fleets:

- OT and MC Linen task: rmf_cart_delivery from point A to point B
  ```
  ros2 run cgh_fleet_adapter_mir_tasks dispatch_delivery -g MC_Linen_6_Pickup -p MC_Linen_6 -d MC_Linen_10
  ```
  - `-g`: Pickup waypoint. Different from Pickup lot as the robot will have to dock under the cart from a separate waypoint.
  - `-p`: Pickup lot
  - `-d`: Dropoff lot
- MC CSSD task: rmf_milkrun_delivery with multiple stops for pickup or dropoff
  ```
  ros2 run cgh_fleet_adapter_mir_tasks dispatch_milkrun_delivery -g MC_Linen_5 MC_Linen_6 MC_Linen_7 -t 1800 -e MC_Linen_10
  ```
  - `-g`: Waypoints for the robot to go to and wait. Multiple waypoints are allowed.
  - `-t`: Timeout for the `wait_until` action in seconds, default at 30 minutes or configurable inside MIR config.
  - `-e`: An optional waypoint for end-collection, where the robot goes to after completing all of its milkrun waypoints. If all deliveries have been completed successfully, i.e. the timeout did not have to take effect, the task will be marked completed early and the robot will not need to go to this end-collection point.

  In the actual workflow, the robot will receive a ROS 2 message from RMF Web to move off. For testing purposes, we can publish this message to signal that the waiting action is complete.
  ```
  ros2 topic pub /alert_response rmf_task_msgs/msg/AlertResponse '{id: insert-alert-id-here, response: success}' --once
  ```
  Make sure to populate the alert id. It can be retrieved by echo-ing the `/alert` topic.

<!-- TODO: From RMF Web -->


## Simulation (Jazzy)

To run the simulation (gz harmonic) use the launch file:

```
# source workspace
source ~/cgh_ws/install/setup.bash

# launch simulation
ros2 launch cgh cgh_sim.launch.xml
```

You can use the `deliver_cssd.sh` or `deliver_linen.sh` scripts to submit a sample series of tasks for CSSD or linen fleets.

Note that the real robot is set to not reversible. This however is not strictly true since robots can reverse when undocking from carts. The result is that simulated robots will turn in place after undocking from carts and pull the cart with them.
To solve this, set the robot to `reversible` before simulating. This parameter can be found in the respective MIR configs.


## Hardware

### Doors and beacons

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

### Lifts

For lift hardware integration, the relevant code can be found in the `orio` [repository](https://github.com/osrf/orio/tree/deploy/cgh). Upload the codebase to the lift hardware, then navigate to its `docker/` folder and launch the `docker-compose` file found.

Like before, make sure to update the corresponding lift configs in the appropriate directory.

```bash
cd orio/docker/
docker-compose -f docker-compose.yml up
```

### Test hardware locally

These tests can be conducted with the appropriate hardware installed and the sample configs provided in `configs/building/`. You will also need to install Mosquitto for some of these tests:
```bash
sudo apt install mosquitto mosquitto-clients
```

**Note** This requires an active MQTT broker with configured authentication to work, as the fleet adapter helps to send signals to the beacon hardware via MQTT. You may wish to use the `docker-compose-mqtt.yml` in `cgh_adapters/docker/`.

**Beacons**

- Test with ROS 2 (to beacon adapter)

  We can publish a sample fleet state reporting a robot via ROS 2, and check whether the relevant beacon is correctly toggled on and off when the robot is detected to be nearby. Beacon locations and alert radius are configurable inside the beacon adapter config file found in the `cgh/config/building/` folder.

  Launch the beacon adapter node
  ```bash
  ros2 run cgh_beacon_adapter cgh_beacon_adapter -c /path/to/beacon/adapter/config
  ```

  With the beacon hardware container running,
  ```bash
  ros2 topic pub /fleet_states rmf_fleet_msgs/msg/FleetState '{name: mir, robots: [{name: mir_robot_1, location: {x: 51.0, y: -61.0, level_name: CSSD_MC-B1}}]}' --once
  ```

  To monitor the beacon status published by the beacon adapter over ROS 2,
  ```
  ros2 topic echo /beacon_state
  ```

- Test with MQTT (directly to hardware)

  With the beacon hardware container running, publish the following MQTT message:
  ```bash
  mosquitto_pub -h localhost -t cgh/cgh-mb-romi-be001/toggle_beacon_topic -m '{"id": "cgh-mb-romi-be001", "toggle": true}' -u orio -P oriopw
  ```

  To monitor the beacon status via MQTT,
  ```
  mosquitto_sub -h localhost -t cgh/cgh-mb-romi-be001/beacon_status_topic -u orio -P oriopw
  ```

  Make sure to replace the hostname `-h`, beacon name and beacon `id` as necessary.

**Doors**

- Test with ROS 2 (to door adapter)

  Launch the door adapter node
  ```bash
  ros2 run cgh_door_adapter cgh_door_adapter -c /path/to/door/adapter/config
  ```

  With the door hardware container running,
  ```bash
  ros2 topic pub /adapter_door_requests rmf_door_msgs/msg/DoorRequest '{requester_id: abc123, door_name: cssd_door, requested_mode: {value: 2}}' --once
  ```

  To monitor the door status published by the door adapter over ROS 2,
  ```
  ros2 topic echo /door_states
  ```

- Test with MQTT (directly to hardware)

  With the door hardware container running, publish the following MQTT message:
  ```bash
  mosquitto_pub -h localhost -t cgh/cgh-mb-romi-dr001/door_request_topic -m '{"id": "cgh-mb-romi-dr001", "request": "open"}' -u orio -P oriopw
  ```
  **Note:** Accepted fields for `request` include: `open`, `close`, or `read`

  To monitor the door status via MQTT,
  ```
  mosquitto_sub -h localhost -t cgh/cgh-mb-romi-dr001/door_response_topic -u orio -P oriopw
  ```

  Make sure to replace the hostname `-h`, `door_name` and door `id` as necessary.

**Lifts**

- Test with ROS 2 (to lift adapter)

  Launch the lift adapter node
  ```bash
  ros2 run cgh_lift_adapter cgh_lift_adapter -c /path/to/lift/adapter/config -n some_lift_name
  ```
  Note that the lift name has to match whatever is inside the config file.

  The integration between Orio and the lift adapter can be tested by publishing ROS 2 messages in a specific sequence listed below.

  With a lift simulator running,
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
  Make sure to replace the `lift_name` and `destination_floor` as necessary.
