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


## Build and Run

Alternatively if you would like to build them from source for testing purposes, install the required dependencies and build your workspace.
```bash
cd ~/cgh_ws

# Install dependencies
rosdep install --from-paths src --ignore-src --rosdistro humble -y

# Build
colcon build --mixin release lld
```

Note: The hardware components should only be run as Docker containers on the hardware/simulators themselves.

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