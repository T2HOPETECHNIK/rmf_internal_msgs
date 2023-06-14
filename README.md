# romih-production-cgh
RoMi-H deployment at Changi General Hospital (RoMi-H = Production RMF + Specific customizations for Hospitals)


## Set up

Create a workspace
```bash
mkdir -p ~/cgh_ws/src
```

Clone the codebase
```bash
cd ~/cgh_ws/src
git clone https://github.com/OpenSourceRobotics/romih-production-cgh.git
```

Import additional repos listed in rmf.repos
```bash
vcs import . < romih-production-cgh/cgh.repos
```

Ensure that you have RMF installed and sourced in your workspace.

## Docker

Most of these components (apart from simulation) can be run simultaneously as containers. Follow these steps to build the Docker image:

### Adapters

Navigate to the `cgh_adapters/` directory and build the following images:

- Fleet adapter
  ```bash
  docker build -t cgh-fleet-adapter:latest -f docker/fleet_adapter.Dockerfile .
  ```
- Door adapter
  ```bash
  docker build -t cgh-door-adapter:latest -f docker/door_adapter.Dockerfile .
  ```
- Lift adapter
  ```bash
  docker build -t cgh-lift-adapter:latest -f docker/lift_adapter.Dockerfile .
  ```

### Hardware

Navigate to the `cgh_hardware/` directory.

- Beacon (GPIO-MQTT):

  1. Copy the `cgh_beacon_hardware/` folder to the hardware
  2. Upload your beacon config file and update `docker-compose.yml` with the appropriate file name and location on your hardware.
  3. Build the image
     ```bash
     cd cgh_beacon_hardware/
     docker build -t cgh-beacon:latest -f docker/Dockerfile .
     ```
  4. Run the container
     ```bash
     cd docker/
     docker-compose -f docker-compose.yml up
     ```

- Door (GPIO-MQTT):

  1. Copy the `cgh_door_hardware/` folder to the hardware
  2. Upload your door config file and update `docker-compose.yml` with the appropriate file name and location on your hardware.
  3. Build the image
     ```bash
     cd cgh_door_hardware/
     docker build -t cgh-door:latest -f docker/Dockerfile .
     ```
  4. Run the container
     ```bash
     cd docker/
     docker-compose -f docker-compose.yml up
     ```

- Lift (PLC-MQTT-REST)

  This step requires the `orio` repo for the source code. You should already have it in your workspace from the [Set up](#set-up) step.
  1. Navigate to the `orio/` directory and build the following images:
     - PLC:
       ```bash
       docker build -t orio-http-plc:latest -f docker/http_plc.Dockerfile .
       ```
     - ORIO-MQTT bridge and lift state machine:
       ```bash
       docker build -t orio-state-machine:latest docker/orio_state_machine.Dockerfile .
       ```
     - Translator:
       ```bash
       docker build -t orio-translator:latest docker/translator.Dockerfile .
       ```
  2. **Optional:** If you would like to only run the lift components, you may use the `docker-compose.yml` from the `orio/` directory:
       ```bash
       cd ~/cgh_ws/src/orio/docker/
       docker-compose -f docker-compose.yml up
       ```

### Run all containers

The `docker-compose.yml` provided runs all containers at one go.
```bash
cd ~/cgh_ws/src/romih-production-cgh/docker/
docker-compose -f docker-compose.yml up
```


## Build and Run

Alternatively if you would like to build them from source,

```bash
cd ~/cgh_ws

# Install dependencies
rosdep install --from-paths src --ignore-src --rosdistro humble -y

# Build
colcon build --mixin release lld
```

### Adapters

The various adapters help RMF to communicate with both the robot fleets and hardware. Refer to the instructions below on how you can get each component running:

#### Fleet Adapter

The fleet adapter enables RMF to send navigation, docking and custom action requests to the mobile robot fleets, and also retrieve robot states to keep updated about the robot's whereabouts, battery level, etc. for task optimization.

##### Simulation
To run the fleet adapter in simulation, we have prepared a launch file that launches both the simulation and the fleet adapter with a single command:

TODO: Add instructions for simulation launch here

##### With hardware
To run the fleet adapter with actual MiR Fleet, you can launch it independently:
```bash
ros2 run cgh_fleet_adapter cgh_fleet_adapter -c <path_to_config_file> -n <path_to_nav_graph>
```

**Note:** For both simulation and actual robot, ensure that the `mir_config.yaml` is updated accordingly.

#### Beacon GPIO server

TODO: Fill in instructions here

#### Door GPIO server and Door Adapter

TODO: Fill in instructions here

#### ORIO lift and Lift Adapter

TODO: Fill in instructions here