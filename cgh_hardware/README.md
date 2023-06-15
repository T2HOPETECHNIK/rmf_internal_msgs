# CGH Hardware


## Docker

Follow these steps to build the Docker image and run the container for each hardware component:

### Beacon (GPIO-MQTT):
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

### Door (GPIO-MQTT):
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

### Lift (PLC-MQTT-REST)
This step requires the `orio` repo for the source code. You should already have it in your workspace from the [Set up](../README.md) step.
1. Navigate to the `orio/` directory and build the following images:
    - PLC:
      ```bash
      docker build -t orio-http-plc:latest -f docker/http_plc.Dockerfile .
      ```
    - ORIO-MQTT bridge and lift state machine:
      ```bash
      docker build -t orio-state-machine:latest -f docker/orio_state_machine.Dockerfile .
      ```
    - Translator:
      ```bash
      docker build -t orio-translator:latest -f docker/translator.Dockerfile .
      ```
2. **Optional:** If you would like to run **only** the lift components, you may use the `docker-compose.yml` from the `orio/` directory:
      ```bash
      cd ~/cgh_ws/src/orio/docker/
      docker-compose -f docker-compose.yml up
      ```


## Test

### Beacon

**Test with MQTT**

Publish MQTT messages with parameters from your beacon_config.yaml. For example, with the sample config provided, run
```bash
mosquitto_pub -h localhost -t cgh/beacon_1/toggle_beacon_topic -m '{"id": "beacon_1", "toggle": true}' -u orio -P oriopw
```

### Door

**Test with MQTT publisher**

Publish MQTT messages with parameters from your door_config.yaml. For example, with the sample config provided, run
```bash
mosquitto_pub -h localhost -t cgh/coe_door/door_request_topic -m '{"id": "coe_door", "request": "open"}' -u orio -P oriopw
```

Note: Accepted fields for `request` include: `open`, `close`, or `read`

**Test with RMF Demos**

Door MQTT server can also be tested with `rmf_demos` Office world to observe how it works with RMF and the CGH door adapter.
```bash
# make sure to have RMF and RMF Demos built and sourced
ros2 launch rmf_demos_gz office.launch.xml
```

You will need the `cgh_door_adapter` for this to take effect. You can either run it with Docker or build it from source.

Run any patrol task that requires tinyRobot to navigate into the COE. The commands sent to `coe_door` will translate to the signals received by the door MQTT server via the door adapter.
```bash
ros2 run rmf_demos_tasks dispatch_patrol -p tinyRobot1_charger coe -n 1 --use_sim_time
```