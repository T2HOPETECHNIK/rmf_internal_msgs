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