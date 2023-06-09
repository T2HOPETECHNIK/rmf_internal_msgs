# CGH Beacon

## Docker

Run the GPIO beacon MQTT client inside a Docker container:

1. Build the Docker image
   ```bash
   cd cgh_beacon/
   docker build -t cgh-beacon:latest -f docker/Dockerfile .
   ```
2. Start the container via docker compose
   ```bash
   cd docker/
   docker-compose -f docker-compose.yml up
   ```

## To test

Publish MQTT messages with parameters from your beacon_config.yaml
```bash
mosquitto_pub -h [host_url_here] -t cgh/[beacon_id_here]/toggle_beacon_topic -m '{"id": "[beacon_id_here]", "toggle": true}' -u [mqtt_user_here] -P [mqtt_pw_here]
```