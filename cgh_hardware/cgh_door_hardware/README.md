# CGH Door

## Docker

Run the GPIO door MQTT client inside a Docker container:

1. Build the Docker image
   ```bash
   cd cgh_door_adapter/
   docker build -t cgh-door:latest -f mqtt_gpio_door/docker/Dockerfile .
   ```
2. Start the container via docker compose
   ```bash
   cd mqtt_gpio_door/docker/
   docker-compose -f docker-compose.yml up
   ```

## To test

Publish MQTT messages with parameters from your door_config.yaml
```bash
mosquitto_pub -h [host_url_here] -t cgh/[door_id_here]/door_request_topic -m '{"id": "[door_id_here]", "request": "open"}' -u [mqtt_user_here] -P [mqtt_pw_here]
```

Accepted fields for `request` include: `open`, `close`, or `read`