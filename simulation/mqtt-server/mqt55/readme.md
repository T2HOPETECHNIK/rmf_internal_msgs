# To start MQTT server 
```docker pull eclipse-mosquitto```
```docker-compose -f mqtt-docker-compose.yaml up -d```

# Subscribing topics 
mosquitto_sub -h localhost -t cgh/cgh-mc-l4romi-be058/beacon_status_topic -u orio -P oriopw -F "%I %t %p"

# Publishing topics
mosquitto_pub -h localhost -t cgh/cgh-mc-l4romi-be058/beacon_status_topic -m '{"id": "cgh-mc-l4romi-be058", "toggle": true}' -u orio -P oriopw

# Publushing open/closing doors

```# Publish door togger 
mosquitto_pub -h cghromivsapp01 -t cgh/cgh-mc-l4romi-be058/toggle_beacon_topic -m '{"id": "cgh-mc-l4romi-be058", "toggle": true}' -u orio -P oriopw```
