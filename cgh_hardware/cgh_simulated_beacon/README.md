# CGH Simulated Beacon - User Guide

This guide explains how to run and use the MQTT beacon simulator for the CGH RMF system.

## 🚀 Quick Start

### Prerequisites
- Python 3.8+
- MQTT broker (optional for testing)

### Dependencies
```bash
pip3 install paho-mqtt pyyaml
```

## 📋 Running the Beacon Simulator

### Method 1: Direct Python Execution
```bash
cd /home/ubuntu/cgh_ws/src/SNW-CGH/cgh_hardware/cgh_simulated_beacon
python3 -m cgh_simulated_beacon.mqtt_beacon_simulator -c config/mqtt_beacon_simulator_config.yaml
```

### Method 2: Using Python Script
```bash
cd /home/ubuntu/cgh_ws/src/SNW-CGH/cgh_hardware/cgh_simulated_beacon
python3 cgh_simulated_beacon/mqtt_beacon_simulator.py -c config/mqtt_beacon_simulator_config.yaml
```

## 🔧 Configuration

The simulator uses a YAML configuration file. Edit `config/mqtt_beacon_simulator_config.yaml`:

```yaml
beacon:
  name: "sim_beacon_001"
  level: 1
  dry_run: true  # Always true for simulation
  debug: true    # Enable debug logging
  
  # MQTT Configuration
  mqtt:
    server_url: "localhost"        # MQTT broker URL
    user: "beacon_user"            # MQTT username
    password: "beacon_password"    # MQTT password
    beacon_request_topic: "beacon/requests"   # Topic to subscribe to
    beacon_response_topic: "beacon/responses" # Topic to publish to
  
  # Beacon Configuration
  beacons:
    sim_beacon_001:
      type: "VISUAL"
      geometry:
        x: 10.0
        y: 5.0
        z: 2.5
        radius: 0.1
      level: 1
      blink_rate: 1.0
      pulse_rate: 2.0
      brightness: 1.0
      category: "visual"
```

## 🎯 Beacon Types

- **VISUAL**: Standard light beacon
- **VISUAL_AUDIO**: Light + sound beacon
- **EMERGENCY**: High-priority emergency beacon
- **NAVIGATION**: Guidance beacon for robots

## 🔦 Beacon States

- **OFF**: Beacon is off
- **ON**: Beacon is on (steady light)
- **BLINKING**: Beacon blinks on/off
- **PULSING**: Beacon pulses (smooth brightness changes)
- **OFFLINE**: Beacon is not responding

## 📡 MQTT Interface

### Commands (Subscribe to `beacon/requests`)
```json
// Toggle beacon (hardware compatible)
{
  "toggle": true,           // true = ON, false = OFF
  "beacon_name": "sim_beacon_001"
}

// Advanced commands
{
  "command": "activate",    // activate, deactivate, toggle, blink, pulse
  "beacon_name": "sim_beacon_001"
}
```

### Responses (Published to `beacon/responses`)
```json
{
  "id": "sim_beacon_001",
  "data": {
    "online": true,
    "category": "visual",
    "activated": true,
    "level": 1,
    "state": "ON",
    "brightness": 1.0,
    "type": "VISUAL",
    "position": [10.0, 5.0, 2.5],
    "last_activation": 1234567890.123
  }
}
```

## 🧪 Testing Without MQTT Broker

If you don't have an MQTT broker running, the simulator will show:
```
Error connecting to MQTT broker: [Errno 111] Connection refused
Failed to connect to MQTT broker
```

This is normal! The beacon simulation is working correctly - it just can't connect to MQTT.

## 🔧 Setting Up MQTT Broker (Optional)

### Install Mosquitto MQTT Broker
```bash
sudo apt update
sudo apt install mosquitto mosquitto-clients
```

### Start MQTT Broker
```bash
mosquitto -p 1883
```

### Test MQTT Connection
```bash
# In one terminal - start the beacon simulator
python3 -m cgh_simulated_beacon.mqtt_beacon_simulator -c config/mqtt_beacon_simulator_config.yaml

# In another terminal - send test commands
mosquitto_pub -h localhost -t "beacon/requests" -m '{"toggle": true, "beacon_name": "sim_beacon_001"}'
mosquitto_pub -h localhost -t "beacon/requests" -m '{"toggle": false, "beacon_name": "sim_beacon_001"}'
```

## 🎮 Interactive Testing

### Subscribe to Beacon Responses
```bash
mosquitto_sub -h localhost -t "beacon/responses"
```

### Send Commands
```bash
# Turn beacon ON
mosquitto_pub -h localhost -t "beacon/requests" -m '{"toggle": true, "beacon_name": "sim_beacon_001"}'

# Turn beacon OFF
mosquitto_pub -h localhost -t "beacon/requests" -m '{"toggle": false, "beacon_name": "sim_beacon_001"}'

# Set beacon to blinking
mosquitto_pub -h localhost -t "beacon/requests" -m '{"command": "blink", "beacon_name": "sim_beacon_001"}'

# Set beacon to pulsing
mosquitto_pub -h localhost -t "beacon/requests" -m '{"command": "pulse", "beacon_name": "sim_beacon_001"}'
```

## 🏗️ Integration with RMF System

The beacon simulator integrates with your CGH RMF system architecture:

```
ORio hardware (Door, Beacon, Lift)
    ↓ MQTT Bridge
RMF (Beacon Adapter) ← MQTT Beacon Simulator
    ↓ REST
MiR Robot
```

### Key Integration Points:
- **Subscribes** to `beacon/requests` topic
- **Publishes** to `beacon/responses` topic
- **Compatible** with hardware `beacon_mqtt_server.py` interface
- **Enhanced** with additional simulation data

## 🐛 Troubleshooting

### Common Issues

1. **MQTT Connection Failed**
   - Check if MQTT broker is running
   - Verify server URL, username, and password
   - Check network connectivity

2. **No Beacon Responses**
   - Verify beacon names in configuration match requests
   - Check MQTT topic names
   - Enable debug mode for detailed logging

3. **Beacons Not Responding**
   - Check beacon configuration parameters
   - Verify MQTT message format
   - Check for connection issues

### Debug Mode
Enable debug mode in configuration:
```yaml
beacon:
  debug: true
```

This provides detailed logging of:
- Beacon state changes
- MQTT message handling
- Command execution
- Status publishing

## 📊 Monitoring

### Check Beacon Status
The simulator publishes status every 5 seconds with:
- Beacon states
- Brightness levels
- Position information
- Online/offline status

### Simulation Status
Use the `get_simulation_status()` method to get:
- Total number of beacons
- Active beacons count
- Beacon names and groups
- Connection status

## 🎯 Use Cases

1. **Development & Testing**: Test beacon logic without hardware
2. **MQTT Integration**: Verify MQTT communication
3. **RMF Integration**: Test RMF beacon adapter
4. **Training**: Train operators on beacon systems
5. **Cost Savings**: Develop without expensive hardware

## 📝 Example Workflow

1. **Start the simulator**:
   ```bash
   python3 -m cgh_simulated_beacon.mqtt_beacon_simulator -c config/mqtt_beacon_simulator_config.yaml
   ```

2. **Send toggle command**:
   ```bash
   mosquitto_pub -h localhost -t "beacon/requests" -m '{"toggle": true, "beacon_name": "sim_beacon_001"}'
   ```

3. **Monitor responses**:
   ```bash
   mosquitto_sub -h localhost -t "beacon/responses"
   ```

4. **Verify beacon state changes** in the simulator output

## 🚀 Ready to Use!

The MQTT beacon simulator is now ready for integration with your CGH RMF system. It provides the same interface as your hardware beacon server while offering enhanced simulation capabilities for development and testing.
