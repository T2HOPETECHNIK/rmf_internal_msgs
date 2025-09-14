# CGH Simulated Door Package

A comprehensive simulated door system for the CGH RMF (Robotic Medical Fleet) system. This package provides realistic door simulation with support for various door types, state management, and ROS2 integration.

## 🚪 Features

- **Multiple Door Types**: Support for sliding, swing, and telescoping doors
- **Realistic Simulation**: Physics-based door movement with configurable timing
- **ROS2 Integration**: Full ROS2 node with publishers and subscribers
- **State Management**: Comprehensive door state tracking and transitions
- **Door Coordination**: Group doors for coordinated operations
- **Auto-close Functionality**: Configurable automatic door closing
- **Emergency Stop**: Emergency stop capability for all doors
- **Obstruction Detection**: Simulated obstruction detection
- **Interactive Control**: Command-line interface for door control
- **Real-time Monitoring**: Live door state monitoring and statistics

## 🏗️ Architecture

The package consists of several key components:

- **`SimulatedDoor`**: Core door model with physics simulation
- **`DoorController`**: Centralized door management and coordination
- **`DoorSimulator`**: ROS2 node for system integration
- **Scripts**: Interactive tools for control and monitoring

## 📦 Package Structure

```
cgh_simulated_door/
├── cgh_simulated_door/          # Python package
│   ├── __init__.py
│   ├── door_model.py            # Door models and physics
│   ├── door_controller.py       # Door management system
│   └── door_simulator.py        # ROS2 integration
├── scripts/                      # Executable scripts
│   ├── simulated_door_node.py   # Main simulation node
│   ├── door_controller.py       # Interactive controller
│   └── door_monitor.py          # Real-time monitor
├── launch/                       # Launch files
│   └── simulated_door.launch.py
├── config/                       # Configuration files
│   └── simulated_door_config.yaml
├── docs/                         # Documentation
├── tests/                        # Test files
├── CMakeLists.txt               # Build configuration
└── package.xml                  # Package metadata
```

## 🚀 Quick Start

### 1. Build the Package

```bash
# Navigate to your workspace
cd /root/cgh_ws

# Build the package
colcon build --packages-select cgh_simulated_door

# Source the workspace
source install/setup.bash
```

### 2. Run the Simulator

#### Basic Run (Default Configuration)
```bash
ros2 run cgh_simulated_door simulated_door_node.py
```

#### With Custom Configuration
```bash
ros2 run cgh_simulated_door simulated_door_node.py \
  --config /path/to/config.yaml \
  --simulation-rate 20.0 \
  --publish-rate 2.0
```

#### Test Mode
```bash
ros2 run cgh_simulated_door simulated_door_node.py --test-mode
```

### 3. Use the Launch File

```bash
# Launch with default settings
ros2 launch cgh_simulated_door simulated_door.launch.py

# Launch with monitoring enabled
ros2 launch cgh_simulated_door simulated_door.launch.py \
  enable_monitor:=true \
  enable_controller:=true

# Launch with custom configuration
ros2 launch cgh_simulated_door simulated_door.launch.py \
  config_file:=/path/to/config.yaml \
  simulation_rate:=15.0
```

## 🎮 Interactive Control

### Door Controller Script

```bash
# Start interactive controller
ros2 run cgh_simulated_door door_controller.py
```

Available commands:
- `help` - Show available commands
- `list` - List all doors
- `open <door_name>` - Open a door
- `close <door_name>` - Close a door
- `status [door_name]` - Show door status
- `info [door_name]` - Show detailed information
- `monitor` - Monitor state changes
- `quit` or `exit` - Exit controller

### Door Monitor Script

```bash
# Simple monitoring
ros2 run cgh_simulated_door door_monitor.py

# Detailed monitoring
ros2 run cgh_simulated_door door_monitor.py --mode detailed

# Table format with custom interval
ros2 run cgh_simulated_door door_monitor.py --mode table --interval 0.5
```

## ⚙️ Configuration

### Configuration File Format

The system uses YAML configuration files. See `config/simulated_door_config.yaml` for a complete example.

Key configuration sections:

```yaml
# Simulation parameters
simulation_rate: 10.0          # Hz
publish_rate: 1.0              # Hz

# Door definitions
doors:
  door_name:
    type: SINGLE_SLIDING       # Door type
    geometry:
      v1_x: 10.0              # Vertex 1 X
      v1_y: 5.0               # Vertex 1 Y
      v2_x: 12.0              # Vertex 2 X
      v2_y: 5.0               # Vertex 2 Y
      height: 2.2              # Door height
      thickness: 0.03          # Door thickness
    motion_direction: 1        # Motion direction
    motion_range: 0.0          # Motion range (for swing doors)
    open_duration: 3.0         # Opening time
    close_duration: 3.0        # Closing time
    auto_close_enabled: true   # Enable auto-close
    auto_close_delay: 10.0     # Auto-close delay

# Door groups for coordination
door_groups:
  main_entrance:
    - door1
    - door2
```

### Environment Variables

- `ROS_DOMAIN_ID` - ROS2 domain ID
- `RMW_IMPLEMENTATION` - ROS2 middleware implementation

## 🔧 API Reference

### ROS2 Topics

#### Published Topics
- `/door_states` (`rmf_door_msgs/msg/DoorState`) - Door state updates
- `/door_info` (`std_msgs/msg/String`) - General door information

#### Subscribed Topics
- `/door_requests` (`rmf_door_msgs/msg/DoorRequest`) - Door control requests

### Door Types

| Type | Value | Description |
|------|-------|-------------|
| `SINGLE_SLIDING` | 1 | Single sliding door |
| `DOUBLE_SLIDING` | 2 | Double sliding door |
| `SINGLE_TELESCOPE` | 3 | Single telescoping door |
| `DOUBLE_TELESCOPE` | 4 | Double telescoping door |
| `SINGLE_SWING` | 5 | Single swing door |
| `DOUBLE_SWING` | 6 | Double swing door |

### Door States

| State | Value | Description |
|-------|-------|-------------|
| `CLOSED` | 0 | Door is closed |
| `MOVING` | 1 | Door is in motion |
| `OPEN` | 2 | Door is open |
| `OFFLINE` | 3 | Door is offline |
| `UNKNOWN` | 4 | Door state unknown |

## 🧪 Testing

### Run Tests

```bash
# Run all tests
colcon test --packages-select cgh_simulated_door

# Run specific test
colcon test --packages-select cgh_simulated_door --test-files test_door_model.py
```

### Test Mode

Enable test mode to create sample doors for testing:

```bash
ros2 run cgh_simulated_door simulated_door_node.py --test-mode
```

## 📊 Monitoring and Debugging

### ROS2 Commands

```bash
# List topics
ros2 topic list

# Monitor door states
ros2 topic echo /door_states

# Monitor door requests
ros2 topic echo /door_requests

# Check node status
ros2 node list
ros2 node info /cgh_simulated_door
```

### Logging

The system provides comprehensive logging. Adjust log levels:

```bash
# Set log level
ros2 run cgh_simulated_door simulated_door_node.py --ros-args --log-level DEBUG
```

## 🔒 Security and Safety

- **Emergency Stop**: All doors can be stopped immediately
- **Obstruction Detection**: Simulated safety features
- **Command Validation**: All commands are validated before execution
- **State Consistency**: Door states are always consistent

## 🤝 Integration with RMF

This package integrates seamlessly with the RMF (Robotic Medical Fleet) system:

- **Standard Messages**: Uses RMF door message types
- **Topic Compatibility**: Follows RMF topic naming conventions
- **State Management**: Compatible with RMF door state management
- **Configuration**: Supports RMF building map integration

## 📝 Examples

### Python API Usage

```python
from cgh_simulated_door.door_model import SimulatedDoor, DoorType, DoorGeometry
from cgh_simulated_door.door_controller import DoorController

# Create a door
geometry = DoorGeometry(v1_x=0, v1_y=0, v2_x=2, v2_y=0)
door = SimulatedDoor("test_door", DoorType.SINGLE_SLIDING, geometry)

# Create controller
controller = DoorController()
controller.add_door(door)

# Start simulation
controller.start()

# Control door
door.request_open()
```

### ROS2 Integration

```python
import rclpy
from rmf_door_msgs.msg import DoorRequest, DoorMode

# Create door request
request = DoorRequest()
request.door_name = "sim_door_001"
request.requested_mode.value = DoorMode.MODE_OPEN
request.requester_id = "test_robot"

# Publish request
publisher.publish(request)
```

## 🐛 Troubleshooting

### Common Issues

1. **Doors not responding**
   - Check if the simulator is running
   - Verify topic names and connections
   - Check configuration file syntax

2. **Build errors**
   - Ensure all dependencies are installed
   - Check Python version compatibility
   - Verify ROS2 installation

3. **Runtime errors**
   - Check log output for error messages
   - Verify configuration file paths
   - Ensure ROS2 environment is sourced

### Debug Mode

Enable debug logging for detailed information:

```bash
ros2 run cgh_simulated_door simulated_door_node.py --ros-args --log-level DEBUG
```

## 📚 Additional Resources

- [RMF Documentation](https://osrf.github.io/ros2multirobotbook/)
- [ROS2 Tutorials](https://docs.ros.org/en/humble/Tutorials.html)
- [CGH System Documentation](https://github.com/CGH-Singapore)

## 🤝 Contributing

To contribute to this package:

1. Follow the existing code style
2. Add tests for new features
3. Update documentation
4. Submit pull requests

## 📄 License

This package is licensed under the Apache License 2.0.

## 👥 Authors

- CGH Development Team
- Contact: admin@cgh.com.sg

## 📞 Support

For support and questions:

- Create an issue on the repository
- Contact the development team
- Check the documentation and examples

---

**Note**: This package is designed for simulation and testing purposes. For production use, ensure proper integration with your specific hardware and safety requirements.
