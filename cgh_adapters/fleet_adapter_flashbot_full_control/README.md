# fleet_adapter_template

The objective of this package is to serve as a reference or template for writing a python based `full_control` RMF fleet adapter.

> Note: The implementation in this package is not the only way to write a `full_control` fleet adapter. It is only one such example that may be helpful for users to quickly integrate their fleets with RMF.

## Run the fleet adapter:

Run the command below while passing the paths to the configuration file and navigation graph that this fleet operates on.


```bash
 ros2 run fleet_adapter_flashbot_full_control fleet_adapter -c src/hope_rmf/hope_adapters/fleet_adapter_flashbot_full_control/config.yaml  -n src/hope_rmf/hope_adapters/fleet_adapter_flashbot_full_control/3.yaml  -e src/hope_rmf/hope_adapters/fleet_adapter_flashbot_full_control/.env --server_uri ws://192.168.2.8:8000/_internal
```
