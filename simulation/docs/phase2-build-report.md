# CGH Simulation — Phase 2 Build Report
Date: 2026-04-14
Machine: snw-ttsh@snw-ttsh

## Pre-build Investigation

### Which .repos file was used
Almost certainly **cgh.repos**. Evidence:
- `src/rmf/rmf_internal_msgs` is on branch `cgh-main` (T2HT custom branch, matches cgh.repos).
- `src/rmf/rmf_ros2` is T2HT fork (`git@github-hope:T2HOPETECHNIK/rmf_ros2.git`), head commit `2787f14` ("Fix orientation 0.0, retrieve orientaion from start in RobotContext").
- `src/rmf/rmf_simulation` EXISTS (only present in cgh.repos / sim.repos).
- `src/rmf/rmf-demos` and `rmf-traffic-editor` exist (full set — points to cgh.repos rather than narrower ot/mc).
- `src/thirdparty/` contains `nlohmann_json_schema_validator_vendor` and `pybind11_json_vendor`.
- No `src/demonstrations/` directory.

### System Dependencies
- numpy: 1.26.4 (OK, <2.0 as required)
- setuptools: was 79.0.0 → pinned to 58.2.0 before build (per TTSH precedent)
- nudged: OK
- paho.mqtt: OK
- requests: OK
- icecream: OK
- No system `librmf*` debs — everything builds from source.

### Package Count
`colcon list` reports **73 packages** total. With 3 skipped (Gazebo-sim plugins), 70 packages were attempted.

## Build Attempts

### Attempt 1
- Command:
  ```bash
  colcon build --symlink-install \
    --allow-overriding rmf_building_map_msgs rmf_door_msgs rmf_lift_msgs \
    --packages-skip rmf_building_sim_gz_plugins rmf_robot_sim_gz_plugins rmf_demos_gz
  ```
- Result: **SUCCESS**
- Packages built: 70 finished this run
- Packages failed: 0
- Error summary: none. 17 packages had stderr warnings (pybind11 deprecation notices, LTO/serial compilation notes) — non-fatal.
- Duration: 7 min 19 s

## Final State
- Total packages in `build/`: 72
- CGH packages built (all 12): cgh, cgh_assets, cgh_beacon_adapter, cgh_door_adapter, cgh_fleet_adapter_mir, cgh_fleet_adapter_mir_actions, cgh_fleet_adapter_mir_tasks, cgh_lift_adapter, cgh_maps, cgh_mc_fleet_adapter_mir, cgh_rtls_adapter, cgh_simulated_door
- Packages skipped (3): rmf_building_sim_gz_plugins, rmf_robot_sim_gz_plugins, rmf_demos_gz — Gazebo Garden/Harmonic plugins not required for non-Gazebo sim.
- Packages failed: none
- `source install/setup.bash`: OK.

## Issues Found
1. **setuptools 79 present initially** — repaired before build by `pip install --user setuptools==58.2.0`. Known TTSH issue.
2. **pybind11 deprecation warnings** in `rmf_fleet_adapter_python` (decommission/recommission, accept_delivery_requests, fleet_state_publish_period). Non-fatal — upstream API migration. No action required for sim.
3. **Stderr-only warnings** in 17 packages — documented above, all benign.

## Recommended Skip List
```bash
--packages-skip rmf_building_sim_gz_plugins rmf_robot_sim_gz_plugins rmf_demos_gz
```

## Next Steps (Phase 3)
- Source install overlay and validate key nodes are discoverable (`ros2 pkg executables cgh_fleet_adapter_mir`, etc.).
- Begin simulation harness under `simulation/`: mock MiR HTTPS endpoints, mock Orio PLC MQTT bridge, mock door/beacon MQTT, launch script (`start_cgh_sim.sh`) wiring fleet adapters + lift/door/beacon adapters + rmf_demos infrastructure.
- Verify mosquitto (native) is running and confirm `orio/oriopw` auth.
- Decide on rmf-web dashboard build (Node 22 vs 18 compatibility still open).

## Build Command (final working version)
```bash
cd ~/CGH_Sim
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --allow-overriding rmf_building_map_msgs rmf_door_msgs rmf_lift_msgs \
  --packages-skip rmf_building_sim_gz_plugins rmf_robot_sim_gz_plugins rmf_demos_gz
```
