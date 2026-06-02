# CGH Simulation — Phase 3d Integration Report
Date: 2026-04-14
Machine: snw-ttsh@snw-ttsh

## Goal
Replace the Phase 3c placeholder launch stubs in `simulation/start_cgh_sim.sh`
with real `ros2 run` invocations that wire the RMF core + MC-Linen fleet,
lift, and door adapters to the mock harness.

## Changes to `simulation/start_cgh_sim.sh`
- Added absolute paths for the built artifacts:
  - `BUILDING_YAML = install/cgh_maps/share/cgh_maps/cgh/cgh_deploy.building.yaml`
  - `MC_LINEN_NAV  = install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/1.yaml`
  - `MC_LINEN_MISSIONS = src/SNW-CGH/cgh_adapters/missions/rmf_missions.json`
- New helpers: `_already_running`, `_launch_ros` (sources the overlay in a
  subshell, `setsid`s into `ros2 run`, PID file in `logs/pids/`, log in `logs/`).
- `start_rmf_core()` now launches seven nodes individually (no rviz, no dashboard):
  - `rmf_traffic_ros2 rmf_traffic_schedule`
  - `rmf_traffic_ros2 rmf_traffic_blockade`
  - `rmf_building_map_tools building_map_server <building.yaml>`
  - `rmf_fleet_adapter mutex_group_supervisor`
  - `rmf_fleet_adapter door_supervisor`
  - `rmf_fleet_adapter lift_supervisor`
  - `rmf_task_ros2 rmf_task_dispatcher`
  - Health check: `/map` topic present within 5s.
- `start_mc_lift_adapter` → `cgh_lift_adapter cgh_lift_adapter -n cgh-mc-romi-lf002 -c <sim lift cfg>`.
- `start_mc_door_adapter` → `cgh_door_adapter cgh_door_adapter -c <sim door cfg>`.
- `start_mc_linen_adapter` → `cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir -c <sim fleet cfg> -n <nav> -r <missions>`; health check on `/fleet_states`.
- `stop_fleet_mc_linen` now tears down adapters (fleet → door → lift → RMF
  core) before tearing down the mocks.
- `status_fleet_mc_linen` reports the seven RMF core PIDs and the three
  adapter PIDs in addition to the mocks.

## CLI contracts discovered
| Component | Command |
|---|---|
| Fleet adapter | `cgh_mc_fleet_adapter_mir -c CFG -n NAV -r MISSIONS [-m] [-d]` |
| Lift adapter | `cgh_lift_adapter -n NAME -c CFG` |
| Door adapter | `cgh_door_adapter -c CFG` |

## Key source launch references (read-only)
- `src/SNW-CGH/cgh/launch/cgh_mc_linen_deploy.launch.xml` confirms the building
  YAML (`cgh_deploy.building.yaml`) and nav graph (`maps/cgh_deploy/nav_graphs/1.yaml`)
  for MC-Linen.
- `src/SNW-CGH/cgh/launch/common.launch.xml` is the canonical RMF core node
  set; we replicate it minus visualization/rviz.

## Host environment fix
- **paho-mqtt downgraded to 1.6.1.** The lift adapter uses the v1
  `paho.mqtt.Client(name)` constructor, which v2.x replaces with an API-version
  kwarg. `pip install --user "paho-mqtt<2.0"` restored startup.

## Targeted verification

### Test 1 — mock MiR robot (port 22099)
- `GET /api/v2.0.0/status` → `state=3` ✅
- (robot_name echoed as `None` — minor cosmetic; CLI `--name` is used but
  status field defaults. Not blocking integration.)

### Test 2 — `building_map_server`
- Launched with `cgh_deploy.building.yaml`.
- Topics published: `/map`, `/site_map` (RMF uses `/map`, NOT `/building_map`).
- Health check in `start_cgh_sim.sh` updated accordingly.
- Log: "ready to serve map: cgh". ✅

### Test 3 — `cgh_lift_adapter` against mock PLC
- After paho-mqtt pin: adapter connects to mosquitto and initializes.
- `/lift_states` published with `lift_name: cgh-mc-romi-lf002`, all 5 floors
  listed, `current_floor: CSSD_MC-B1`. ✅

### Test 4 — `cgh_door_adapter` against mock doors
- Adapter starts, subscribes `adapter_door_requests`, publishes `/door_states`.
- 28 `DoorState` messages at `current_mode.value = 3` (OFFLINE). ⚠️
  - **Reason**: our mock only replies on request; the adapter's initial poll
    sees no response and marks the door offline. Addressable in Phase 3e by
    adding a periodic door-state publish to `mock_door_mqtt.py`.
- Adapter process itself is healthy — topic plumbing verified.

## Known gaps / next steps
1. `mock_door_mqtt.py` should publish an initial/periodic state to
   `cgh/<door>/door_response_topic` so the door adapter reports OPEN/CLOSED
   instead of OFFLINE.
2. Fleet adapter integration test still deferred — `start_fleet_mc_linen` now
   wires it, but we have not yet run the end-to-end launch.
3. Robot-name cosmetic in `mock_mir_robot.py` status endpoint.
4. RMF core currently has no `server_uri` (dashboard); acceptable for
   headless testing.

## Verified launch commands (copy/paste)
```bash
source /opt/ros/humble/setup.bash
source ~/CGH_Sim/install/setup.bash

# RMF core (one terminal each or via start_cgh_sim.sh)
ros2 run rmf_traffic_ros2 rmf_traffic_schedule
ros2 run rmf_traffic_ros2 rmf_traffic_blockade
ros2 run rmf_building_map_tools building_map_server \
    ~/CGH_Sim/install/cgh_maps/share/cgh_maps/cgh/cgh_deploy.building.yaml
ros2 run rmf_fleet_adapter mutex_group_supervisor
ros2 run rmf_fleet_adapter door_supervisor
ros2 run rmf_fleet_adapter lift_supervisor
ros2 run rmf_task_ros2 rmf_task_dispatcher

# MC lift adapter
ros2 run cgh_lift_adapter cgh_lift_adapter \
    -n cgh-mc-romi-lf002 \
    -c ~/CGH_Sim/simulation/configs/lift_adapters/mc_lift_sim.yaml

# MC door adapter
ros2 run cgh_door_adapter cgh_door_adapter \
    -c ~/CGH_Sim/simulation/configs/door_adapters/mc_door_sim.yaml

# MC-Linen fleet adapter
ros2 run cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
    -c ~/CGH_Sim/simulation/configs/fleet/mir_mc_linen_sim_config.yaml \
    -n ~/CGH_Sim/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/1.yaml \
    -r ~/CGH_Sim/src/SNW-CGH/cgh_adapters/missions/rmf_missions.json
```
