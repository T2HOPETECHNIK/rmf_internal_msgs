# Phase 3a — CGH Simulation Capability Investigation

Date: 2026-04-14. READ-ONLY investigation; nothing under `src/` modified.

## 1. Mock Robot Files

### OT adapter: `src/SNW-CGH/cgh_adapters/cgh_fleet_adapter_mir/cgh_fleet_adapter_mir/cgh_mock_robot_mir.py`

- **a) Standalone HTTP server vs class replacement**: Standalone FastAPI + uvicorn
  HTTP server. It runs as its own process; it does NOT replace `RobotAdapterMiR`
  inside the fleet adapter. The fleet adapter talks to it via regular HTTPS calls
  to the MiR REST API URL.
- **b) Activation mechanism**: Run directly (`python3 cgh_mock_robot_mir.py`).
  Binds to `127.0.0.1:22022`. Activated implicitly by pointing a robot's
  `mir_config.base_url` at `http://127.0.0.1:22022/` in fleet config. No launch
  integration, no CLI, no env var.
- **c) Position interpolation / speed**: None. It stores a single static pose
  `(x=35.759, y=19.517, orientation=0)` plus `/current_pos` setter. No
  interpolation, no velocity model.
- **d) Battery drain**: None — `battery_percentage: 95.0` is a fixed constant.
- **e) Mission queuing**: None. `/missions` returns a static list
  (`rmf_move`, `rmf_move_to_position`, `rmf_dock_and_charge`, `rmf_follow_line`,
  `rmf_localize`) with GUIDs. No POST endpoints for queuing, no state_id
  transitions, no distance_to_next_target updates. `state_id` is hard-coded `5`
  ("Executing").

### MC adapter: `cgh_mc_fleet_adapter_mir/cgh_mock_robot_mir.py`

- **Does not exist on this machine.** `ls` of
  `src/SNW-CGH/cgh_adapters/cgh_mc_fleet_adapter_mir/cgh_mc_fleet_adapter_mir/`
  shows only: `__init__.py`, `cgh_mc_fleet_adapter_mir.py`,
  `ib_read_only_fleet_driver.py`, `lane_closure.py`, `mir_api.py`,
  `read_only_fleet_driver.py`, `read_only_publisher.py`, `robot_adapter_mir.py`.

The CLAUDE.md assumption that both adapters ship a mock is incorrect on this
branch (`cgh/deploy`).

## 2. Mock vs Real Selection in Fleet Adapter Entrypoints

Both `cgh_fleet_adapter_mir.py` and `cgh_mc_fleet_adapter_mir.py` define these
CLI flags in `argparse`:

```
-m / --mock       Init a mock adapter instead (does not require a schedule node,
                  but can interface with the REST API)
-d / --dry-run    Sets mock to True and disables all REST calls.
```

However, **both flags are effectively inert**:

```python
if dry_run:
    print('Dry run finished')
    # We don't have a mock adapter for the Easy API, so for now we should
    # just exit ...
    exit()
```

- `args.mock` is parsed but never read after parsing — no code branch uses it.
- `args.dry_run` simply prints a line and exits.
- `MockRobot` / `cgh_mock_robot_mir` is never imported inside either entrypoint.
- A per-robot `mir_config.mock: True` key exists as a commented-out YAML hint in
  every fleet config (`# mock: True`), but no Python code references
  `mir_config.get('mock')` (grep returned no live matches under `cgh/config/` and
  none in `setup.py` files).

**Conclusion**: There is no working mock-mode toggle inside the fleet adapters.
The only way to "mock" is to point `mir_config.base_url` at an external HTTP
server that mimics the MiR REST API.

## 3. `cgh_simulated_door`

Actual location (not under `cgh_adapters/` as CLAUDE.md suggests):
`src/SNW-CGH/cgh_hardware/cgh_simulated_door/`.

- Uses `CMakeLists.txt` + `package.xml` (ament_cmake layout), not `setup.py`.
- Executables exposed (from `ros2 pkg executables`):
  `door_controller.py`, `door_monitor.py`, `simulated_door_node.py`.
- `simulated_door_node.py` imports `cgh_simulated_door.door_simulator.DoorSimulator`
  (a rclpy `Node` subclass) and spins it.
- **Publishes `door_states` and subscribes to `door_requests` directly on ROS2**
  — i.e., it replaces `cgh_door_adapter`'s role of bridging physical doors to
  RMF. It does NOT use MQTT. Config YAML topics: `door_states_topic: door_states`,
  `door_requests_topic: door_requests`, `door_info_topic: door_info`.
- Simulates physical motion (open_duration, close_duration, auto_close, door
  types: SINGLE_SLIDING, DOUBLE_SLIDING, SINGLE_SWING, DOUBLE_SWING,
  SINGLE_TELESCOPE) rather than mocking the MQTT bridge.
- So for simulation: running `cgh_simulated_door` INSTEAD of `cgh_door_adapter`
  is sufficient. No MQTT door mock required if this route is chosen. The sample
  config defines 5 demo doors and would need extending to the 34 real CGH doors.

## 4. Launch Files

### `common.launch.xml` (core RMF infrastructure)
Starts:
- `rmf_traffic_ros2 / rmf_traffic_schedule` (traffic schedule node)
- `rmf_traffic_ros2 / rmf_traffic_blockade` (blockade moderator)
- `rmf_building_map_tools / building_map_server` (loads building YAML)
- `rmf_visualization` include (rviz + visualizer, can be `headless`)
- `rmf_fleet_adapter / mutex_group_supervisor`
- `rmf_fleet_adapter / door_supervisor`
- `rmf_fleet_adapter / lift_supervisor`
- `rmf_task_ros2 / rmf_task_dispatcher`
- Optional `rmf_demos/dashboard.launch.xml` if `use_rmf_panel:=true`

### `cgh_sim.launch.xml`
Very thin:
```xml
<include file="$(find-pkg-share cgh)/cgh.launch.xml">
  ... use_sim_time, failover_mode
</include>
<include file="$(find-pkg-share cgh)/simulation_gz.launch.xml">
  map_name=cgh_deploy, gz_version=6
</include>
```
So `cgh_sim.launch.xml` = full production stack (`cgh.launch.xml`) + Gazebo.
**There is no "mock-robot" branch here** — Gazebo is the only simulation mode
wired into launch. For a no-Gazebo simulation, one would launch
`cgh.launch.xml` (or a subset) and skip `simulation_gz.launch.xml`.

### `simulation_gz.launch.xml`
Runs `gz sim --force-version {gazebo_version} -r -v 3 {world}.world` with
resource paths from `cgh_maps`/`cgh_assets`/`rmf_demos_assets`, plus a
`ros_gz_bridge parameter_bridge` for `/clock`. Requires
`rmf_robot_sim_gz_plugins` + `rmf_building_sim_gz_plugins` — both SKIPPED in
current colcon build. This will not function without those plugins built.

### `simulated_door.launch.py` (in `cgh_hardware/cgh_simulated_door/launch/`)
Args: `config_file`, `simulation_rate` (10.0 Hz), `publish_rate` (1.0 Hz),
`enable_monitor`, `enable_controller`, `test_mode`. Launches up to 3 nodes:
`simulated_door_node.py` (always), `door_monitor.py` (optional),
`door_controller.py` (optional).

Note: The launch file `cgh/launch/simulated_door.launch.py` does not exist —
only the one inside `cgh_hardware/cgh_simulated_door/launch/`.

## 5. Adapter `dry_run` / Mock Flags

### `cgh/config/**` grep
Only non-commented live entries:
- `building/door_config.yaml`: `dry_run: True` (bypasses GPIO chip in door adapter).
- `building/beacon_config.yaml`: `dry_run: False`.
- `building/mc_door_adapter_config.yaml`: `mock: True` (door-adapter-level).
- `cgh/mir_techfox_config.yaml`: `mock_cart_scan: True` (RFID bypass).
- All `# mock: True` lines inside robot `mir_config` blocks are commented out.

### Adapter `setup.py` files
grep `mock|sim|dry_run|fake|dummy|test_mode` returned **no matches** —
entrypoints are not conditionally registered on mock flags.

### `cgh_lift_adapter/`
Files: `LiftClientAPI.py`, `cgh_lift_adapter.py`, `mock_lift_plc.py`, `__init__.py`.

- `cgh_lift_adapter.py` itself contains no mock/sim/dry_run/test branching —
  it talks to `LiftAPI` unconditionally. No way to toggle it into mock mode via
  CLI or config.
- **But a sibling `mock_lift_plc.py` exists** inside the package: a standalone
  MQTT client (paho) that impersonates the Orio PLC. It subscribes to
  `fleet_manager` topic, replies on `state_machine_response`, publishes periodic
  `update: lift_status` messages. Has a `--react` flag controlling whether the
  mock moves to the commanded floor after 10 s. It's NOT registered as a
  console_script entry point (no ros2 pkg executable), so it must be invoked
  directly with `python3 mock_lift_plc.py -c <config> -r 1`.
- Note: `mock_lift_plc.update_lift_state` hardcodes `lift_name:
  'cgh-mc-romi-lf001'` regardless of config (bug / limitation).

## 6. Fleet Config Mock Entries

Grep results for `mock|sim|use_sim` against the 3 fleet configs — ALL mock
references in robot blocks are **commented out** (`# mock: True`). The only
live flag is `mock_cart_scan: True` in `mir_techfox_config.yaml` (not one of
the three production configs).

Robot entry structure (representative, `ot_mir_config.yaml`):
```yaml
rmf_fleet:
  robots:
    mir001:
      # charger: "SCM_Parking_1"
      max_merge_waypoint_distance: 0.25
      max_merge_lane_distance: 1.0
      mir_config:
        base_url: "https://mir001/api/v2.0.0/"
        user: "application/json"
        password: "Basic <token>"
```

MC-Linen has 1 live robot (`mir003`, mapped to LINDI-1 per CLAUDE.md) — `mir005`
block is fully commented. MC-CSSD has 4 live robot entries (cssdmir001-004)
but only 2 unique IPs and `# TODO change to cssd missions` in actions.

The simplest mock route: override `base_url` to a local mock HTTP server
per-robot in the fleet YAML.

## 7. TTSH Reference

### `~/TTSH_Sim/simulation/start_cgh_sim.sh` (first 100 lines)
Orchestrator starting: (1) MQTT broker (Docker), (2) 9 FastAPI mock robots,
(3) 4 mock lift PLCs (MQTT), (4) sync configs, (5-7) 3 fleet adapter launches,
(8) optional Gazebo, (9) optional API+dashboard. Flags: `--headless`,
`--no-gazebo` (default true; Gazebo OOMs 16 GB systems), `--no-web`,
`--gazebo-physics`. PID tracking under `logs/pids/`.

### `~/TTSH_Sim/simulation/mock_robots/`
Files: `alert_auto_responder.py`, `mock_mir_robot.py`.
`mock_mir_robot.py` is a much richer FastAPI mock than the CGH one:
per-instance `--port --name --config`, movement interpolation, map switching,
mission lifecycle, battery simulation, optional rclpy integration for
`--gazebo-physics` (publishes `PathRequest`/`RobotState`/TF). Contains a MAPS
list tied to TTSH building levels — would need replacement for CGH levels.

### `~/TTSH_Sim/simulation/mock_lifts/`
Files: `mock_lift_plc.py`.
MQTT PLC impersonator. Defines mode constants (NORMAL=0, OOS=1, FIRE=2,
EMERGENCY=3, AGV=4, OFFLINE=5) and directions (UP/DOWN/STOPPED). Docstring
specifies the exact adapter<->PLC JSON protocol on `fleet_manager_topic` /
`sm_response_topic`. Config-driven `floors`, `travel_time_seconds`,
`mqtt_host`. Functionally a superset of CGH's in-tree `mock_lift_plc.py`.

## 8. ROS2 Node Verification (`ros2 pkg executables`)

```
cgh_fleet_adapter_mir:
  cgh_fleet_adapter_mir
  dispatch_dropoff
  dispatch_pickup
cgh_mc_fleet_adapter_mir:
  cgh_mc_fleet_adapter_mir
  ib_read_only_fleet_driver
  lane_closure
  read_only_fleet_driver
  read_only_publisher
  rmf_cart_delivery
  rmf_milkrun_delivery
cgh_lift_adapter:          cgh_lift_adapter
cgh_door_adapter:          cgh_door_adapter
cgh_beacon_adapter:        cgh_beacon_adapter
cgh_simulated_door:
  door_controller.py
  door_monitor.py
  simulated_door_node.py
cgh:                       (no executables — launch/config package)
```

Notable:
- **No `cgh_mock_robot_mir` console script** in either fleet adapter package.
- **No `mock_lift_plc` console script** in `cgh_lift_adapter`.
- `cgh_simulated_door` builds cleanly and exposes 3 scripts (installed
  via CMake).

---

## Summary & Recommendations

1. **Are built-in mocks sufficient, or do we need standalone mock HTTP
   servers?** The in-tree OT `cgh_mock_robot_mir.py` is a toy — single static
   pose, no interpolation, no battery, no mission state machine, hard-coded
   port. It cannot drive 9 robots meaningfully. The MC adapter has **no**
   mock file at all. The fleet adapters' `--mock`/`--dry-run` flags are
   non-functional. **Recommendation**: port the TTSH `mock_mir_robot.py`
   (full interpolation, mission lifecycle, battery) into
   `~/CGH_Sim/simulation/mock_robots/`, adapt MAPS to CGH levels (CSSD_OT-B1,
   CSSD_OT-L3, CSSD_MC-B1 through L4), and override each robot's
   `mir_config.base_url` to `http://127.0.0.1:{port}/api/v2.0.0/` via
   runtime-patched fleet configs.

2. **Use `cgh_simulated_door` or need MQTT door mocks?**
   `cgh_simulated_door` replaces the entire door-MQTT chain by publishing
   `DoorState` directly on ROS2 — it is the simpler option. Choose one of:
   (a) launch `cgh_simulated_door` with a CGH-specific config listing the 34
       real door names, skipping `cgh_door_adapter` entirely; OR
   (b) keep `cgh_door_adapter` (with `dry_run: True` already set in
       `door_config.yaml`) plus a mock MQTT server that echoes door requests.
   Option (a) is cleaner and avoids MQTT plumbing; option (b) exercises the
   production door-adapter code path. For first-pass no-Gazebo sim, go with
   (a); for integration testing that matches production, use (b) later.

3. **Do we need mock lift PLCs?** Yes — `cgh_lift_adapter` has no toggle and
   always talks MQTT to a real PLC. The bundled `mock_lift_plc.py` works but
   has a hard-coded `lift_name: 'cgh-mc-romi-lf001'` bug, is not an installed
   executable, and only covers one lift. Port TTSH's `mock_lift_plc.py` (2
   instances needed: `cgh-mb-romi-lf001`, `cgh-mc-romi-lf002`) into
   `~/CGH_Sim/simulation/mock_lifts/`. A local Mosquitto broker is already
   running on this machine.

4. **Minimal components for no-Gazebo sim**:
   - Mosquitto broker (native, already running, auth orio/oriopw).
   - 9 mock MiR HTTP servers (ported TTSH-style).
   - 2 mock lift PLCs (ported TTSH-style; MQTT).
   - `cgh_simulated_door` node configured with 34 CGH door names (OR
     `cgh_door_adapter` with `dry_run: True` + MQTT door mock).
   - `cgh_beacon_adapter` with `dry_run: False` swapped to `True`, OR a mock
     beacon MQTT responder (75 beacons).
   - RMF core from `common.launch.xml`: schedule, blockade, building_map,
     mutex_group_supervisor, door_supervisor, lift_supervisor,
     task_dispatcher, visualization.
   - 3 fleet-adapter launches (OT, MC-Linen, MC-CSSD) using sim-patched YAMLs.
   - Optional: RTLS adapter, smart cart API, rmf-web dashboard.

5. **Create vs already exists**:
   - **Already usable**: `cgh_simulated_door` (extend config), RMF core
     `common.launch.xml`, all 6 adapter executables, door/beacon `dry_run`
     flags, `mir_techfox mock_cart_scan`, mosquitto broker.
   - **Must create in `~/CGH_Sim/simulation/`**:
     * `mock_robots/mock_mir_robot.py` (port from TTSH, adapt maps).
     * `mock_lifts/mock_lift_plc.py` (port from TTSH, parametrize lift_name).
     * Optional `mock_doors/` MQTT responder if not using `cgh_simulated_door`.
     * Optional `mock_beacons/` MQTT responder.
     * `start_cgh_sim.sh` orchestrator (adapt TTSH version; already promised in
       CLAUDE.md Quick Start).
     * Sim-patched fleet configs (runtime overlay of `base_url` per robot).
     * `simulated_door_config.yaml` listing the 34 CGH doors with geometries,
       OR a simpler config if the geometry doesn't matter for headless sim.
     * A `common.launch.xml`-only launcher that skips
       `simulation_gz.launch.xml` (since Gazebo plugins are skipped in build).
   - **Explicitly not reusable without fixes**:
     * OT `cgh_mock_robot_mir.py` (too minimal; keep as reference only).
     * In-tree `cgh_lift_adapter/mock_lift_plc.py` (hard-coded lift name,
       not installed; superseded by TTSH port).
     * Fleet-adapter `--mock` / `--dry-run` CLI flags (dead code).
