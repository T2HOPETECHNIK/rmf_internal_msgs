# CGH Simulation Guide

Last updated: 2026-06-02

## 1. Overview

The CGH simulation is a full software replacement for the physical CGH
hospital robot fleet environment. It stands in for:

- **9 MiR mobile robots** (3× MiR200 OT, 2× MiR250 MC-Linen, 4× MiR250
  MC-CSSD) — FastAPI HTTP mocks emulating the MiR REST API.
- **2 ORIO lift PLCs** (`cgh-mb-romi-lf001`, `cgh-mb-romi-lf002`) — MQTT
  mocks publishing lift state and honoring AGV-mode calls.
- **31 ROMI doors** (3 OT + 28 MC) — MQTT door server implementing the
  `DoorClientAPI` read/open/close protocol.

Everything else (RMF core, fleet/lift/door adapters, API server, dashboard)
is the real production code from `src/SNW-CGH/` and `src/rmf-web/` — the
mocks only sit at the hardware boundary.

## 2. Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│                         Dashboard (:3000)                         │
└────────────────────────────┬─────────────────────────────────────┘
                             │ HTTP / WS
┌────────────────────────────▼─────────────────────────────────────┐
│                     rmf-web api-server (:8000)                    │
│   REST: /fleets /doors /lifts /building_map /tasks /...           │
│   WS  : /_internal  (adapters push fleet/task state here)         │
│   rclpy bridge subscribes to /door_states /lift_states /map       │
└────────────────────────────┬─────────────────────────────────────┘
                             │ ROS 2 Humble (DDS)
   ┌─────────────────────────┼──────────────────────────────────┐
┌──▼──────────────┐  ┌───────▼───────────┐   ┌─────────────────┐
│   RMF core      │  │  Fleet adapters   │   │ Lift/door       │
│  (7 nodes)      │  │ cgh_fleet_adapter │   │ adapters        │
│                 │  │   _mir      (OT)  │   │ (x2 lifts,      │
│                 │  │ cgh_mc_fleet_     │   │  x2 door sets)  │
│                 │  │   adapter_mir     │   │                 │
└─────────────────┘  └─────────┬─────────┘   └──────┬──────────┘
                               │HTTP                │MQTT
                        ┌──────▼───────┐   ┌────────▼──────────┐
                        │ 9 mock MiRs  │   │ mosquitto (1883)  │
                        │ 22001-22009  │   │ cgh/{door}/*      │
                        └──────────────┘   │ orio/{lift}/*     │
                                           └────────┬──────────┘
                                                    │
                                          ┌─────────▼─────────┐
                                          │ mock doors / lifts│
                                          └───────────────────┘
```

## 3. Quick Start

```bash
cd ~/cgh_ws/src/SNW-CGH/simulation   # or ~/cgh_ws/simulation if symlinked
./start_cgh_sim.sh start             # default: --fleet all (MC + OT + Swisslog + MB-B1 + api + SCAS + dashboard)
# ~60s: dashboard first build + all adapters wire up.
# If `curl localhost:8000/fleets` shows any fleet with robots:{}, stop+start.
./start_cgh_sim.sh stop              # same default fleet (all)

# ED basement only (lighter — no LINDI/STERI/OT/Swisslog):
./start_cgh_sim.sh start --fleet mb-b1
./start_cgh_sim.sh stop --fleet mb-b1
```

SCAS auto-starts on :9090 with default `all`. Pass `--fleet mc-linen|mc-cssd|ot|mb-b1|...` to run one slice only.

Dashboard: http://localhost:3000 (auth disabled).
API:       http://localhost:8000 (`/openapi.json`).
Flags: `--no-web` skips api-server + dashboard; `--no-rmf-core` skips ROS.

## 4. Fleet Modes

| `--fleet`  | Robots                   | Infra                                       |
|------------|--------------------------|---------------------------------------------|
| `all` *(default)* | 9 legacy MiRs + Swisslog + ED food + 7 Flashbot | all lifts+doors+RMF+api+dashboard+SCAS+mock_handlers |
| `mb-b1`    | ed_food_1/2 + medi_1..3 + port_1..4 | MC doors, RMF, api, dashboard, 3 fleet adapters |
| `ed-food`  | ed_food_1, ed_food_2           | MC doors, RMF, api, dashboard               |
| `medication` | medi_1..medi_3     | MC doors, RMF, api, dashboard, MQTT         |
| `mc-linen` | LINDI-1/2 (mir004/005)   | MC lift, MC doors, RMF core                 |
| `mc-cssd`  | STERI-1..4               | MC lift, MC doors, RMF core                 |
| `mc-all`   | mc-linen + mc-cssd       | MC lift, MC doors, RMF core                 |
| `ot`       | mir001..003              | OT lift, OT doors, RMF core                 |
| `swisslog` | read-only AGVs           | RMF, Swisslog driver + adapter              |

Shared MC infra (lift/doors) is torn down only when no MC fleet remains.
Prefer `--fleet all` for stop/start when multiple fleets share infra.

## 5. Port Table

| Component              | Port  | Protocol   |
|------------------------|-------|------------|
| mir001                 | 22001 | HTTP       |
| mir002                 | 22002 | HTTP       |
| mir003                 | 22003 | HTTP       |
| mir004                 | 22004 | HTTP       |
| mir005                 | 22005 | HTTP       |
| cssdmir001             | 22006 | HTTP       |
| cssdmir002             | 22007 | HTTP       |
| cssdmir003             | 22008 | HTTP       |
| cssdmir004             | 22009 | HTTP       |
| OT fleet_manager       | 22012 | Internal   |
| MC-Linen fleet_manager | 22013 | Internal   |
| MC-CSSD  fleet_manager | 22014 | Internal   |
| mosquitto              | 1883  | MQTT       |
| api-server             | 8000  | HTTP / WS  |
| Dashboard              | 3000  | HTTP       |

## 6. Key Files (relative to `simulation/`)

| Path                                                    | Role                                              |
|---------------------------------------------------------|---------------------------------------------------|
| `start_cgh_sim.sh`                                          | Main orchestrator (start/stop/status)             |
| `mock_robots/mock_mir_robot.py`                         | FastAPI MiR REST mock                             |
| `mock_lifts/mock_lift_plc.py`                           | MQTT ORIO lift PLC mock                           |
| `mock_doors/mock_door_mqtt.py`                          | MQTT door server (DoorClientAPI proto)            |
| `configs/robots/{mir00{1..5},cssdmir00{1..4}}.yaml`     | Per-robot init pose + port + fleet                |
| `configs/fleet/ot_mir_sim_config.yaml`                  | OT fleet adapter config                           |
| `configs/fleet/mir_mc_linen_sim_config.yaml`            | MC-Linen fleet adapter config                     |
| `configs/fleet/mir_mc_cssd_sim_config.yaml`             | MC-CSSD fleet adapter config                      |
| `configs/lifts/{mc,ot}_lift_lf00[12].yaml`              | Mock lift topology                                |
| `configs/doors/{mc,ot}_doors.yaml`                      | Mock door name list                               |
| `configs/lift_adapters/{mc,ot}_lift_sim.yaml`           | `cgh_lift_adapter` config                         |
| `configs/door_adapters/{mc,ot}_door_sim.yaml`           | `cgh_door_adapter` config                         |
| `mqtt-server/mqt55/`                                    | Legacy mosquitto sim config (unused; native apt)  |
| `docs/`                                                 | Phase reports + this guide                        |
| `logs/`                                                 | Per-component stdout/stderr (cleared on `start`)  |

## 7. Task Dispatch

```bash
source /opt/ros/humble/setup.bash
source ~/CGH_Sim/install/setup.bash

# MC-Linen (nav_graph 1):
ros2 run rmf_demos_tasks dispatch_patrol -p MC_Linen_Charger_1 -n 1
# MC-CSSD  (nav_graph 2):
ros2 run rmf_demos_tasks dispatch_patrol -p MC_CSSD_Charger_3 -n 1
# OT       (nav_graph 0):
ros2 run rmf_demos_tasks dispatch_patrol -p OT_Charger_1 -n 1
```

Delivery missions: see `src/SNW-CGH/cgh_adapters/missions/rmf_missions.json`.

## 8. API Endpoints (verified)

All on `http://localhost:8000`, auth disabled:

| Endpoint            | Status | Notes                                     |
|---------------------|--------|-------------------------------------------|
| `GET /building_map` | 200    | CGH map, 8 levels, cached PNGs            |
| `GET /doors`        | 200    | 29 doors                                  |
| `GET /lifts`        | 200    | 2 lifts                                   |
| `GET /fleets`       | 200    | Multiple fleets with robots (count depends on `--fleet`; default `all` includes MB-B1) |
| `GET /tasks`        | 200    | Task history                              |
| `GET /openapi.json` | 200    | Full spec                                 |
| `WS  /_internal`    | —      | Fleet adapters push state here            |

## 9. Known Issues & Workarounds

- **Scheduler first-boot race**: Adapters occasionally start before the
  RMF schedule node is ready. Symptom: `/fleet_states` empty, or one
  fleet's `robots: {}` in `/fleets`. Workaround:
  `./start_cgh_sim.sh stop --fleet all && ./start_cgh_sim.sh start --fleet all`.
- **MC-Linen intermittent**: After stop+start, sometimes only 2 of 3
  fleets publish `/fleet_states`. Stop+start again.
- **OT "Other error: None"**: Cosmetic log line from OT adapter during
  the `add_robot` sweep; robots still register.
- **`max_merge_waypoint_distance=100.0`**: Fleet configs set this very
  high to absorb residual MiR↔RMF transform error. Not for production.
- **`/fleets` requires `server_uri`**: api-server does not subscribe to
  `/fleet_states` over ROS. `start_cgh_sim.sh` passes `server_uri` to each
  adapter (OT: `-s ws://…`; MC variants: `--ros-args -p server_uri:=…`).

## 10. Troubleshooting

| Symptom                                 | Check                                                                                           |
|-----------------------------------------|-------------------------------------------------------------------------------------------------|
| `start_cgh_sim.sh` aborts silently          | `set -eo pipefail` strict; inspect last log in `simulation/logs/`.                              |
| `/fleets` returns `[]`                  | `tail simulation/logs/api_server.log` for `connection rejected (403)` = wrong ws path; must be `/_internal`. |
| One fleet has `robots: {}`              | Scheduler race — stop+start.                                                                    |
| Doors all `OFFLINE`                     | mosquitto not running (`systemctl status mosquitto`) or `mock_doors` not launched.              |
| Dashboard blank / won't compile         | Delete `node_modules/.cache`; ensure `is unset (Node 22 rejects it).           |
| `ros2 topic echo /fleet_states` empty   | Adapter process dead — check `simulation/logs/<fleet>_fleet_adapter.log`.                       |
| Mock robot unresponsive                 | `curl http://localhost:22004/api/v2.0.0/status` — expect 200 MiR-shaped JSON.                   |
| No trajectory lines on dashboard        | `ss -tlnp \| grep 8006` must show `schedule_visual`; `curl http://localhost:8006` must return `426`. If missing, `tail simulation/logs/rmf_visualization.log` and restart via `./start_cgh_sim.sh stop && ./start_cgh_sim.sh start`. |

Useful commands:

```bash
./simulation/start_cgh_sim.sh status --fleet all
ros2 topic list | grep -E 'fleet_states|door_states|lift_states'
ros2 topic echo /fleet_states --once
curl -s http://localhost:8000/fleets | python3 -m json.tool
ls ~/CGH_Sim/simulation/logs/
```

## 11. Dependencies

System / global:
- Ubuntu 22.04 + ROS 2 Humble (`/opt/ros/humble/`)
- mosquitto (native apt + systemd), anonymous on 127.0.0.1
- Node.js v22, pnpm 8.6.12

Python (user-site, `~/.local/`):
- `paho-mqtt==1.6.1` — **must** be `<2.0` (v2 breaks `cgh_lift_adapter`'s
  v1 `mqtt.Client(name)` constructor).
- `setuptools==58.2.0` — pinned for colcon `--editable` installs.
- `numpy<2.0` (currently 1.26.4) — numpy 2 ABI-incompatible with
  pybind11 2.9.1 used by `rmf_adapter`.
- `fastapi`, `uvicorn`, `requests`, `nudged`, `icecream`.

rmf-web venv (`src/rmf-web/.venv/`):
- api-server installed editable; `aiohttp` added for `smart_cart_access`.

Build reminder:
```bash
colcon build --symlink-install \
  --allow-overriding rmf_building_map_msgs rmf_door_msgs rmf_lift_msgs \
  --packages-skip rmf_building_sim_gz_plugins rmf_robot_sim_gz_plugins rmf_demos_gz
```


## Phase 5c — LINDI-2 position fix + navigation verified (2026-04-15)

All 9 robots register with distinct RMF positions:
- mir_mc_linen: LINDI-1 @ MC_Linen_Charger_1 (244.51,-169.35), LINDI-2 @ MC_Linen_Charger_2 (244.53,-168.33)
- mir_mc_cssd: STERI-1..4 on CSSD_MC-B1
- mir (OT): mir001..3 on CSSD_OT-L3

Fix: `max_merge_waypoint_distance` lowered from 5.0 -> 0.5 in
`simulation/configs/fleet/mir_mc_linen_sim_config.yaml`. At 5.0, both LINDIs
snapped to the same waypoint because Charger_1, Charger_2 and
MC_Linen_7_Pickup all sat within 2.7 m; 0.5 m forces each robot onto its
true charger. The yaml initial_position values (LINDI-1 94.229,48.345 /
LINDI-2 94.243,49.418) already matched the formula
`mir = translation + scale * R(rotation) * rmf` and did not need edits.

Navigation test (`dispatch_patrol -p MC_Linen_19`): LINDI-1 executed
sequential missions Charger_1_Wait_Point -> out-of-lift pose ->
Linen_Store_Exit_Point, locking mutex `MC_B1_linen_store_charger` and then
requesting door `cgh-mc-b1romi-dr009`. Multi-waypoint planning confirmed.


## Phase 5d — Door handshake + trajectory server (2026-04-15)

Under `--fleet all` the MC and OT door adapters collided on MQTT
(hardcoded client id `cgh_door_adapter` in src/) and flapped once a
second — doors never confirmed OPEN and robots hung (e.g. LINDI-1 at
`cgh-mc-b1romi-dr009`). Fix: merge MC + OT doors into a single combined
adapter + mock when running `--fleet all`.

New configs:
- `simulation/configs/doors/all_doors.yaml` — 31 doors combined.
- `simulation/configs/door_adapters/all_door_sim.yaml` — combined adapter.

`start_cgh_sim.sh`:
- `start_all_doors` / `start_all_door_adapter` replace the per-fleet pair
  in `start_fleet_all` / `stop_fleet_all`.
- `start_trajectory_server` launches `ros2 launch rmf_visualization
  visualization.launch.xml headless:=true map_name:=CSSD_MC-B1`
  (schedule_visualizer WebSocket on `ws://localhost:8006` — dashboard
  `.env` already points there).

`mock_door_mqtt.py` gained a unique client id (`mock_doors_cgh_<pid>`, or
set via `mqtt_client_id` in config).

After fix: `/door_states` publishes OPEN/CLOSED transitions cleanly, the
dashboard shows actual modes (not UNKNOWN/OFFLINE), trajectory lines
render, and LINDI-1 completes a door handshake and continues past
`Linen_Store_Exit_Point`.

See `simulation/docs/phase5d-doors-trajectory.md`.


## SCAS (Smart Cart API Server)

SCAS runs on port 9090 as part of `--fleet all` (gated by `--no-web`).
Launched by `start_cgh_sim.sh` after the RMF api-server, before fleet adapters;
stopped before the api-server.

- Source: `src/smart_cart_api_server/` (poetry-managed, Python 3.10).
- Install (one-time): `cd src/smart_cart_api_server && poetry install`.
  Requires poetry in `~/.local/bin` (install via `curl -sSL https://install.python-poetry.org | python3 -`).
- Mode: production endpoints (`smart_cart_api_server.endpoints.endpoints:app`).
- Env: `API_SERVER_URL=http://localhost:8000`, `RMF_SCAS_CARD_ID_CSV=<repo>/CardId.csv`. Keycloak disabled.

Endpoints (`GET /openapi.json` for schema):
- `POST /compartment_authorization`
- `POST /cart_status_update`
- `POST /destination_complete`
- `GET  /robot_status/{robot_id}`
- `GET  /task_status/{task_id}`

Smoke test:
```
curl -X POST http://localhost:9090/compartment_authorization \
  -H 'Content-Type: application/json' \
  -d '{"dateTime":"2026-04-15T10:00:00+08:00","cartId":"STERI-1","cardId":"20763"}'
```


## Swisslog read-only fleet (added 2026-04-15, clarified 2026-04-16)

OTSAW AGVs integrated as an RMF **read-only** fleet (`read_only_bots`).

### Unified architecture (production / production-sim / our-sim / why-mock)

**Production.** At CGH, Swisslog's OTSAW AGVs publish their own state to
MQTT topic `orio/read_only_state` via a Swisslog-owned process running on
Swisslog infrastructure. RMF is a **consumer**: the CGH
`read_only_fleet_driver` subscribes to that MQTT topic, transforms
checkpoints into the RMF map frame, and republishes as
`/read_only_fleet_states`. A vanilla `rmf_fleet_adapter` running in
`control_type=read_only` mode then registers the fleet with the schedule
so MiR/other fleets plan around it.

**Production-sim (official SNW-CGH).** The SNW-CGH repo ships
`cgh_read_only.launch.xml`, which in sim mode launches a
`read_only_publisher` node that stands in for the Swisslog publisher.
That node is **Gazebo-coupled**: it subscribes to Gazebo model states,
converts each AGV's pose into the Swisslog checkpoint schema, and
publishes the same MQTT frames Swisslog would. This gives a full
`Gazebo -> publisher -> MQTT -> driver -> RMF` pipeline *provided* you
run Gazebo with the AGV models spawned.

**Our sim.** `~/CGH_Sim` is deliberately **headless** — no Gazebo, no
Ignition, no model_state topics. We replace the official
`read_only_publisher` with
`simulation/mock_swisslog/mock_swisslog_publisher.py`, which walks the
two AGVs along a pre-recorded path
(`simulation/mock_swisslog/read_only_path_multi_agv.json`) and emits
MQTT frames in the exact Swisslog wire format (2-checkpoint window,
event-driven queue pop on arrival, matches production
`read_only_publisher.py` semantics per `swisslog-comparison.md`). The
real CGH `read_only_fleet_driver` and a stock `rmf_fleet_adapter`
(read-only) run unmodified downstream — i.e. everything past the MQTT
seam is identical to production.

**Why mock instead of migrating to the official stack?** The official
stack cannot drive our pipeline without Gazebo. Bringing up Gazebo just
to animate two synthetic AGVs (we have no Gazebo models for any other
fleet either — MiR fleets also use HTTP mocks) would mean shipping
Gazebo worlds, AGV meshes, plugins, and physics just for this one fleet.
The mock publisher is the correct architecture for a non-Gazebo
simulator: it tests the half of the pipeline that RMF actually owns
(MQTT wire protocol -> driver -> schedule -> traffic interaction with
MiR fleets). Phase B explored migrating to the official stack; see
`swisslog-proper-sim-plan.md` (SUPERSEDED) for the investigation.

### Start / stop
```bash
./simulation/start_cgh_sim.sh start --fleet swisslog
./simulation/start_cgh_sim.sh stop  --fleet swisslog
./simulation/start_cgh_sim.sh status --fleet swisslog
```
Also included in `--fleet all`.

### Components (3 processes)
- `swisslog_mock` — `simulation/mock_swisslog/mock_swisslog_publisher.py`
  publishes to MQTT `orio/read_only_state` at 5 Hz (2 synthetic AGVs).
- `swisslog_driver` — `cgh_mc_fleet_adapter_mir read_only_fleet_driver`
  subscribes MQTT -> publishes `/read_only_fleet_states` (name
  `read_only_bots`).
- `swisslog_fleet_adapter` — `rmf_fleet_adapter` with
  `control_type=read_only`.

### Files (simulation-side, post Option C cleanup)
- `simulation/configs/swisslog/mock_swisslog.yaml` — broker + robots.
- `simulation/configs/swisslog/read_only_sim.yaml` — driver config
  (identity transform on CSSD_MC-B1).
- `simulation/mock_swisslog/mock_swisslog_publisher.py` — the mock.
- `simulation/mock_swisslog/read_only_path_multi_agv.json` — replay
  source (2 AGVs, byte-identical to the reference copy in
  `~/cgh_sim_ws/.../read_only_path_multi_agv.json`).

Removed in Option C cleanup (2026-04-16): `simulation/launch/cgh_read_only_sim.launch.xml`,
`simulation/swisslog/read_only_publisher_sim.py`,
`simulation/configs/swisslog/read_only_config_sim.yaml`,
`simulation/configs/swisslog/read_only_deliverybot_config_sim.yaml`,
`simulation/configs/swisslog/read_only_path_multi_agv.json`
(duplicate of the mock_swisslog/ copy), and untracked Phase B
placeholders under `src/SNW-CGH/cgh/config/cgh/read_only_*` that were
never wired in.

### MQTT schema
Topic `orio/read_only_state`. Filter: id MUST contain
`cgh-romi-swisslog-MB`.
```
{"robots":[{"id":"cgh-romi-swisslog-MB-1","name":"...",
 "batteryLevel":92.0,
 "currentPose":{"x":...,"y":...,"orientation":<deg>,"level":1},
 "currentNode":{"name":"..."},
 "checkpoints":[{"name":..,"x":..,"y":..,"orientation":..,"level":1}]}]}
```

### Known limits
- `/fleets` (rmf-web API) does NOT list `read_only_bots`. RMF's
  read-only fleet adapter does not push to the api-server
  `_internal` websocket. `/read_only_fleet_states` (ROS) is
  authoritative.
- Driver logs `Current node not in any lists` when robots are outside
  the renal corridor — harmless.


## Checkpoint window (2026-04-16)
Mock publishes only **2 checkpoints** per MQTT frame (current + next), matching production `read_only_publisher.py`. Publishing the full loop caused dashboard trajectories to cover every lane and blocked MiR robots via the traffic schedule. AGVs move autonomously along the `read_only_path_multi_agv.json` loop at ~0.5 m/s.


## Known bugs fixed (2026-04-16)

### Mock MiR charger position clobber
`simulation/mock_robots/mock_mir_robot.py` previously registered
`MC_Linen_Charger_1/2` at placeholder MiR coords `(5, 5)` / `(7, 5)` and
`24V_Charger_1..3` at guesses that did not match the robot spawn
positions. When the fleet adapter reused these guids for
`rmf_dock_and_charge`, the mock interpolated the robot *to* the fake
coord, producing `/status` position `(5, 5)` at dock completion. Fixed by
replacing the hardcoded values with the real MiR-frame spawn coordinates
from `configs/robots/*.yaml` and adding explicit `MC_CSSD_Charger_1..4`
entries for the STERI fleet.

Verified post-fix: `dispatch_patrol -p MC_Linen_19 -n 1` on LINDI-1
completes and the mock `/status` returns to `(94.229, 48.345)` (the real
charger), never `(5, 5)`. `/fleet_states` shows all 9 robots at their
expected RMF-frame positions (LINDI-1 @ `(244.51, -169.35)` =
`MC_Linen_Charger_1`).

### Swisslog mock checkpoint publisher
Replaced time/progress-driven `% n` checkpoint rotation with an
event-driven queue that pops on arrival (`< 0.5 m`) and guards against
coincident `cp0` (`< 0.3 m`). Matches production `read_only_publisher.py`.
See `swisslog-comparison.md` for details.


## Stop behavior — straggler cleanup

As of 2026-04-16, `./start_cgh_sim.sh stop [--fleet ...]` automatically sweeps
orphaned processes as its final step. After the per-fleet graceful stops
run, `stop_cleanup_stragglers` (in `start_cgh_sim.sh`) iterates a whitelist of
specific process-name patterns and `kill -9`s any remaining matches,
excluding the stop script itself ($$/$PPID):

- ROS2 / RMF core: `rmf_traffic_schedule`, `rmf_traffic_blockade`,
  `rmf_fleet_adapter`, `rmf_task_dispatcher`, `rmf_door_supervisor`,
  `rmf_lift_supervisor`, `rmf_mutex_group_supervisor`,
  `rmf_building_map_server`, `rmf_visualization`, `schedule_visualizer`
- CGH adapters: `cgh_mc_fleet_adapter_mir`, `cgh_fleet_adapter_mir`,
  `cgh_lift_adapter`, `cgh_door_adapter`, `read_only_fleet_driver`
- Mocks & web: `mock_mir_robot`, `mock_lift`, `mock_doors`,
  `mock_swisslog`, `react-scripts`, `uvicorn.*api_server`,
  `uvicorn.*smart_cart_api_server`, `api_server.app`, `-m api_server`,
  `-m smart_cart_api_server`

Each kill is logged as `Swept stale process matching '<pattern>' (PID N)`
followed by a summary `Cleanup killed N straggler process(es)`. When
nothing needs cleaning the function is silent.

Why this exists: `kill_by_pid` sends a single SIGTERM to the recorded PID
group; ROS2 nodes, `ros2 launch` child trees, and renamed/orphaned mocks
(e.g. after Phase 5c robot renames) frequently escape. The sweep makes
`stop` idempotent regardless of how the previous run crashed or was
renamed. Earlier manual recipes (`pkill -9 -f mc_door_sim.yaml` etc.)
documented in `CLAUDE.md` are now redundant — kept as historical record.



## Lane closure supervisor (Phase 5e)

One `lane_closure` ROS2 node per fleet (provided by
`cgh_mc_fleet_adapter_mir`) monitors `/fleet_states` and publishes on
`/lane_closure_requests` to open/close nav-graph lanes near congestion
hotspots. Each supervisor watches a small set of target waypoints
configured under `rmf_fleet.lane_closures:` in its fleet YAML; when the
number of robots within `threshold` metres of a target reaches
`robot_limit`, the entry lane to that area is closed, and reopened once
robots leave. Supervisors run for all three fleets (MC-Linen, MC-CSSD,
OT) — every fleet YAML in `configs/fleet/` currently has a
`lane_closures:` section. `start_cgh_sim.sh` launches one supervisor per
active fleet (label `lane_closure_<fleet>`, PID file
`logs/pids/lane_closure_<fleet>.pid`, log `logs/lane_closure_<fleet>.log`)
after the corresponding fleet adapter starts, and stops it first on
shutdown. `stop_cleanup_stragglers` matches the pattern `lane_closure`
so orphans are swept on the next stop. To add closures for a new fleet,
add a `lane_closures:` block to that fleet's YAML with
`target_wp`/`target_map`/`lane_entry_wp`/`lane_exit_wp`/`robot_limit`/`threshold`
keys (every waypoint must exist in the nav graph referenced by the fleet
adapter — the supervisor asserts on startup) and add a
`start_lane_closure_<fleet>` / `stop_lane_closure_<fleet>` pair wired
into the fleet start/stop functions.


## E-stop simulation (Phase 5f, 2026-04-22)

Press / release the e-stop on any mock MiR robot. Added to match the
operator-facing behaviour of the real MiR e-stop button. Per-robot,
sim-side only, persistent until released.

```bash
# From simulation/
./scripts/simulate_estop.sh press   STERI-1      # freeze in place
./scripts/simulate_estop.sh status  STERI-1
./scripts/simulate_estop.sh release STERI-1      # resume, Ready state
```

Behaviour:
- Press: robot halts at its current `(x, y)`, interpolation loop exits,
  `state_id` -> 12 (ERROR), `state_text` -> `"EmergencyStop"`; any
  `Executing` mission is marked `Aborted`; Pending missions stay queued
  but will not start. `PUT /status` calls are silently ignored while
  engaged, so the press is sticky across fleet-adapter polls.
- Release: `state_id` -> 3, `state_text` -> `"Ready"`, position preserved;
  queued Pending missions will start on the next queue-worker tick.
- Fleet-adapter reaction: CGH MC adapter
  (`cgh_mc_fleet_adapter_mir/robot_adapter_mir.py:315`) calls
  `more.override_status('error')` on seeing EmergencyStop and clears the
  override on release. The aborted mission is not resumed — the task
  layer decides whether to replan.

Known robots: `mir001`..`mir003`, `LINDI-1`, `LINDI-2`, `STERI-1`..`STERI-4`.

Port mapping lives in the helper (`simulation/scripts/simulate_estop.sh`).
Full design notes and verification log in
`simulation/docs/features-added.md`.

Why this is not ported from TTSH: TTSH's equivalent is
`push_out_of_lift`, which teleports the robot 2.5 m from the nearest lift
and auto-clears within 1 s — a specific incident reproduction, not a
press/release primitive. The CGH feature is a new implementation informed
by that code.

