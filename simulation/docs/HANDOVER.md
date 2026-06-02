# CGH_Simulation — Handover

Branch: `CGH_Simulation` (SNW-CGH). Last verified: 2026-04-16.
Work desktop: snw-ttsh@snw-ttsh.

## Quick Start

```bash
cd ~/cgh_ws/src/SNW-CGH/simulation   # or ~/CGH_Sim/simulation
./start_cgh_sim.sh start              # default: all fleets (MC + OT + Swisslog + MB-B1)
./start_cgh_sim.sh status
./start_cgh_sim.sh stop

# ED basement only (lighter):
./start_cgh_sim.sh start --fleet mb-b1
```

Per-fleet: `--fleet mc-linen | mc-cssd | ot | mb-b1 | ed-food | medication | mc-all | swisslog | all`.
Omit `--fleet` on start/stop/status to use `all`.
Opt-out: `--no-web` (skip api-server + React dashboard),
`--no-rmf-core` (mocks only).

Dashboard: http://localhost:3000  ·  API: http://localhost:8000
Trajectory WS: ws://localhost:8006

## What's running (full stack, default / `--fleet all`)

| Layer           | Process                              | Port / Topic                |
|-----------------|--------------------------------------|-----------------------------|
| MQTT broker     | mosquitto (systemd)                  | 1883 (orio / oriopw)        |
| Mock MiR        | mock_mir_robot.py x 11               | 22001-22009, 22015-22016 (ED food) |
| Mock Flashbot   | mock_flashbot_mqtt.py x 7            | MQTT (medication + portering) |
| Mock handlers   | ~/cgh_ws/mock_handlers.py            | food + medication GUIDs     |
| Mock lift PLC   | mock_lift_plc.py x 2                 | orio/<lift>/* MQTT          |
| Mock doors      | mock_door_mqtt.py (combined, 31)     | cgh/<door>/* MQTT           |
| Mock Swisslog   | mock_swisslog_publisher.py           | /read_only_fleet_states     |
| RMF core        | schedule, blockade, map_server,      | ROS2                        |
|                 | mutex/door/lift supervisors,         |                             |
|                 | task_dispatcher                      |                             |
| Trajectory vis  | rmf_visualization (headless)         | ws://localhost:8006         |
| Fleet adapters  | cgh_fleet_adapter_mir (OT),          | fleet_manager 22012-22014   |
|                 | cgh_mc_fleet_adapter_mir x 2 (MC)    |                             |
|                 | mir_ed_food, flashbot_medication,    | graphs 5–7                  |
|                 | flashbot_portering (MB-B1)           |                             |
| Swisslog driver | read_only_fleet_driver (STERI logic) | /swisslog_*_area_trigger    |
| Lift adapters   | cgh_lift_adapter (OT, MC)            | /lift_states                |
| Door adapter    | cgh_door_adapter (combined 31)       | /door_states                |
| API server      | rmf-web api-server                   | 8000 (auth disabled)        |
| Dashboard       | rmf-web dashboard (react-scripts)    | 3000                        |

Legacy 9 robots: OT `mir001..003`; MC-Linen `LINDI-1/2`; MC-CSSD `STERI-1..4`.
MB-B1 adds `mir010/011` + `flashbot01..07`. Use `--fleet mb-b1` to run basement only.

## Branch context

- Forked from `cgh/deploy`; inherits all SC2-850 changes (dual
  Swisslog trigger topics, MC robot-adapter divert logic, fire-alarm
  task-id fix, lift-lobby mutex, waypoint lowercase fix).
- Sim-only additions live in `simulation/` (symlinked at
  `~/CGH_Sim/simulation`; real path is `src/SNW-CGH/simulation/`).
- Only two `src/` edits, both authorised in Phase 4a: `update_handle
  = None` guard in the OT and MC `robot_adapter_mir.py`. Upstream
  commit b66d8b0.

## Directory layout

```
~/CGH_Sim/
├── install/                                # colcon output
├── src/
│   ├── SNW-CGH/                            # this repo (CGH_Simulation)
│   │   ├── cgh, cgh_maps, cgh_assets
│   │   ├── cgh_adapters/                   # fleet / lift / door / beacon / rtls
│   │   └── simulation/                     # sim harness (this doc lives here)
│   │       ├── start_cgh_sim.sh
│   │       ├── configs/                    # robots, fleets, lifts, doors, swisslog
│   │       ├── mock_robots|mock_lifts|
│   │       │   mock_doors|mock_swisslog/
│   │       ├── docs/                       # phase reports, SIMULATION_GUIDE, HANDOVER
│   │       └── logs/                       # runtime logs + pids/
│   ├── rmf/                                # RMF core (vcs, DO NOT MODIFY)
│   ├── rmf-web/                            # api-server + dashboard (cgh/deploy)
│   └── smart_cart_api_server/
└── simulation -> src/SNW-CGH/simulation
```

## Key design decisions

- **No Gazebo**: pure HTTP + MQTT mocks. Fleet adapters talk to mocks
  exactly like real MiR / ORIO / Swisslog hardware.
- **Shared infra under `--fleet all`**: one combined door adapter +
  mock (31 doors), one RMF core, one api-server. Separate MC vs OT
  lift adapters and lift PLCs.
- **api-server subscription**: state is pushed by each fleet adapter
  over `ws://localhost:8000/_internal`, not via ROS topic. Every
  adapter is launched with `server_uri` set (OT: `-s`, MC: `--ros-args
  -p server_uri:=...`).
- **numpy / setuptools pins**: `numpy<2.0` (1.26.4) and
  `setuptools==58.2.0` required for Humble + pybind11 2.9.1 ABI.
- **paho-mqtt 1.6.1**: pinned. v2+ breaks `cgh_lift_adapter` (uses v1
  `mqtt.Client(name)` constructor).

## SC2-850 Landmine

Inherited from `cgh/deploy` but the known-bad guard pattern is **not**
present on this branch:

- No `if checkpoints < 2` in `read_only_fleet_driver.py`.
- No `if len(checkpoints) < 2` either.
- The only `checkpoints` references (~line 339-345) are a normal
  iteration loop: `checkpoints = robot['checkpoints']; for pt in
  checkpoints:`.

Re-verify after any future merge:

```bash
grep -n "checkpoints *< *2\|len(checkpoints) *< *2" \
  ~/CGH_Sim/src/SNW-CGH/cgh_adapters/cgh_mc_fleet_adapter_mir/\
cgh_mc_fleet_adapter_mir/read_only_fleet_driver.py
# expected: no output
```

If the buggy guard re-appears you will see `TypeError: '<' not
supported between instances of 'list' and 'int'` in
`simulation/logs/swisslog_driver.log` and `/read_only_fleet_states`
will stop publishing.

## Verification one-liners

```bash
# Branch
cd ~/CGH_Sim/src/SNW-CGH && git branch --show-current   # CGH_Simulation

# Fleets via REST
curl -s http://localhost:8000/fleets | jq 'length'                  # 3
curl -s http://localhost:8000/fleets | jq '[.[].robots|length]|add' # 9

# Doors / lifts
curl -s http://localhost:8000/doors | jq 'length'        # 29+
curl -s http://localhost:8000/lifts | jq 'length'        # 2

# ROS2
source /opt/ros/humble/setup.bash && source ~/CGH_Sim/install/setup.bash
ros2 topic list | grep -E "fleet_states|door_states|lift_states|read_only"
timeout 5 ros2 topic echo /read_only_fleet_states | grep -c "^name:"

# Swisslog driver log clean?
grep -c TypeError ~/CGH_Sim/simulation/logs/swisslog_driver.log  # expect 0
```

## Common issues

- **`/fleet_states` empty**: fleet adapter got `None` from
  `add_robot()` because `initial_position` didn't land near a
  nav-graph waypoint. Check `configs/robots/<name>.yaml` and
  `max_merge_waypoint_distance`.
- **Doors UNKNOWN on dashboard**: duplicate MQTT client id kicked
  the door adapter off the broker. The combined `all_door_adapter`
  uses a unique client id; don't run per-fleet door adapters
  alongside it.
- **First-boot scheduler race (MC-Linen ~50%)**: `stop --fleet
  mc-linen` then `start --fleet mc-linen`, or run `--fleet all` from
  scratch.
- **Stale mock PIDs after rename / crash**: `start_cgh_sim.sh stop`
  auto-sweeps stragglers (`stop_cleanup_stragglers`); manual pkill no
  longer required.
- **numpy 2.x SIGSEGV in rmf_adapter**: reinstall `numpy==1.26.4`.
- **Dashboard dispatch returns `HTTP 500 "rmf service timed out"` while
  CLI `dispatch_patrol` works**: a zombie `python3 -m api_server` from a
  previous session is holding :8000. The fresh api-server fails to bind
  (`Errno 98`) and self-shuts — GETs still work (served by the zombie)
  but the ROS2 service bridge is gone. Fix: `lsof -tiTCP:8000 -sTCP:LISTEN
  | xargs -r kill -9`, then restart the api-server. `start_api_server`
  now pre-sweeps :8000 on every launch, so this only happens if a zombie
  existed before the hardening landed.
- **OT fleet adapter dies with `KeyError: 'target_wp_map'` at startup**:
  OT adapter (`cgh_fleet_adapter_mir`) reads `target_wp_map` while MC
  lane-closure supervisor reads `target_map`. Keep BOTH keys in the OT
  fleet YAML's `lane_closures:` block, same value.
- **Swisslog read-only adapter dies with `Timeout while trying to connect
  to traffic schedule`**: default `discovery_timeout=10s` is too tight
  under `--fleet all` DDS load. `start_cgh_sim.sh` now passes
  `-p discovery_timeout:=60.0` on the swisslog `read_only` launch.

## Key files changed (simulation-side, not yet committed)

- `simulation/start_cgh_sim.sh` — main orchestrator.
- `simulation/configs/` — robots (9), fleet overlays (3), lifts (2),
  doors (combined + per-fleet), lift/door adapter configs, swisslog.
- `simulation/mock_robots/mock_mir_robot.py`
- `simulation/mock_lifts/mock_lift_plc.py`
- `simulation/mock_doors/mock_door_mqtt.py` (unique client id)
- `simulation/mock_swisslog/mock_swisslog_publisher.py`
  (`swisslog_ws_bridge.py` removed 2026-04-16 — unused)
- `simulation/docs/` — phase reports, SIMULATION_GUIDE,
  sc2-850-branch-changes, this file.

## Git state (as of handover)

```bash
cd ~/CGH_Sim/src/SNW-CGH
git branch --show-current        # CGH_Simulation
git log --oneline -5
git status --short | wc -l
```

Uncommitted sim work is expected; review with `git status --short`
before any commit. Suggested commit grouping (do NOT run without
explicit user go-ahead):

```bash
# simulation harness (bulk)
git add simulation/ .gitignore
git commit -m "sim: harness for CGH_Simulation (fleets, mocks, api, dashboard)"
```

Never force-push to `cgh/deploy` or `CGH_Simulation`.

## Known bugs & fixes log

See `simulation/docs/bugs-fixed.md` for the full list of bugs discovered
during the simulation buildout, their root causes, fixes, scopes
(sim/src), and rollback instructions.

## Escalation

- Build / ROS2 / adapter bugs: Danny (dannyduyufei@gmail.com).
- MiR hardware / MQTT conventions: CGH robotics team via Orio.
- RMF core upstream: file against `open-rmf/rmf` — but first confirm
  reproducible **without** any `src/` edits on this tree.


## Lane closure supervisors (Phase 5e, 2026-04-21)

`ros2 run cgh_mc_fleet_adapter_mir lane_closure` is now launched per
fleet by `start_cgh_sim.sh`. Each supervisor reads `rmf_fleet.lane_closures`
from the fleet YAML, subscribes to `/fleet_states`, and publishes
`LaneRequest` on `/lane_closure_requests` to auto-close congested lane
entries. All three fleets (MC-Linen, MC-CSSD, OT) have a supervisor;
start order is after the fleet adapter, stop order is before.
`stop_cleanup_stragglers` pattern list now includes `lane_closure` so
orphaned supervisors are swept on the next `stop`.

Config gotchas surfaced in Phase 5e (patched in sim configs):
- OT config used `target_wp_map`; supervisor source expects `target_map`.
  Renamed in `configs/fleet/ot_mir_sim_config.yaml`.
- MC-Linen / MC-CSSD `MC_L2_lift_lobby_right_entry` referenced
  `MC_L2_LiftLobby_Outside_Right`, which does not exist in the current
  nav graph (only `_Left`). That entry is commented out in both configs
  until the building map is updated.


## E-stop simulation (Phase 5f, 2026-04-22)

Press-and-release e-stop on any mock MiR robot. Freezes the robot in
place, sets `state_text=EmergencyStop`/`state_id=12` (which the CGH MC
fleet adapter overrides to `error` on its next poll, per
`cgh_mc_fleet_adapter_mir/robot_adapter_mir.py:315`), and holds that
state sticky across any `PUT /status` until you release it.

```bash
# One-liner: from CGH_Sim/simulation/
./scripts/simulate_estop.sh press   STERI-1
./scripts/simulate_estop.sh status  STERI-1
./scripts/simulate_estop.sh release STERI-1
```

Robots recognised: `mir001..3`, `LINDI-1`, `LINDI-2`, `STERI-1..4`.
Other robots on other ports are untouched — the state lives on the
single mock process, not shared.

Release resets the robot to `Ready`; the fleet adapter clears its
`error` override on the next poll and is free to re-dispatch a task.
The mission that was running at press-time is **aborted** (not
resumed) — realistic behaviour for a real e-stop, since an aborted
mission requires explicit replan from the task layer.

Why this diverges from TTSH: TTSH's only e-stop-like feature is
`push_out_of_lift`, which teleports the robot 2.5 m from the nearest
lift and auto-clears within ~1 s. That's a specific incident
reproduction, not a press/release primitive. See
`simulation/docs/features-added.md` for the full design rationale.


## Swisslog divert mission — `move_and_wait` hold (Phase 5g, 2026-04-22)

Mock MiR robots now honour the `move_and_wait` mission
(`move_and_wait_guid` / production MiR script
`rmf_move_to_position_until`). When the MC fleet adapter issues a
Swisslog divert via
`mir_api.go_to_known_position_and_wait(<renal or lifts waypoint>)`, the
robot drives to the waypoint and then stays in `Executing` at that
pose indefinitely — until the adapter cancels the mission via
`DELETE /mission_queue/{id}` once Swisslog clears the area.

Before this change the mock auto-completed the mission on arrival,
causing the adapter to release the robot while Swisslog was still
present. The divert feature was effectively cosmetic in sim.

Operator-facing: nothing to do. This is purely mock-side alignment
with production MiR behaviour. If you see a MiR enter `Executing` and
sit still at `MB-Renal_Entry` / `MC-Renal_Entry` / `MC-Renal_Exit`,
that is the expected divert hold.

Credit: mission GUID plumbing (`MISSIONS`, `_MISSION_ACTIONS`,
`parse_target`) contributed by Jeremiah on top of commit `a81b1dc`;
hold-forever completion added here.

Known adjacent blocker (not fixed in this phase, flagged for
follow-up): the SC2-850 TypeError in
`read_only_fleet_driver.py:392` (merged into `CGH_Simulation` via
`a81b1dc`) currently crashes the Swisslog driver on every message,
so the adapter never observes a live Swisslog robot in the renal
area. The divert path therefore cannot be end-to-end exercised
today. Fix is the 2-line guard documented in
`simulation/docs/bugs-fixed.md` and
`simulation/docs/swisslog-simulation-journey.md`.

## OT + MC lift transit unblocked (2026-05-07)

Three bugs that together blocked OT and MC robots from physically
transiting between floors are now fixed (see `bugs-fixed.md` #9, #10, #11).
Operator-facing impact:

- Dispatching an OT robot (`mir001`/`mir002`/`mir003`) to a B1
  destination now drives them through the lift via the `rmf_follow_line`
  enter_lift dock mission and localizes onto `CSSD_OT-B1` afterwards.
  Verified: dispatch to `CSSD_Sterile_Zone-1` → mir001 transitions
  `(25.16, -48.80) on map_ot_l3` → cabin centre → `(3.06, 2.45) on
  map_ot_b1`.
- Same fix applies to MC-Linen and MC-CSSD robots; LINDI/STERI lift
  dock no longer fails.
- OT/MC fleet adapters no longer crash on `open_lanes` events from the
  lane closure supervisor. Required `colcon build --packages-select
  cgh_fleet_adapter_mir cgh_mc_fleet_adapter_mir` after pulling the src/
  fix in #11.

Known follow-up: placeholder MiR-frame coords for the new mock entries
may not align with the RMF nav-graph waypoint coords on the destination
floor, occasionally surfacing as "Robot lost while trying to find a plan"
post-transit. Workaround: bump per-fleet `max_merge_waypoint_distance` in
`simulation/configs/fleet/*_sim_config.yaml` if you hit this. Not a
blocker for the dock + transit step itself.

## MC lift transit verified end-to-end (2026-05-07)

The placeholder coordinates added to the mock for the MC waypoints have
been replaced with values derived from the nav-graph RMF coords via the
fleet's `reference_coordinates` transform (B1: explicit affine; L1-L4:
4-pair lstsq). See `bugs-fixed.md` #10 (later-session update) for the
full coord table and derivation.

**Verified**:
- `dispatch_patrol -p MC_L2_LiftLobby_Outside -R LINDI-1 -F mir_mc_linen`
  reaches `MC_L2_LiftLobby_Outside` on waypoint, then returns to charger.
- Same with `-R STERI-1 -F mir_mc_cssd`.

**OT lift transit** unchanged from prior session: the line-follow dock
fires, the lift moves, the robot localizes onto B1, but the OT cabin
coords (`CSSD_B1_to_L3_Lift`, `MOT_L3_to_B1_Lift`) are still placeholders
sourced from `ot_mir_sim_config.yaml`'s `lift_pos`, so post-localize the
RMF planner reports "Robot lost". Same fix pattern (compute MiR coords
from nav-graph via OT reference_coordinates) would unblock OT, but was
out of scope this session.

## OT lift transit closed end-to-end (2026-05-07)

OT cabin centres + entry markers in the mock + `lift_pos:` in
`simulation/configs/fleet/ot_mir_sim_config.yaml` have been migrated
from the original placeholder values (sourced from the production
`lift_pos` config) to nav-graph-derived MiR coords using OT's
`reference_coordinates` 4-pair lstsq fit. See `bugs-fixed.md` #10
(OT closure update) for derivation and exact values.

**Verified**:
- `dispatch_patrol -p CSSD_Sterile_Zone-1 -R mir001 -F mir` reaches
  `CSSD_Sterile_Zone-1` on waypoint, then returns to charger via the
  lift.
- MC-Linen and MC-CSSD dispatches still complete end-to-end (regression
  check passed).

All three fleets (OT/MC-Linen/MC-CSSD) now have lift transit working
end-to-end on this branch.

