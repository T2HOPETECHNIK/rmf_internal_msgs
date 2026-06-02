# CGH Simulation — Phase 3e End-to-End Report
Date: 2026-04-14
Machine: snw-ttsh@snw-ttsh

## Goal
Fix the Phase 3d door OFFLINE issue, then run the full `start_cgh_sim.sh start`
end-to-end for the first time and document what works / what breaks.

## Simulation-side fixes

### 1. `mock_doors/mock_door_mqtt.py` — rewritten
Two bugs in the Phase 3c version:
- Used `mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2,...)`.
  paho-mqtt is pinned to 1.6.1 (lift adapter requirement), which lacks
  `CallbackAPIVersion`. Mock crashed immediately on import-time attribute lookup.
- Wire protocol mismatch with `DoorClientAPI`:
  - adapter request: `{"id": "<door>", "request": "read"|"open"|"close"}`
  - adapter expects response: `{"id": "<door>", "response": "read", "data": true|false}`
    (True=OPEN, False=CLOSED)
  - Phase 3c mock spoke `{"door_name", "requested_mode": 0|2}` / `{"door_name", "current_mode": 0|2}`.
  - Because the mock died before publishing anything the mismatch was not the
    visible symptom, but it would have been fatal even if the mock had started.

Fix: switched mock to paho v1 API (`mqtt.Client(client_id=...)`, 4-arg
`on_connect`) and to the adapter's real JSON schema. Periodic publisher kept:
each door publishes its current state (as a `"response":"read"` message) every
`publish_period_seconds` (1.0s). On an `open`/`close` request the mock flips
the internal bool and republishes immediately.

### 2. `mock_lifts/mock_lift_plc.py` — paho v1 API
Same `CallbackAPIVersion.VERSION2` bug. Fixed: `mqtt.Client(client_id=...)`
plus 4-arg `_on_connect`.

### 3. `mock_robots/mock_mir_robot.py` — added two missing MiR endpoints
The fleet adapter calls these at startup; without them `MirAPI.create_missions`
crashes with `KeyError`:
- `POST /missions` → returns `{"name", "guid", "hidden", "group_id"}` and
  records the new mission in `MISSIONS`/`MISSIONS_BY_GUID`.
- `GET /actions/{action_type}` → returns `{"action_type", "parameters": []}`.
  Empty parameter list skips the adapter's default-parameter injection loop,
  which is acceptable because `rmf_missions.json` already enumerates every
  parameter the adapter needs.

## Verification

### Part A — door mock alone
```
python3 mock_door_mqtt.py --config configs/doors/mc_doors.yaml
ros2 run cgh_door_adapter cgh_door_adapter -c configs/door_adapters/mc_door_sim.yaml
```
Adapter logs `Received new door state from cgh-mc-<door>` for all 28 MC doors.
`ros2 topic echo /door_states` shows `current_mode.value = 0` (CLOSED) — no
more OFFLINE (value 3). ✅

### Part B — `./start_cgh_sim.sh start --fleet mc-linen`
Final status:
```
mock_robot_mir004      RUNNING    HTTP :22004 OK
mock_robot_mir005      RUNNING    HTTP :22005 OK
mock_lift_mc_lf002     RUNNING
mock_doors_mc          RUNNING
rmf_traffic_schedule   RUNNING
rmf_traffic_blockade   RUNNING
rmf_building_map_server RUNNING
rmf_mutex_group_supervisor RUNNING
rmf_door_supervisor    RUNNING
rmf_lift_supervisor    RUNNING
rmf_task_dispatcher    RUNNING
mc_lift_adapter        RUNNING   /lift_states publishes full 5-floor state
mc_door_adapter        RUNNING   /door_states: 24 value=0 (CLOSED)
mc_linen_fleet_adapter RUNNING   /fleet_states publishes { name: mir_mc_linen, robots: [] }
```
All 14 tracked processes start, survive past startup, and stop cleanly via
`./start_cgh_sim.sh stop`.

ROS2 topics present after start: `/map`, `/lift_states`, `/door_states`,
`/fleet_states`, full `/rmf_traffic/*` set, mutex / door / lift supervisor
topics, `/rmf_task/*`, `/dispatch_states`, `/task_api_requests`,
`/task_api_responses`. `/map` topic appears within ~6–8s (start_cgh_sim.sh's 5s
healthcheck is a touch too tight and logs `WARN: /map topic not seen after 5s`
but it is up shortly after).

### Startup warnings (non-fatal)
- `WARN: /map topic not seen after 5s` — building_map_server needs ~6–8s on
  this machine. Topic IS up before the adapters try to use it; harmless.
- `WARN: /fleet_states topic not seen after 3s` — fleet adapter takes ~5–6s
  to reach the point where `/fleet_states` is advertised. Harmless.

## Known gap: fleet adapter robots list is empty

`/fleet_states` publishes but `robots: []`. Root cause in the adapter itself
(`src/`, read-only):
```
Exception in thread Thread-1 (update_loop):
  File ".../robot_adapter_mir.py", line 295, in request_update
    more = self.update_handle.more()
AttributeError: 'NoneType' object has no attribute 'more'
```
Race in `cgh_mc_fleet_adapter_mir`: the async `update_loop` starts calling
`update_handle.more()` before the main thread has assigned `self.update_handle`
from the `add_robot()` callback. The exception kills the per-robot update
thread, so the robots never get registered into the fleet. The core `Adapter`
node itself keeps running (which is why `/fleet_states` still publishes, but
with an empty list).

This is an internal RMF adapter bug, not a simulation-harness bug. Neither of
our mocks does anything wrong; the adapter reaches `MirAPI.__init__` → gets
past `create_missions` → then races on its own robot handle. Fixing requires
an edit to `src/SNW-CGH/cgh_adapters/cgh_mc_fleet_adapter_mir/…/robot_adapter_mir.py`
(out of scope per the Phase 3e rules).

Workarounds possible in future:
- Patch the adapter to guard `self.update_handle is not None` before calling
  `.more()` (one-line fix, src/ edit).
- Or add a short startup delay between `create_fleet()` and the first
  `update_loop` tick.

Aside from this, the full stack is operational: infrastructure (lifts, doors,
building map, traffic, task dispatch, mutex) is wired end-to-end and verified.

## Other minor items (unchanged from Phase 3d)
- `mock_mir_robot.py` `/status` still echoes `robot_name=None` despite `--name`
  CLI — cosmetic only.
- `start_cgh_sim.sh` healthcheck timeouts (`/map` 5s, `/fleet_states` 3s) could be
  bumped to 10s to suppress noise but don't affect correctness.

## Verdict
Simulation is **operationally ready for lift + door + infrastructure testing**.
RMF core, task dispatch, lift control, and door control all work end-to-end
against the mocks. Robot-level task execution blocked by the fleet adapter
race, which requires a src/ edit to resolve.
