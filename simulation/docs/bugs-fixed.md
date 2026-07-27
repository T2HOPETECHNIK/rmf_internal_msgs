# Bugs Found and Fixed — CGH Simulation Buildout

Living log of every bug discovered during the CGH simulation buildout,
what it was, what fixed it, where the fix lives, and how to roll it back.

Branch context: `CGH_Simulation` (origin/cgh/deploy + 1 commit). All
`simulation/` edits are sim-side (not yet committed). All `src/` edits
are explicitly authorized, one at a time.

---

## 1. OT fleet config `target_wp_map` vs `target_map` key mismatch

**File**: `simulation/configs/fleet/ot_mir_sim_config.yaml` (sim-side)

**Root cause**: Two packages read the same `lane_closures:` block with
different key names. `cgh_fleet_adapter_mir` (OT) reads
`closure_data['target_wp_map']` at
`cgh_fleet_adapter_mir.py:250`. The MC lane-closure supervisor
(`cgh_mc_fleet_adapter_mir.lane_closure`) reads
`closure_data['target_map']`. An earlier well-meaning rename to
`target_map` broke the OT adapter with `KeyError: 'target_wp_map'` on
startup, killing the process.

**Fix**: keep **both** keys with the same value in the OT YAML:
```yaml
lane_closures:
  OT_L3_deconfliction:
    target_wp: "L3_lift_lobby"
    target_map: "CSSD_OT-L3"       # MC supervisor reads this
    target_wp_map: "CSSD_OT-L3"    # OT fleet adapter reads this
    lane_entry_wp: "L3_lift_lobby_queue"
    lane_exit_wp: "L3_lift_lobby_wait"
    robot_limit: 2
    threshold: 3.0
```

**Scope**: simulation/ only.

**Rollback**: remove the `target_wp_map` line; OT adapter will crash
again at startup.

---

## 2. Swisslog read-only adapter discovery timeout (10s → 60s)

**File**: `simulation/start_cgh_sim.sh` (sim-side)

**Root cause**: `start_swisslog_adapter()` launched
`rmf_fleet_adapter read_only` without overriding `discovery_timeout`,
which defaults to 10s. Under `--fleet all` load, DDS discovery of the
traffic schedule node doesn't complete in 10s; the adapter logs
`Timeout while trying to connect to traffic schedule` and exits.
`/read_only_fleet_states` then stops flowing; Swisslog trajectories
disappear from the dashboard.

**Fix**: add `-p discovery_timeout:=60.0` to the launch args. Other
fleet adapters already use 60s.

**Scope**: simulation/ only.

**Rollback**: delete the new `-p discovery_timeout:=60.0 \` line in
`start_swisslog_adapter()`; swisslog_fleet_adapter will race again on
heavy-load starts.

---

## 3. API server port :8000 zombie pre-sweep

**File**: `simulation/start_cgh_sim.sh` (sim-side)

**Root cause**: a stale `python3 -m api_server` from a previous session
(started April 16, still running days later as PID 505622) held :8000.
The fresh api-server failed to bind (`[Errno 98] address already in use`)
and silently shut itself down. `curl /fleets` still worked because the
zombie served cached state, but it had no ROS2 bridge, so dashboard
POSTs to `/tasks/dispatch_task` returned `HTTP 500 "rmf service timed
out"`. CLI dispatch_patrol worked because it hits ROS topics directly.

**Fix**: pre-sweep :8000 listeners inside `start_api_server()` before
launch:
```bash
local stale_pids
stale_pids=$(lsof -tiTCP:8000 -sTCP:LISTEN 2>/dev/null || true)
if [[ -n "$stale_pids" ]]; then
    log "  Sweeping stale :8000 listeners: $stale_pids"
    kill -9 $stale_pids 2>/dev/null || true
    sleep 1
fi
```

Note: `stop_cleanup_stragglers` already has `-m api_server` in its
pattern list, but the zombie predated that feature entirely and
survived every subsequent restart until now.

**Scope**: simulation/ only.

**Rollback**: remove the pre-sweep block; future zombies from pre-fix
sessions will again block bind.

---

## 4. SCAS `destination_complete` — two distinct defects

**File**: `src/smart_cart_api_server/smart_cart_api_server/controllers/destination_complete.py`
(**src/ edits — authorized**)

### 4a. Missing try/except around AlertResponse parse

**Root cause**: at the "Location N/N completed" branch (~line 122), the
handler loops through all alerts on a task, GETs
`/alerts/request/{id}/response`, and parses the body into
`AlertResponse`. If an alert has never been responded to, the
api-server returns a body without `id`,
`unix_millis_response_time`, or `response`; pydantic raises 3 validation
errors; the exception propagates out of the handler as HTTP 500. The
earlier "Robot is at final location" branch in the same file already
wraps the equivalent call in `try/except ... continue`, so this was
obvious asymmetry.

**Fix (before)**:
```python
async with session.get(urljoin(api_server, f"alerts/request/{alert_id}/response")) as response:
    alert_response_json = json.loads(await response.text())
    alert_response = AlertResponse.parse_obj(alert_response_json)
    if alert_response.response == "fail":
        ...
```

**Fix (after)**:
```python
try:
    async with session.get(urljoin(api_server, f"alerts/request/{alert_id}/response")) as response:
        alert_response_json = json.loads(await response.text())
        alert_response = AlertResponse.parse_obj(alert_response_json)
        if alert_response.response == "fail":
            ...
except Exception as e:
    print(f"Skipping alert {alert_id} with no/invalid response: {e}")
    continue
```

**Scope**: src/ edit. Exactly 11 insertions / 7 deletions in one
function of one file.

**Rollback**:
```bash
cd ~/CGH_Sim/src/smart_cart_api_server
git checkout -- smart_cart_api_server/controllers/destination_complete.py
pkill -f "smart_cart_api_server.endpoints.endpoints:app"
~/CGH_Sim/simulation/start_cgh_sim.sh start  # or restart SCAS only
```

**Verification**: `curl -X POST http://127.0.0.1:9090/destination_complete -H 'Content-Type: application/json' -d '{...}'` returns HTTP 200 (was 500).

### 4b. Wrong alert picker — `alerts[0]` lands on stale entries

**Root cause**: after 4a, the handler no longer crashes but also no
longer responds to the waiting alert, leaving the robot stuck. Trace:
`GET /alerts/requests/task/{taskId}` returns every alert ever emitted
for that `task_id`, including stale "Task completed" alerts from
previous dispatches of the same composed task. The handler then does
`alert = AlertRequest.parse_obj(alerts[0])` and dispatches on that
single alert. If `alerts[0]` is the stale "Task completed" entry,
neither of the two downstream branches
(`title == "Robot is at final location, ..."` or
`"alert" in alert.id`) matches, so **no response is posted** and the
robot's waiting alert sits unresponded — STERI-1 stays parked at the
dropoff waypoint.

**Fix**:
1. Query with `?unresponded=true` so the api-server hides alerts that
   already have responses.
2. Replace the `alerts[0]` picker with a smart scan that prefers:
   (a) an alert whose title is the final-location check,
   (b) any alert whose id begins with `alert-` (the waiting-alert
   pattern produced by the MC CSSD fleet adapter),
   falling back to `alerts[0]` only if neither is present.

```python
alert = None
fallback = AlertRequest.parse_obj(alerts[0])
for a in alerts:
    title = a.get("title", "")
    aid = a.get("id", "")
    if title == "Robot is at final location, checking if all items have been delivered":
        alert = AlertRequest.parse_obj(a)
        break
    if alert is None and isinstance(aid, str) and aid.startswith("alert-"):
        alert = AlertRequest.parse_obj(a)
if alert is None:
    alert = fallback
```

**Scope**: src/ edit, same file as 4a. +33/-9 total for 4a+4b.

**Rollback**: `git checkout --
src/smart_cart_api_server/smart_cart_api_server/controllers/destination_complete.py`

**Verification (end-to-end)**:
1. First POST `/destination_complete` (`success=true`) responds to
   `alert-STERI-1-...` → fleet adapter emits move-off → delivery marked
   complete → new alert "Robot is at final location..." published.
2. Second POST responds to the final-check alert → task releases →
   robot `status=idle`, `task_id=""`.
3. Fleet-adapter log shows `Robot [STERI-1] received move-off signal,
   delivery is complete, marking action as completed`.

---

## 5. Mock MiR `dock_and_charge` resetting position to (5, 5)

**File**: `simulation/mock_robots/mock_mir_robot.py` (sim-side)

**Root cause**: `parse_target()` looked up the mission GUID in a
`POSITIONS_BY_GUID` table. Several charger GUIDs (MC_Linen, MC_CSSD,
24V) were missing, so the lookup fell through to a default placeholder
of (5.0, 5.0). LINDI-1 teleported to (5, 5) the first time
`rmf_dock_and_charge` ran, flying across the map over walls.

**Fix**: populate all charger GUIDs with their actual RMF coordinates:
- MC_Linen_Charger_1/2: (94.229, 48.345), (94.243, 49.418)
- MC_CSSD_Charger_1..4: (26.44, 180.248), (26.459, 181.238),
  (27.1, 187.315), (28.27, 187.334)
- 24V_Charger_1..3: (35.996, -7.851), (34.747, -7.366),
  (32.457, -7.231)

**Scope**: simulation/ only.

**Rollback**: revert POSITIONS table in `mock_mir_robot.py`.

---

## 6. Mock Swisslog publishing full path instead of 2-checkpoint window

**File**: `simulation/mock_swisslog/mock_swisslog_publisher.py` (sim-side)

**Root cause**: early version emitted every checkpoint in the loaded
path JSON on every frame. Dashboard rendered trajectories covering
every lane the AGV would ever visit. MiR planner saw all those lanes
as occupied and blocked its own routing.

**Fix**: maintain a per-robot `queue`, always publish the 2 next
checkpoints (`queue[:2]`), pop the head when the robot is within
`ARRIVE_DIST=0.5 m`, guard that cp0 is always at least
`MIN_CP0_DIST=0.3 m` from the pose (avoids zero-length segments that
made the renderer flicker).

**Scope**: simulation/ only.

**Rollback**: revert the queue logic to dumping `cps` directly.

---

## 7. SC2-850 branch introduces TypeError in `read_only_fleet_driver.py`

**File**: `src/SNW-CGH/cgh_adapters/cgh_mc_fleet_adapter_mir/cgh_mc_fleet_adapter_mir/read_only_fleet_driver.py`
on branch **`SC2-850-Add-in-listener-and-logic-to-robot-adapter`** ONLY.

**Root cause**: SC2-850 adds (around line 392):
```python
if checkpoints < 2:
    checkpoints = [current_pose]
```
`checkpoints` is a list; comparing list to int raises
`TypeError: '<' not supported between instances of 'list' and 'int'`,
which kills the paho-mqtt handler thread on the first message.
Process stays alive but produces zero `/fleet_states` output →
Swisslog trajectory visualization silently breaks.

**Status on `CGH_Simulation`**: **not present**. CGH_Simulation has
the original driver (no such guard). Verified by grep + live pipeline
test (46 messages/10s, zero TypeErrors).

**Action required for SC2-850 owner before merge**:
```python
# BUG
if checkpoints < 2:
# FIX
if len(checkpoints) < 2:
```

**Scope**: src/ edit needed **only if SC2-850 is merged**. No fix
required on CGH_Simulation.

**Rollback**: revert the len() change if somehow introduced.

---

## 9. OT lift entry desync — trajectory vs actual position diverged at lift — **FIXED 2026-05-07**

**Symptom**: On the OT side, when an OT MiR (mir001/2/3) navigated through
`L3_lift_lobby` toward `MOT_L3_to_B1_Lift` (or B1 -> `CSSD_B1_to_L3_Lift`),
the dashboard trajectory drew the robot moving INTO the lift cabin
correctly, but the rendered icon drifted AWAY toward the wall. MC fleets
unaffected.

**Root cause**: An uncommitted edit to
`cgh_maps/maps/cgh/cgh_deploy.building.yaml` had stripped the `dock_name`
JSON from both OT lift waypoints:

```diff
- - [1506.203, 1236.8, 0, CSSD_B1_to_L3_Lift, {dock_name: [1, "{...rmf_follow_line / enter_lift JSON...}"], lift_cabin: [1, cgh-mb-romi-lf001], mutex: [1, lift_entry_exit]}]
+ - [1506.203, 1236.8, 0, CSSD_B1_to_L3_Lift, {dock_name: [1, ""], lift_cabin: [1, cgh-mb-romi-lf001], mutex: [1, lift_entry_exit]}]
```

(same on `MOT_L3_to_B1_Lift`). All MC lift waypoints kept their dock_name --
hence MC fleets were unaffected.

OT adapter at
`cgh_adapters/cgh_fleet_adapter_mir/.../robot_adapter_mir.py:687` keys off
`dock_json.get('dock_name') == 'enter_lift'` to set `lift_entry_exit=True`
and dispatch the `rmf_follow_line` mission. With `dock_name: ""`,
`destination.dock` is None and the adapter falls into the
`destination.inside_lift` branch which sends the robot to a MiR-frame
known position via `request_go_to_known_position`. RMF still routes the
plan through the lift entry waypoint (trajectory is correct), but the
robot is told to navigate to a MiR coordinate that doesn't follow the
guide-line into the cabin -- hence trajectory and rendered position
diverge.

**Fix**: `git checkout -- cgh_maps/maps/cgh/cgh_deploy.building.yaml` to
restore the dock_name JSON, then
`colcon build --symlink-install --packages-select cgh_maps
--allow-overriding rmf_building_map_msgs rmf_door_msgs rmf_lift_msgs` to
regenerate `nav_graphs/0.yaml`. The nav graph is a build artefact derived
from the building yaml, NOT a symlink -- restoring the building yaml alone
is not enough.

**Verification (2026-05-07)**:

```
$ dispatch_patrol -p CSSD_Sterile_Zone-1 -R mir001 -F mir
# (destination on B1, requires lift transit from L3)

$ grep -E "enter the lift|rmf_follow_line" simulation/logs/ot_fleet_adapter.log
[mir001] received navigation command to enter the lift via docking mission.
Requesting [rmf_follow_line] mission for [mir001].
Requested dock mission for [mir001]: {'description':
  {'start_waypoint': 'Lift_L3_to_B1_Stop',
   'end_waypoint': 'MOT_L3_to_B1_Lift'},
  'mission_name': 'rmf_follow_line', 'dock_name': 'enter_lift'}
```

Lift session granted (`mock_lift_ot_lf001.log` shows `Control ACQUIRED by
mir/mir001 -> AGV mode` then `Arrived at CSSD_OT-L3`). All 3 fleets
publishing on `/fleet_states`: `mir`, `mir_mc_linen`, `mir_mc_cssd` --
MC fleets unaffected by the rebuild.

**Lesson**: nav_graphs are generated from the building yaml at `cgh_maps`
build time. Editing the building yaml alone is insufficient -- without
`colcon build --packages-select cgh_maps`, fleet adapters keep reading
the stale generated nav graph. The building yaml's install-side path
is a symlink so it appears to update; `nav_graphs/N.yaml` is not.

---

## 10. OT/MC lift dock cascade — silent-no-movement and missing start_waypoints in mock — **FIXED 2026-05-07**

**Symptom**: After bug #9, the OT adapter dispatched the
`rmf_follow_line` enter_lift dock mission correctly, but the robot
**did not physically move** into the lift cabin. The dock mission was
queued on the mock and immediately marked `Done`; meanwhile mir001
stayed at L3_Lift_Entry. The OT adapter then perma-rejected every
RMF replan with "received new navigation command while
entering/exiting the lift, ignoring command" because the
MissionHandle had `lift_entry_exit=True / do_not_cancel=True`. End
result: dashboard showed "standby", task never progressed.

The same path was latent on the MC fleet (LINDI-1, STERI-1..4) -- it
just had not been exercised.

**Root causes (three layered, all sim-side)**:

1. **Mock missing start_waypoints**. `cgh_deploy.building.yaml`
   enter_lift dock JSONs reference start markers
   (`B1_Lift_Entry`, `Lift_L3_to_B1_Stop`, `MC_B1_Lift_Entry`,
   `MC_L1_Lift_Entry`, `MC_L2_Lift_Entry`, plus the non-lift
   localize markers `MC_L4_Door_3_Entry_Linen`,
   `2E_Localise_point_2`). These are MiR-side positions, registered
   on the production MiR via the web UI -- not RMF nav-graph
   waypoints. The mock had none of them, so
   `cgh_fleet_adapter_mir/mir_api.py:299 dock()` tripped its
   `assert start_wp is not None`, retried 10 times, gave up. Empty
   `str(AssertionError())` made the failure logs unhelpful
   ("Failed to request robot to dock to destination: . Retrying...").

2. **type_id filter dropped existing entry positions**. The few
   pre-existing `_Lift_Entry`-style entries (`CSSD_L3_to_B1_Lift`,
   `MOT_B1_to_L3_Lift`, `MC_L1_Lift_Entry`, `MC_L2_Lift_Entry`) used
   `type_id=11`. `mir_api.update_known_positions` allow-lists
   `{ROBOT=0, SHELF=5, CHARGING_STATION=7, CHARGING_STATION_ENTRY=8,
   LIFT=25, LIFT_ENTRY=26}` -- type 11 is silently dropped, so even
   if production yaml referenced one of these, the dock assertion
   still fired.

3. **parse_target hard-coded mission_ids; rmf_follow_line gets a
   dynamic UUID**. Once the assertion was past, the mock queued the
   `rmf_follow_line` mission. But `parse_target` matched only on
   compile-time guids (`rmf_move_to_position_guid`,
   `move_and_wait_guid`, etc.) -- it had no branch for
   `rmf_follow_line`. The mock therefore treated the dock as a
   no-op move, immediately marked it `Done`, and the robot never
   relocated to the lift cabin. The fleet adapter, having issued
   the dock and seen success, locked the MissionHandle into
   `lift_entry_exit=True / do_not_cancel=True`, perma-rejecting all
   subsequent navigate calls.

**Fixes (all in `simulation/mock_robots/mock_mir_robot.py`)**:

```python
# After existing _add_pos block, add:
_add_pos("B1_Lift_Entry",            26, "CGH MOT Basement 1", 3.013, 2.466)
_add_pos("Lift_L3_to_B1_Stop",       26, "CGH MOT Level 3",   49.062, 95.853)
_add_pos("MC_B1_Lift_Entry",         26, "CGH MC Basement 1", 10.0,  5.0)
_add_pos("MC_L1_Lift_Entry",         26, "CGH MC Level 1",    19.8,  3.05)
_add_pos("MC_L2_Lift_Entry",         26, "CGH MC Level 2",    54.5,  8.4)
_add_pos("MC_L4_Door_3_Entry_Linen", 26, "CGH MC Level 4",    41.5, 45.36)
_add_pos("2E_Localise_point_2",      26, "CGH MC Level 2",    50.0, 10.0)
```

`type_id=26` (LIFT_ENTRY) is required for the adapter's
`update_known_positions` filter to keep them. Coords are
placeholders; the dock() assertion only checks existence and the
mock movement is driven by `end_waypoint`, not start_waypoint.

In `parse_target()`, after the existing
`elif mid in ("rmf_move_to_position_guid", ...)`: branch:

```python
# rmf_follow_line / enter_lift -- mission GUID is assigned dynamically
# at startup (POST /missions), so match by name. Both OT and MC
# adapters use this for lift entry. Routes the robot to the
# end_waypoint position (the lift cabin).
elif MISSIONS_BY_GUID.get(mid, {}).get("name") == "rmf_follow_line":
    for p in params:
        inp = p.get("input_name", p.get("id", ""))
        if inp == "end_waypoint":
            pos = self.get_position_by_guid(p.get("value", ""))
            if pos:
                return {
                    "x": pos["pos_x"], "y": pos["pos_y"],
                    "orientation": pos.get("orientation", 0.0),
                    "map_guid": pos.get("map_id"),
                }
```

Match by **name** (not UUID) so the branch survives across mock
restarts where `rmf_follow_line` gets a fresh guid each time.

**Verification (2026-05-07)**:

- OT (`mir001` to `CSSD_Sterile_Zone-1`):
  ```
  [mir001] received navigation command to enter the lift via docking mission.
  Requesting [rmf_follow_line] mission for [mir001].
  Requested dock mission for [mir001]: {'description':
    {'start_waypoint': 'Lift_L3_to_B1_Stop', 'end_waypoint': 'MOT_L3_to_B1_Lift'},
    'mission_name': 'rmf_follow_line', 'dock_name': 'enter_lift'}
  [PLC:cgh-mb-romi-lf001] Arrived at CSSD_OT-L3
  [PLC:cgh-mb-romi-lf001] Arrived at CSSD_OT-B1
  [mir001] requesting to localize to CSSD_OT-B1
  ```
  Mock pos transitioned `(25.16, -48.80) on map_ot_l3` →
  `(49.06, 95.85) cabin centre on map_ot_l3` →
  `(3.06, 2.45) cabin centre on map_ot_b1`. Lift transit
  end-to-end. No retry loop, no silent-Done.

- MC (`LINDI-1` to `MC_L2_LiftLobby_Outside`): MC-Linen adapter
  hit the same enter_lift code path with no `Failed to request
  robot to dock to destination` and no assertion errors. LINDI-1
  navigated through the MC B1 hallway, requested the MC lift
  session, and was detected by `robot_in_lift` at `MC_B1_Lift`
  cabin centre. Confirms the same fix unblocks MC's identical
  cascade.

- All 3 fleet adapters survived for 20+ minutes after dispatch
  without crashing (a regression check; pre-fix the OT adapter
  would have crashed by now -- see bug #11).

**Cross-fleet impact note**: the parse_target extension matches on
mission name, so it benefits OT (`cgh_fleet_adapter_mir`), MC-Linen
and MC-CSSD (`cgh_mc_fleet_adapter_mir`), and the read-only Swisslog
driver, all of which use `rmf_follow_line` for line-follow segments.

**Lesson**: Mock parser dispatch by hard-coded guid is brittle when
the adapter creates new missions at runtime. Match by mission *name*
via `MISSIONS_BY_GUID`. Also: silent assertions are evil when the
caller catches `Exception` and stringifies the error -- prefer
typed exceptions with messages in any future mock additions.

**Out of scope but flagged for follow-up**: the placeholder
coordinates I gave for the new MC entries `(10.0, 5.0)` etc.
do not correspond to the production MiR coordinates of those
markers. After lift transit, RMF's nav-graph waypoint coord and
the mock's reported MiR coord may not align within
`max_merge_waypoint_distance`, leading to "Robot lost while trying
to find a plan" on the destination floor. This is the same class
of issue Phase 5c documented for LINDI/STERI charger spawn and is
fixable with either tighter placeholder coords or per-fleet
`max_merge_*` bumps -- not in this task's scope.

---

**Update 2026-05-07 (later session)**: The placeholder coords I
used for the new MC entries (`(10.0, 5.0)` etc.) and the long-standing
placeholder coords for the MC cabin centres (`MC_B1_Lift`, `MC_L2_Lift`
etc.) caused MC end-to-end transit to fail downstream: the rmf_localize
mission teleports the robot to the registered cabin coord, but the
RMF planner expects it at the nav-graph waypoint coord (computed from
the building yaml pixel coord through the per-level scale). The
mismatch (5-130 m) blew through `max_merge_waypoint_distance`, so
the planner replanned, abandoned the patrol, and bounced the robot
back to its charger via `finishing_request`.

**Fix**: replace placeholders in `mock_mir_robot.py` with MiR coords
derived from the nav-graph RMF coords through the **inverse
reference_coordinates transform**:
- `CSSD_MC-B1` uses an explicit affine
  `mir = translation + scale * R(rotation) * rmf` so the inverse is
  closed-form.
- `CSSD_MC-L1..L4` are 4-pair `rmf <-> mir` reference lists; fit an
  affine `mir = A @ rmf + b` via numpy lstsq (residuals < 0.1 m on
  L1/L2/L4, L3 not used here).

After this round the values are:
```python
# Cabin centres (type 25, LIFT)
_add_pos("MC_B1_Lift",                  25, "CGH MC Basement 1", 144.073,  3.138)
_add_pos("MC_L1_Lift",                  25, "CGH MC Level 1",     23.562,  2.801)
_add_pos("MC_L2_Lift",                  25, "CGH MC Level 2",     62.177,  2.802)
_add_pos("MC_L3_Lift",                  25, "CGH MC Level 3",     84.711,  2.679)
_add_pos("MC_L4_Lift",                  25, "CGH MC Level 4",     67.243,  2.692)
# Lift entry markers (type 26, LIFT_ENTRY)
_add_pos("MC_B1_Lift_Entry",            26, "CGH MC Basement 1", 140.118,  2.869)
_add_pos("MC_L1_Lift_Entry",            26, "CGH MC Level 1",     19.741,  3.064)
_add_pos("MC_L2_Lift_Entry",            26, "CGH MC Level 2",     58.442,  2.787)
_add_pos("MC_L4_Door_3_Entry_Linen",    26, "CGH MC Level 4",     41.398, 27.134)
_add_pos("2E_Localise_point_2",         26, "CGH MC Level 2",     14.136, 21.672)
```

**End-to-end verification (2026-05-07)**:
- `dispatch_patrol -p MC_L2_LiftLobby_Outside -R LINDI-1 -F mir_mc_linen`:
  LINDI-1 drove from `MC_Linen_Charger_1` (B1) → MC_B1_Lift_Entry →
  cabin → lift transit B1->L2 → localized to L2 at MiR `(62.07,2.80)` =
  `MC_L2_Lift` real coord → MC_L2_Lift_Exit → MC_L2_LiftLobby →
  **MC_L2_LiftLobby_Outside (on waypoint)**. Task completed; per
  `finishing_request: charge` LINDI-1 then took the lift back to B1
  and re-docked at MC_Linen_Charger_1.
- Same dispatch with `-R STERI-1 -F mir_mc_cssd`: STERI-1 transited
  CSSD area mutex sequence on B1, entered the lift, localized to L2,
  reached `MC_L2_LiftLobby_Outside`, then returned to charger.
- All 3 fleet adapters (OT, MC-Linen, MC-CSSD) survived the full
  end-to-end run with 0 crashes (closed_lanes.discard from bug #11
  still holding).

**Cross-fleet impact**: parse_target's `rmf_follow_line` branch +
type-26 LIFT_ENTRY allow-list applies to OT, MC-Linen, MC-CSSD, and
the read-only Swisslog driver -- one mock file, one parser, all
fleets. The OT cabin coords (`CSSD_B1_to_L3_Lift`,
`MOT_L3_to_B1_Lift`) are still the original placeholder values
sourced from `lift_pos:` in `ot_mir_sim_config.yaml`; OT lift transit
+ localize succeed, but post-localize OT navigation hits "Robot lost
while trying to find a plan" for the same RMF/MiR-frame placeholder
mismatch. Out of scope for this round; flagged for follow-up.



**Update 2026-05-07 (OT closure)**: The same nav-graph-derived MiR
coord transform extended to OT. The OT cabin centres
(`CSSD_B1_to_L3_Lift`, `MOT_L3_to_B1_Lift`) and the formerly type-11
"entry" siblings (`CSSD_L3_to_B1_Lift`, `MOT_B1_to_L3_Lift`) were
also placeholders sourced from `ot_mir_sim_config.yaml`'s `lift_pos:`.
Those values caused the same post-localize "robot lost" the MC fleets
saw before this round.

Coords (computed via OT B1/L3 reference_coordinates inverse;
4-pair lstsq, residuals < 0.13 m):
```python
_add_pos("CSSD_B1_to_L3_Lift", 25, "CGH MOT Basement 1", 133.291, -11.511)
_add_pos("CSSD_L3_to_B1_Lift", 26, "CGH MOT Basement 1", 133.291, -11.511)
_add_pos("MOT_L3_to_B1_Lift",  25, "CGH MOT Level 3",     31.122, -50.452)
_add_pos("MOT_B1_to_L3_Lift",  26, "CGH MOT Level 3",     31.122, -50.452)
_add_pos("B1_Lift_Entry",       26, "CGH MOT Basement 1", 133.291, -11.511)
_add_pos("Lift_L3_to_B1_Stop",  26, "CGH MOT Level 3",     31.122, -50.452)
```
Note `CSSD_L3_to_B1_Lift` and `MOT_B1_to_L3_Lift` switched from
type-11 (silently dropped by the adapter's
`update_known_positions` allow-list) to type-26 (LIFT_ENTRY) so the
OT adapter's orientation-keyed `get_localize_position` finds them.

Also updated `simulation/configs/fleet/ot_mir_sim_config.yaml`:
```diff
   CSSD_OT-B1:
     name: "CSSD_B1_to_L3_Lift"
-    lift_pos: [3.013, 2.466]
+    lift_pos: [133.291, -11.511]
   CSSD_OT-L3:
     name: "MOT_L3_to_B1_Lift"
-    lift_pos: [49.062, 95.853]
+    lift_pos: [31.122, -50.452]
```
The OT adapter's `robot_in_lift()` keys off this `lift_pos` (not the
mock's known_positions when `lift_pos` is set), so it had to track
the new mock cabin coord.

**OT end-to-end verification (2026-05-07)**:
`dispatch_patrol -p CSSD_Sterile_Zone-1 -R mir001 -F mir`:
mir001 transitioned charger -> L3 hallway -> L3_Lift_Entry -> cabin
-> lift transit L3->B1 -> localized to B1 at MiR `(133.29, -11.51)`
-> CSSD_B1_to_L3_Lift waypoint -> B1_Lift_Exit -> ... ->
**`-- CSSD_OT-B1 < 193.626 -45.8716> [CSSD_Sterile_Zone-1]
| on waypoint`** -> CSSD_Sterile_Zone-1_Pickup -> task complete
-> per `finishing_request: charge` returned to L3 charger via lift.

**MC regression (same session, after OT change)**: LINDI-1 and
STERI-1 dispatched to MC_L2_LiftLobby_Outside both completed:
LINDI-1 logged the same `[MC_L2_LiftLobby_Outside] | on waypoint`
arrival; STERI-1 progressed through the L2 destination phase and
then released the lift twice (to L2, then back to B1 charger). MC
end-to-end intact.

All 3 fleet adapters (OT, MC-Linen, MC-CSSD) survived the run with
no crashes; `closed_lanes.discard` from bug #11 holds. 34 RUNNING /
1 DEAD (the 1 DEAD is `rmf_visualization` schedule_visualizer SIGSEGV
- a pre-existing flaky issue documented in earlier sessions, not
caused by this change set).

This closes the lift-transit work across all 3 fleets.


## 11. Lane closure `closed_lanes.remove` KeyError race -- **FIXED 2026-05-07**

**Symptom**: OT fleet adapter intermittently crashed mid-task with
```
File "cgh_fleet_adapter_mir.py", line 195, in lane_request_cb
    closed_lanes.remove(lane_idx)
KeyError: 236
```
followed by `RuntimeError: cannot schedule new futures after
shutdown` and segfault. After the crash all OT robots stalled at
"standby"; sometimes the lane_closure supervisor's first
`open_lanes` event after startup fired the bug.

**Root cause**: `lane_request_cb` handles RMF `lane_request`
messages. For each idx in `msg.open_lanes`, it called
`closed_lanes.remove(idx)`. `set.remove(x)` raises `KeyError` if
`x` is not in the set; the supervisor publishes open_lanes for
indices that the adapter never registered as closed (warm-start
race: supervisor came up first and caught up its closure state
before this adapter subscribed). Same bug existed verbatim in the
MC adapter.

**Fix**: `set.remove(x)` → `set.discard(x)` (no-op on missing
keys).

```diff
-            closed_lanes.remove(lane_idx)
+            closed_lanes.discard(lane_idx)
```

**Files (src/, both lines):**
- `cgh_adapters/cgh_fleet_adapter_mir/cgh_fleet_adapter_mir/cgh_fleet_adapter_mir.py:195`
- `cgh_adapters/cgh_mc_fleet_adapter_mir/cgh_mc_fleet_adapter_mir/cgh_mc_fleet_adapter_mir.py:209`

**Rebuild**:
```
colcon build --symlink-install --packages-select \
  cgh_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
  --allow-overriding rmf_building_map_msgs rmf_door_msgs rmf_lift_msgs
```

**Rollback** (if regression observed): revert the two lines back to
`.remove(lane_idx)`. Set semantics are otherwise identical -- this
is a pure error-handling change.

**Verification**: After fix, OT adapter ran through full lift
transit dispatch + 20 minutes of idle without crashing. Pre-fix the
adapter would crash on the first `open_lanes` event from the
supervisor. MC adapter has the same fix applied; no MC crash
observed in this session either.

**Lesson**: When subscribing to RMF events that imply a set diff
(`closed_lanes`, `mutex_groups_locked`, etc.), the local view can
be momentarily out of sync with the publisher. `discard` /
`pop(default)` / `setdefault` over `remove` / `pop()` -- always.

---

## 8. Dashboard node 22 needs `--openssl-legacy-provider`

**File**: `simulation/start_cgh_sim.sh` (sim-side)

**Root cause**: rmf-web dashboard uses webpack 4 via
`react-scripts@4.x`. On Node 22 this triggers OpenSSL 3 errors
("error:0308010C:digital envelope routines::unsupported") during
`pnpm start` unless the process is told to use the legacy OpenSSL
provider.

**Fix**: `start_dashboard()` sets
`NODE_OPTIONS=--openssl-legacy-provider` before launching
`react-scripts start`.

**Scope**: simulation/ only.

**Rollback**: remove the export; dashboard will fail to build on any
host running Node ≥ 17.

---

## Fix matrix

| # | Bug | File | src/ or sim/ | Branch |
|---|---|---|---|---|
| 1 | OT `target_wp_map` mismatch | `simulation/configs/fleet/ot_mir_sim_config.yaml` | sim | CGH_Simulation |
| 2 | Swisslog discovery_timeout 10→60 | `simulation/start_cgh_sim.sh` | sim | CGH_Simulation |
| 3 | api-server :8000 zombie pre-sweep | `simulation/start_cgh_sim.sh` | sim | CGH_Simulation |
| 4 | SCAS `destination_complete` try/except | `src/smart_cart_api_server/.../destination_complete.py` | **src** | CGH_Simulation (SCAS repo is separate) |
| 5 | Mock MiR (5,5) teleport | `simulation/mock_robots/mock_mir_robot.py` | sim | CGH_Simulation |
| 6 | Swisslog 2-checkpoint window | `simulation/mock_swisslog/mock_swisslog_publisher.py` | sim | CGH_Simulation |
| 7 | SC2-850 driver TypeError | `src/SNW-CGH/.../read_only_fleet_driver.py` | src (on SC2-850 only) | SC2-850 |
| 8 | Dashboard Node 22 OpenSSL flag | `simulation/start_cgh_sim.sh` | sim | CGH_Simulation |
| 9 | OT lift entry desync (dock_name stripped) | `cgh_maps/maps/cgh/cgh_deploy.building.yaml` | src (revert) | CGH_Simulation -- **FIXED 2026-05-07** |
| 10 | OT/MC dock cascade (start_waypoints + parse_target) | `simulation/mock_robots/mock_mir_robot.py` | sim | CGH_Simulation -- **FIXED 2026-05-07** |
| 11 | `closed_lanes.remove` KeyError race | `cgh_adapters/cgh_{,mc_}fleet_adapter_mir/.../cgh_{,mc_}fleet_adapter_mir.py` | src | CGH_Simulation -- **FIXED 2026-05-07** |

---

## Meta: lessons

- **"Topic exists" ≠ "messages flowing"**. Count messages
  (`timeout 10 ros2 topic echo /topic | grep -c ^name:`) before
  declaring a pipeline healthy. Bugs 2 and 7 both hid behind
  topic/process presence.
- **Know which branch you're on.** Bug 7 was almost fixed on the wrong
  branch; it only exists on SC2-850.
- **Stop sweep is idempotent, not retroactive.** Bug 3 was a
  pre-feature zombie that no stop cycle could have removed.
