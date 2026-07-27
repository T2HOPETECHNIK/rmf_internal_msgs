# Swisslog Simulation Journey

Factual record of how CGH simulates Swisslog AGVs. Approximately a 10-minute read.
For quick-start instructions, see `HANDOVER.md`.

---

## 1. Overview

- Swisslog AGVs are hospital logistics AGVs from OTSAW.
- Role in CGH: **read-only observation** for traffic deconfliction with MiR robots.
- RMF never commands them; they are externally controlled by the Swisslog system.
- Why simulate: so MiR fleet adapters deconflict against AGV traffic on shared
  corridors, lifts, and doors.
- Final state: 2 AGVs moving autonomously along recorded paths, trajectory-only
  visualization on the dashboard, hidden from `/fleets` (robot icons suppressed).

---

## 2. Production Architecture

End-to-end chain used in the real CGH deployment:

```
Swisslog controller
  -> UDP JSON
  -> swisslog_mqtt_server.py
  -> MQTT  (topic: orio/read_only_state,
            broker: localhost:1883,
            auth: orio / oriopw)
  -> read_only_fleet_driver  (inside cgh_mc_fleet_adapter_mir;
                              applies mm -> m transform)
  -> /fleet_states
  -> rmf_fleet_adapter  (control_type = read_only)
  -> traffic schedule
```

Two zones are modeled in production:

- **MB** (port 11301)
- **IB** (port 11300)

Id filter substring on the driver side: `cgh-romi-swisslog-MB`. Only ids
containing this substring are accepted; everything else is dropped upstream
of the schedule.

---

## 3. Official Gazebo-based Sim (`cgh_sim_ws`)

The upstream-blessed simulation path:

```
Gazebo Ignition Fortress
  -> slotcar.cpp plugins
  -> /robot_state topic per tick
  -> rmf_demos_fleet_adapter / fleet_manager  (FastAPI on :2205)
  -> read_only_publisher polls HTTP /status
  -> MQTT
  -> same downstream as production
```

Requires Gazebo. The rest of the chain below the publisher is identical to
production, which is the point: you swap out the physical AGV for a simulated
one and leave everything else intact.

---

## 4. Our Lightweight Mock Approach

`mock_swisslog_publisher.py` is a pure-Python substitute for the Gazebo
stack above.

- Reads `read_only_path_multi_agv.json` (recorded checkpoint paths).
- Maintains a per-robot checkpoint queue.
- Interpolates position at 0.5 m/s between checkpoints.
- Publishes MQTT messages at 5 Hz on `orio/read_only_state`.
- Event-driven advancement: pops the current checkpoint once distance-to-next
  is < 0.5 m; always keeps at least 2 checkpoints ahead queued.

Downstream is identical to production. The only ROS-graph change is a topic
remap, `/fleet_states` -> `/read_only_fleet_states`, so that the Swisslog
read-only fleet does not land in the same topic as the MiR fleets (which is
what makes it disappear from `/fleets` while remaining on the traffic schedule
and dashboard trajectory view).

Roughly 300 LOC total.

**Why architecturally correct**: Swisslog is observation-only. There are no
navigate commands to honor, no physics to enforce beyond "where is it right
now?". Python interpolation along recorded paths is as valid as Gazebo physics
for the observation use-case.

---

## 5. The Journey — 8 Rounds

- **Round 1 — Naive mock.** Static positions only. Robots looked parked.
  Added interpolation to get motion.
- **Round 2 — All checkpoints published.** Entire path dumped every tick.
  Fixed with a 2-checkpoint sliding window (current + next).
- **Round 3 — `ws_bridge` added then removed.** Briefly tried a WebSocket
  bridge; concluded the topic remap was the correct approach and removed it.
- **Round 4 — Trajectory flicker.** Path visualization flickered as
  checkpoints advanced. Fixed with event-driven pop plus a `MIN_CP0_DIST`
  guard to avoid premature advancement.
- **Round 5 — LINDI teleport.** MiR mock teleported. Root cause: wrong
  `parse_target` POSITIONS table in `mock_mir_robot.py`. Fixed the table.
- **Round 6 — Phase B attempt.** Tried to migrate onto the official Gazebo
  stack. Blocked by a `/robot_state` deadlock when Gazebo is absent. Aborted.
- **Round 7 — Option C chosen.** Committed to the lightweight mock. Cleaned
  up abandoned Phase B artifacts.
- **Round 8 — False-alarm production bug.** Reported `TypeError` traced
  to branch SC2-850, not production. The `CGH_Simulation` checkout has the
  original driver and does not exhibit the crash.

---

## 6. Key Lessons

- **L1**: "Topic exists" != "messages flowing". Always count messages
  (`ros2 topic echo | grep -c`) before concluding a publisher works.
- **L2**: Know which branch you are on. Run `git branch --show-current`
  before spending time debugging "pre-existing" bugs — they may be
  branch-local.
- **L3**: Not every Gazebo-coupled stack needs Gazebo. For observation-only
  data paths, the physics sim is decorative.
- **L4**: User requirement first. "Hide robots from `/fleets`" meant a topic
  remap, not a deeper ROS integration. Re-read the ask before engineering.

---

## 7. SC2-850 Landmine

Reference `HANDOVER.md` section "SC2-850 Landmine" for the full context.

Fix: add

```python
if len(checkpoints) < 2:
    return
```

at approximately line 392 of `read_only_fleet_driver.py`, **before** SC2-850
is merged. Without this guard the driver crashes on paths with a single
checkpoint.

---

## 8. Current Architecture

**File layout**:

- `simulation/mock_swisslog/` — publisher + path data.
- `configs/swisslog/` — mock + driver configs.
- `start_cgh_sim.sh` — process orchestration.

**3 processes**:

- `swisslog_mock` — the Python publisher.
- `swisslog_driver` — `read_only_fleet_driver` instance.
- `swisslog_fleet_adapter` — `rmf_fleet_adapter` in `read_only` mode.

**Data flow**:

```
mock
  -> MQTT
  -> driver
  -> /read_only_fleet_states
  -> adapter
  -> schedule
  -> :8006
  -> dashboard
```

---

## 9. How to Verify

```bash
# 1. No TypeErrors in driver log
grep -c TypeError simulation/logs/swisslog_driver.log
# expected: 0

# 2. Read-only fleet states flowing
timeout 10 ros2 topic echo /read_only_fleet_states | grep -c ^name:
# expected: > 10

# 3. Trajectory server on :8006
#    Query WebSocket for CSSD_MC-B1 Swisslog trajectories.
#    expected count: > 0
```

Dashboard check: trajectory polylines visible on CSSD_MC-B1, no Swisslog
robot icons (they are hidden from `/fleets`).

---

## 10. Files Inventory

**Existing**:

- `mock_swisslog/mock_swisslog_publisher.py`
- `mock_swisslog/read_only_path_multi_agv.json`
- `configs/swisslog/mock_swisslog.yaml`
- `configs/swisslog/read_only_sim.yaml`
- `docs/swisslog-agv-analysis.md`
- `docs/swisslog-comparison.md`
- `docs/swisslog-proper-sim-plan.md` (SUPERSEDED)
- `docs/HANDOVER.md`
- `docs/SIMULATION_GUIDE.md`
- `docs/swisslog-simulation-journey.md` (this file)

**Deleted**:

- `swisslog_ws_bridge.py`
- `launch/cgh_read_only_sim.launch.xml`
- `simulation/swisslog/` (directory)
