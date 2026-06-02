# Phase A: Swisslog Read-Only Publisher Migration Plan

> **SUPERSEDED (2026-04-16) — Option C selected: abandon this plan.**
>
> This document proposed migrating the simulation to the official Swisslog
> read-only stack (`read_only.launch.xml` -> `cgh_read_only.launch.xml` ->
> `read_only_publisher` node). That stack is **Gazebo-coupled**: the
> official `read_only_publisher` reads AGV poses from Gazebo model states
> and republishes them as MQTT `orio/read_only_state` frames. Our sim is
> deliberately headless (no Gazebo), so the official node has nothing to
> subscribe to and cannot drive the pipeline.
>
> After weighing the effort to either (a) bring up Gazebo for a single
> read-only fleet or (b) patch the publisher to synthesise poses, we chose
> Option C: keep the existing `simulation/mock_swisslog/mock_swisslog_publisher.py`
> as the correct architecture for a non-Gazebo simulator. It produces the
> same MQTT wire format the production driver consumes, with the same
> 2-checkpoint window and event-driven queue semantics as the official
> publisher. Abandoned Phase B artefacts (launch file, `simulation/swisslog/`
> staging dir, `*_sim.yaml` configs, and untracked placeholders under
> `src/SNW-CGH/cgh/config/cgh/read_only_*`) have been removed.
>
> See `SIMULATION_GUIDE.md` Swisslog section for the current unified
> explanation (production / production-sim / our-sim / why-mock). The
> investigation notes below are retained for historical reference only.


## Investigation Complete — Detailed Findings

### Q1: Launch File Analysis (cgh_read_only.launch.xml)

**Nodes & Full Arguments:**

1. **read_only_fleet_driver** (pkg: `cgh_mc_fleet_adapter_mir`)
   - **With use_sim_time=true:**
     - args: `-c $(find-pkg-share cgh)/config/cgh/read_only_config.yaml -n $(find-pkg-share cgh_maps)/maps/cgh_sim_1/nav_graphs/4.yaml -sim`
   - **With use_sim_time=false:**
     - args: `-c $(find-pkg-share cgh)/config/cgh/read_only_config.yaml -n $(find-pkg-share cgh_maps)/cgh/mb_swisslog_nav.yaml`
   - param: `use_sim_time = $(var use_sim_time)` [bool]

2. **fleet_adapter** (pkg: `rmf_fleet_adapter`)
   - Args: `fleet_name=read_only_bots`, `control_type=read_only`
   - Robot profile: `footprint=0.9m`, `vicinity=1.2m`
   - Dynamics: `linear_velocity=0.5 m/s`, `angular_velocity=0.6 rad/s`
   - Acceleration: `linear=0.75 m/s²`, `angular=2.0 rad/s²`
   - Battery: `12V, 24Ah, 5A charging`, mass `20kg`, inertia `10kg·m²`
   - param: `use_sim_time = $(var use_sim_time)` [bool]

3. **read_only_publisher** (pkg: `cgh_mc_fleet_adapter_mir`) — **sim-only**
   - args: `-c $(find-pkg-share cgh)/config/cgh/read_only_config.yaml -r $(find-pkg-share cgh)/config/cgh/read_only_path.json -sim`
   - param: `use_sim_time = $(var use_sim_time)` [bool]

4. **fleet_manager** (pkg: `rmf_demos_fleet_adapter`) — **sim-only**
   - args: `--config_file $(find-pkg-share cgh)/config/cgh/read_only_deliverybot_config.yaml --nav_graph this_arg_is_not_used`
   - param: `use_sim_time = $(var use_sim_time)` [bool]

---

### Q2: Executable Availability Check

| Executable | Package | Status | Notes |
|-----------|---------|--------|-------|
| `read_only_publisher` | `cgh_mc_fleet_adapter_mir` | ✓ INSTALLED | `/home/snw-ttsh/CGH_Sim/install/` |
| `fleet_adapter` | `rmf_fleet_adapter` (included) | ✓ INSTALLED | Launched via include |
| `fleet_manager` | `rmf_demos_fleet_adapter` | ✓ INSTALLED | `/home/snw-ttsh/CGH_Sim/install/` |
| RMF demos packages | Multiple | ✓ INSTALLED | rmf_demos, rmf_demos_assets, rmf_demos_fleet_adapter, etc. |

All required executables are already **built and installed** in the current workspace.

---

### Q3: read_only_publisher Source Analysis

**Location:** `/home/snw-ttsh/CGH_Sim/src/SNW-CGH/cgh_adapters/cgh_mc_fleet_adapter_mir/cgh_mc_fleet_adapter_mir/read_only_publisher.py`

**MQTT Behavior:**
- **Subscribes:** None (publishes only)
- **Publishes:** JSON robot state to `$(config['mqtt']['topic']['fleet_manager'])` (default: `orio/read_only_state`)
- **MQTT Client:** Paho 1.6.x API, connects to broker at `config['mqtt']['connect']['server_url']`

**Robot Pose Derivation:**
- **Source:** HTTP GET to `http://127.0.0.1:2205/open-rmf/rmf_demos_fm/status?robot_name=<name>`
- **Frequency:** Timer every 0.2s (5 Hz publish rate)
- **Data extracted:** Position `(x, y, yaw)`, battery SOC, map level, command completion status
- **Hardcoded robot:** Currently only `deliveryBot_1` supported (line 48)

**/clock Usage:**
- `set_parameters([Parameter("use_sim_time", BOOL, True)])` when `-sim` flag provided
- **DOES NOT call `self.get_clock().now()`** in read_only_publisher
- **Decoupled from time:** Publishes at fixed 5Hz interval regardless of /clock

**Config Sources:** `read_only_config.yaml` (MQTT, coordinate system)
**Path File:** `read_only_path.json` (currently missing from CGH_Sim; exists in sister ws)

---

### Q4: fleet_manager Source Analysis

**Location:** `/home/snw-ttsh/CGH_Sim/src/rmf/rmf-demos/rmf_demos_fleet_adapter/rmf_demos_fleet_adapter/fleet_manager.py`

**HTTP Endpoints Exposed (via FastAPI uvicorn on port from config):**
- `GET /open-rmf/rmf_demos_fm/status/` — Returns robot state (pose, battery, destination arrival time)
- `POST /open-rmf/rmf_demos_fm/navigate/` — Sends PathRequest with calculated duration
- `GET /open-rmf/rmf_demos_fm/stop_robot/` — Publish stop command (duplicate path location)
- `POST /open-rmf/rmf_demos_fm/start_task/` — Dock/process navigation
- `POST /open-rmf/rmf_demos_fm/toggle_action/` — Teleop mode toggle

**Navigation Behavior:**
- Calculates path duration: `distance / linear_velocity + angle_delta / angular_velocity`
- **Publishes PathRequest** to ROS2 topic `robot_path_requests`
- Uses destination to track arrival completion

**/clock Usage - CRITICAL:**
- **Line 220:** `t = self.get_clock().now().to_msg()` — **REQUIRES /clock when use_sim_time=true**
- Embeds timestamp in Location messages (arrival time calculation)
- **Must have /clock running if use_sim_time=true** or will block on first navigate request
- With `use_sim_time=false`, uses wall clock (ROS 2 default behavior)

**Config:** `read_only_deliverybot_config.yaml` (fleet traits, robots list, fleet_manager HTTP port)
**Robot State Subscription:** `robot_state` topic (RobotState messages)

---

### Q5: Configuration Analysis

**read_only_config.yaml (actual location: /home/snw-ttsh/CGH_Sim/src/SNW-CGH/cgh/config/cgh/)**
```yaml
rmf_fleet:
  fleet_name: read_only_bots
  map_name: CSSD_MC-B1  # Single level
  speed: 0.5 m/s
  robot_radius: 0.5m
conversions:
  reference_coordinates:
    CSSD_MC-B1: Coordinate mapping for RMF to Swisslog system
mqtt: Broker settings (localhost, orio/orio credentials)
```

**Robot JSON Path Files:**
- ✗ `read_only_path.json` — **MISSING** in CGH_Sim (expected by launch file)
- ✓ `read_only_path_multi_agv.json` — **EXISTS** in mock_swisslog/
  - Contains 2 robots: `swisslog_ReadOnly`, `swisslog_ReadOnly_1`
  - Not named LINDI-1, LINDI-2
  - Checkpoint-based navigation format
  
**Deliverybot Config:**
- ✗ `read_only_deliverybot_config.yaml` — **MISSING** in CGH_Sim
- ✓ **EXISTS in sister ws** (/home/snw-ttsh/cgh_sim_ws/src/SNW-CGH/cgh/config/cgh/)
  - Fleet name: `ReadOnly_Fleet`
  - Robots: `swisslog_ReadOnly`, `swisslog_ReadOnly_1`
  - Fleet manager HTTP port: 2205
  - No multi-robot task management specific to LINDI names

**Coordinate/Robot Mismatch:**
- Launch file references 2-AGV sim, but configs use generic Swisslog ReadOnly names
- read_only_config.yaml has static coordinate mappings (no LINDI-1/-2 entries)
- No task coordination between named LINDI robots

---

### Q6: /clock Dependency Analysis

**read_only_publisher:**
- ✓ **NOT required** — Uses wall clock internally (5 Hz timer)
- Sets `use_sim_time=true` parameter but doesn't subscribe to `/clock`
- Operates independently

**fleet_manager:**
- ✗ **REQUIRED when use_sim_time=true** — Line 220 calls `self.get_clock().now()`
- Will block indefinitely on first navigate request if `/clock` absent
- ✓ **Can run on wall clock with use_sim_time=false** (default in our workspace)

**Solution:**
- **Current: use_sim_time=false (default)** — No /clock needed, uses wall clock
- **For future pure sim:** Must provide `/clock` via:
  - Gazebo (if used)
  - Manual clock_publisher bridge
  - ROS 2 clock simulator (rclpy.time_source.TimeSource)

---

### Q7: Sister Workspace /clock Handling

**/home/snw-ttsh/cgh_sim_ws — Analysis:**

**Launch File Diff:**
- `use_sim_time default="true"` (ours: "false") — Sister ws expects sim time
- Path file: `read_only_path_multi_agv.json` (ours: missing `read_only_path.json`)
- Config: `read_only_deliverybot_config.yaml` exists & correct

**Clock Setup in Sister Workspace:**
- ✓ `cgh_sim.launch.xml` has `use_sim_time=true`
- ✓ Gazebo runs (simulation_gz.launch.xml / simulation.launch.xml)
- Gazebo provides `/clock` automatically
- No explicit clock_publisher found

**Conclusion:** Sister ws uses Gazebo as clock source for sim time. Our non-Gazebo sim must either:
1. Stay with `use_sim_time=false` (wall clock)
2. Implement manual `/clock` publisher

---

### Q8: Launch File Diff Summary

| Aspect | CGH_Sim (ours) | cgh_sim_ws (sister) |
|--------|---|---|
| use_sim_time default | **false** | **true** |
| -n nav_graph arg (sim) | cgh_sim_1/nav_graphs/4.yaml | *(omitted)* |
| -n nav_graph arg (real) | cgh/mb_swisslog_nav.yaml | *(omitted)* |
| read_only_path.json | **read_only_path.json** ✗ | **read_only_path_multi_agv.json** ✓ |
| read_only_deliverybot_config.yaml | ✗ **Missing** | ✓ **Exists** |
| nav_graph arg (real deploy) | Uses full path | Unused |

**Interpretation:** CGH_Sim is environment-aware (conditionals per use_sim_time), sister ws assumes pure sim (Gazebo).

---

## Inventory & Installation Status

### Currently Installed ✓
1. `cgh_mc_fleet_adapter_mir` (built & installed)
   - read_only_publisher, read_only_fleet_driver executables
2. `rmf_demos_fleet_adapter` (built & installed)
   - fleet_manager, fleet_adapter executables
3. All RMF demo packages (rmf_demos, rmf_demos_assets, rmf_demos_fleet_adapter, etc.)
4. `cgh_maps` (nav graphs available)

### Missing & Required ✗
1. **Config Files (in CGH_Sim — exist in cgh_sim_ws):**
   - [ ] `src/SNW-CGH/cgh/config/cgh/read_only_path.json` (or read_only_path_multi_agv.json)
   - [ ] `src/SNW-CGH/cgh/config/cgh/read_only_deliverybot_config.yaml`

2. **Decision Point:**
   - Do we adopt the 2-robot `read_only_path_multi_agv.json` from mock_swisslog?
   - Or create dedicated LINDI-1/LINDI-2 config?

---

## /Clock Handling Decision

### Current State
- Launch file: `use_sim_time default="false"` ✓
- fleet_manager: Works on wall clock
- read_only_publisher: Doesn't depend on /clock

### Risk: Zero
- No simulator running, no /clock expected
- Wall clock mode is stable & production-ready

### Future (if /clock needed)
1. If Gazebo added: Gazebo publishes /clock automatically
2. If pure ROS 2 sim: Add clock_publisher node:
   ```bash
   ros2 run rcl_interfaces clock_publisher --clock_frequency 100
   ```
3. Set `use_sim_time=true` in launch args

### Recommendation
**Keep use_sim_time=false** for non-Gazebo sim. No /clock bridge needed.

---

## Configuration Alignment: 2-AGV Setup

### Current Mock Setup (LINDI-1, LINDI-2)
- `/home/snw-ttsh/CGH_Sim/simulation/configs/robots/LINDI-1.yaml`
- `/home/snw-ttsh/CGH_Sim/simulation/configs/robots/LINDI-2.yaml`
- Used by: mock_robots, mock_swisslog publishers

### Read-Only Config (Generic Swisslog)
- read_only_config.yaml: Fleet name = `read_only_bots`
- read_only_deliverybot_config.yaml: Robots = `swisslog_ReadOnly`, `swisslog_ReadOnly_1`
- Coordinate mappings: Static for CSSD_MC-B1 level only

### Mismatch Analysis
- ✗ **No mapping** between LINDI-1/-2 and swisslog_ReadOnly names
- ✗ **No multi-robot task coordination** in read-only configs
- ✓ **2 robots supported** (read_only_path_multi_agv.json has 2 entries)
- ✓ **Single level** (CSSD_MC-B1) matches building topology

### Resolution
**Config Match: PARTIAL — Names don't align**
- read_only_deliverybot_config.yaml supports 2 robots (generic names)
- Would need to rename or bridge LINDI-1/-2 ↔ swisslog_ReadOnly names
- OR create LINDI-specific variant of read_only_deliverybot_config.yaml

---

## Migration Path (Recommended)

### Step 1: Stage Config Files (No Build/Commit)
```bash
# Copy missing configs to CGH_Sim
cp /home/snw-ttsh/cgh_sim_ws/src/SNW-CGH/cgh/config/cgh/read_only_deliverybot_config.yaml \
   ~/CGH_Sim/src/SNW-CGH/cgh/config/cgh/

# Use multi-AGV path from our mock_swisslog as the default
cp ~/CGH_Sim/src/SNW-CGH/simulation/mock_swisslog/read_only_path_multi_agv.json \
   ~/CGH_Sim/src/SNW-CGH/cgh/config/cgh/read_only_path.json
```

### Step 2: Create Fleet Config Variant (Optional, for LINDI naming)
```bash
# Create LINDI-aware variant if LINDI-specific task dispatch needed
# Copy cgh/config/cgh/read_only_deliverybot_config.yaml → 
#      simulation/configs/fleet/read_only_lindi_config.yaml
# Update robot names: swisslog_ReadOnly → LINDI-1, swisslog_ReadOnly_1 → LINDI-2
```

### Step 3: Verify Launch Arguments
```bash
# Test with use_sim_time=false (default)
ros2 launch cgh cgh_read_only.launch.xml use_sim_time:=false

# Verify nodes spin up:
# - read_only_fleet_driver (cgh_mc_fleet_adapter_mir)
# - fleet_adapter (rmf_fleet_adapter) 
# - read_only_publisher (cgh_mc_fleet_adapter_mir) ← only in sim group
# - fleet_manager (rmf_demos_fleet_adapter) ← only in sim group
```

### Step 4: Retire Old Mock
```bash
# Current: ~/CGH_Sim/simulation/mock_swisslog/mock_swisslog_publisher.py
# Keep as archive, stop using in simulation start scripts
# Update simulation/start_cgh_sim.sh to use read_only_publisher instead
```

### Step 5: Integration
```bash
# Fold official launch into simulation bootstrap
# In start_cgh_sim.sh, replace:
#   python3 mock_swisslog_publisher.py --config=...
# With:
#   ros2 launch cgh cgh_read_only.launch.xml use_sim_time:=false
```

---

## Risk & Rollback

### Known Risks
1. **Config Missing:** read_only_path.json ✗ → Launch will fail with "file not found"
   - **Mitigation:** Copy from sister ws or use read_only_path_multi_agv.json
   
2. **Robot Naming Mismatch:** swisslog_ReadOnly vs LINDI-1
   - **Impact:** Task dispatch may fail if schedulers expect LINDI names
   - **Mitigation:** Create LINDI variant of deliverybot_config.yaml or rename in path file

3. **HTTP Port Conflict:** fleet_manager runs on 2205 by default
   - **Check:** `lsof -i :2205` before launch
   - **Mitigation:** Update port in read_only_deliverybot_config.yaml if needed

4. **MQTT Broker:** read_only_publisher connects to localhost:1883 (paho-mqtt default)
   - **Check:** Ensure MQTT broker running (mosquitto or similar)
   - **Mitigation:** Update broker address in read_only_config.yaml['mqtt']['connect']['server_url']

### Rollback Plan
- **If launch fails:** Keep `/home/snw-ttsh/CGH_Sim/simulation/mock_swisslog/mock_swisslog_publisher.py` available
- **If performance regresses:** Revert start_cgh_sim.sh to call mock_swisslog_publisher.py directly
- **Git-safe:** All changes can be undone without code edits (config staging only)

---

## Summary

| Aspect | Status | Action |
|--------|--------|--------|
| **Executables Built** | ✓ YES | None — all ready |
| **Configs in CGH_Sim** | ✗ 2 MISSING | Copy from sister ws |
| **/clock Dependency** | ✗ NONE NEEDED | Stay on wall clock (use_sim_time=false) |
| **Config Matches 2-AGV** | ~ PARTIAL | Rename or create variant |
| **Launch File** | ✓ PRESENT | Verified, conditional on use_sim_time |
| **Showstoppers** | 0 | Can proceed with config staging |

**Recommendation:** Stage configs, test launch, optionally create LINDI variant, update start_cgh_sim.sh scripts. No blocking issues.

