# TTSH → CGH Sim Feature Inventory

_Date of survey: 2026-04-22_
_TTSH source: `~/TTSH_Sim/src/snw-ttsh/simulation/`_
_CGH target:  `~/CGH_Sim/src/SNW-CGH/simulation/`_

Scope: sim-layer features TTSH has that CGH does not. CGH team has explicitly
asked for an **e-stop on a specific robot** — that is the highest priority
item. This doc also inventories everything else worth considering.

**Architectural note (important — do not skip):** Both TTSH and CGH mock MiR
robots use **Python position interpolation** (TTSH 1,871 LOC, CGH 643 LOC).
Neither sim runs Gazebo in the hot path for MiR movement. Therefore all
TTSH `/simulate/*` endpoints that manipulate interpolated position are
architecturally compatible with CGH — the only question is integration effort.

---

## Summary table

| # | Feature | TTSH location | What it does | CGH has it? | Port priority |
|---|---------|---------------|--------------|-------------|---------------|
| 1 | **E-stop (push out of lift)** | `mock_robots/mock_mir_robot.py:678–758` + `scripts/simulate_push.sh` | Freezes a specific robot: pushes it 2.5 m radially away from nearest lift, sets `EmergencyStop` state | **No** | **HIGH (explicit ask)** |
| 2 | WiFi disconnect (one-shot + intermittent) | `mock_mir_robot.py:294–373` + `scripts/simulate_disconnect.sh` | HTTP middleware returns 503; missions continue executing locally (matches real MiR) | No | HIGH |
| 3 | Mission self-cancellation | `mock_mir_robot.py:394–440` + `scripts/simulate_cancel.sh` | Manual or probabilistic mid-mission abort; simulates MiR firmware protective stops | No | MEDIUM |
| 4 | Lift entry stutter / stop-short / slow | `mock_mir_robot.py:607–670` + `scripts/simulate_lift_entry.sh` | Reproduces production lift-entry bugs (0.25 m stop-short, 10 cm stutter with 15 s pauses) | No | MEDIUM |
| 5 | Configurable sim speed | `mock_mir_robot.py` `/simulate/speed` | Sets per-robot interpolation speed (0 = teleport, 0.5 = realistic, 8 = fast test) | No | LOW |
| 6 | Alert auto-responder | `mock_robots/alert_auto_responder.py` (82 LOC) | ROS2 node that auto-acks `wait_until` RMF alerts after N s — enables unattended runs | No | MEDIUM |
| 7 | Dashboard indicators (orange cart / grey disconnect) | `patches/patch_*cart*.py`, `patch_*disconnect*.py` (4 patches, ~115 LOC) | IssueTicket-driven colour overrides on dashboard | No | LOW |
| 8 | Per-adapter log splitter | `scripts/split_logs.sh` (231 LOC) | Splits combined ROS2 log into per-fleet files (k8s-pod style) | Partial (CGH already writes per-process logs) | LOW |
| 9 | Runtime patch system | `patches/apply_patches.sh` + 17 patches | Text/regex patches to installed files at startup; auto-restored on stop | No | LOW |
| 10 | Dispatch task CLI helper | `scripts/dispatch_task.sh` (373 LOC) | Operator-friendly wrapper replacing raw `curl` for task dispatch | Partial (`dispatch_patrol` exists via RMF) | LOW |

---

## Features

### 1. E-stop (push out of lift) — HIGH

- **What it does** — Simulates staff physically pushing a stuck robot out of
  a lift: relocates the target robot 2.5 m radially from the closest lift
  waypoint, aborts its current mission, sets `state_id=12` /
  `state_text="EmergencyStop"`. Fleet adapter observes the error and
  auto-clears within ~1 s.
- **TTSH implementation**
  - `mock_mir_robot.py:678–758` — `push_out_of_lift()` method (~81 LOC)
  - Three endpoints: `POST /simulate/push_out_of_lift`,
    `POST /simulate/push_on_lift_arrival` (arm one-shot auto-push on next
    lift arrival), `POST /simulate/push_on_lift_arrival_cancel`
  - `scripts/simulate_push.sh` (79 LOC) — CLI wrapper with robot→port map
  - Finds closest type_id=25 lift within 5 m, errors 400 otherwise
- **CGH compatibility**
  - CGH mock robot has no `/simulate/*` endpoints — greenfield addition
  - Requires robot→port map for CGH fleets (OT 22001-3, MC-Linen 22004-5,
    MC-CSSD 22006-9)
  - Lift waypoints in CGH nav graphs are named differently (e.g.,
    `MC_L3_to_B1_Lift`, `MOT_L3_to_B1_Lift`) — the 5 m distance match still
    works; no code change needed
- **Dependencies** — None
- **Port effort — Small (<1 h).** Copy method + 3 endpoints to
  `mock_mir_robot.py`, copy helper script and adapt port map, done. No fleet
  adapter changes.

### 2. WiFi disconnect simulation — HIGH

- **What it does** — FastAPI middleware returns HTTP 503 on all routes while
  "disconnected"; the internal movement loop keeps running so in-progress
  missions finish locally (matching real MiR behaviour). Three modes:
  one-shot (auto-reconnect after N s), intermittent (disconnect/connect
  cycle), manual reconnect.
- **TTSH implementation**
  - Middleware `mock_mir_robot.py:700–710` (~10 LOC)
  - State + mode handlers `294–373` (~80 LOC)
  - Endpoints: `/simulate/disconnect`, `/simulate/intermittent`,
    `/simulate/reconnect`, `GET /simulate/status`
  - `scripts/simulate_disconnect.sh` (71 LOC)
- **CGH compatibility**
  - Both CGH fleet adapters (`cgh_fleet_adapter_mir`,
    `cgh_mc_fleet_adapter_mir`) poll MiR `/status` ~1 Hz via `requests` —
    must verify they handle 503 without crashing (TTSH adapters do; CGH
    adapters descend from the same upstream so probably fine, but confirm
    with a short run before declaring victory)
  - Under `--fleet all`, nine robots polling means middleware should be
    lightweight (it is — single lock + flag check)
- **Dependencies** — None
- **Port effort — Medium (2–3 h).** Port middleware + state + endpoints
  (~130 LOC). Write CGH version of helper with 9-robot port map. Smoke-test
  each adapter against a 10 s disconnect to confirm no crash loops.

### 3. Mission self-cancellation — MEDIUM

- **What it does** — Fires an asyncio event that causes `execute_mission()`
  to abort mid-flight. Two modes: immediate manual cancel, and probabilistic
  auto-cancel for selected mission types (e.g., 30% of `rmf_pickup` /
  `rmf_dropoff`). Skips latch state changes so carts behave as if the
  pickup/dropoff was interrupted.
- **TTSH implementation**
  - `mock_mir_robot.py:394–440` + integration at `557–574` (~80 LOC total)
  - State: `_cancel_lock`, `_random_cancels_enabled`, `_cancel_probability`,
    `_cancel_mission_types`, `_cancel_history` (last 20)
  - Endpoints: `/simulate/cancel_mission`, `/simulate/random_cancels`,
    `/simulate/random_cancels_off`, `GET /simulate/cancel_status`
  - `scripts/simulate_cancel.sh` (74 LOC)
- **CGH compatibility** — CGH uses the same mission-name conventions
  (`rmf_pickup`, `rmf_dropoff`, etc.); substring matching works unchanged.
- **Dependencies** — None
- **Port effort — Medium (2–3 h).** Copy state + endpoints, wire asyncio
  event into CGH's `execute_mission()` (check the specific function name —
  CGH's mock may differ slightly from TTSH's). Write helper.

### 4. Lift entry stutter / stop-short / slow — MEDIUM

- **What it does** — Three reproductions of real lift-entry pathologies,
  triggered when the robot enters a zone (default 1.5 m) around a waypoint
  matching a pattern (e.g., `Lift`, `LoH`, `LoA`):
  - **stop-short**: stops 0.25 m before the waypoint so the adapter's
    `robot_in_lift()` check (0.15 m tol) thinks the robot never arrived
  - **stutter**: 10 cm steps with 15 s pauses, ~195 s total to enter the lift
  - **slow**: smooth 0.05 m/s, ~25 s total
- **TTSH implementation** — `mock_mir_robot.py:607–670` (~64 LOC),
  `scripts/simulate_lift_entry.sh` (157 LOC). Endpoints:
  `/simulate/stop_short`, `/simulate/slow_entry`, `/simulate/stop_short_off`,
  `GET /simulate/stop_short_status`.
- **CGH compatibility**
  - Fully compatible — CGH also does Python interpolation (the earlier
    investigation agent's "CGH uses Gazebo" claim is false; CGH's
    `mock_mir_robot.py` docstring line 6 says "Supports movement
    interpolation, map..." and CLAUDE.md confirms 1.5 m/s interpolation)
  - Waypoint name patterns for CGH: `Lift`, `MOT_L3_to_B1_Lift`,
    `CSSD_B1_to_L3_Lift`, etc. Default `patterns: ["Lift"]` would match
    without config changes
- **Dependencies** — interpolated movement loop (both TTSH and CGH have this)
- **Port effort — Medium (3–4 h).** The logic is invasive into the movement
  loop. Needs careful integration so it doesn't break existing behaviour for
  non-matching waypoints. Helper script adaptation is straightforward.

### 5. Configurable sim speed — LOW

- **What it does** — `POST /simulate/speed {speed: 0.5}` changes the
  interpolation speed. 0 = legacy teleport. 0.5 m/s = realistic. 8 m/s =
  fast functional tests.
- **TTSH implementation** — Single field `self.sim_speed` + one endpoint
  pair (GET/POST). Trivial.
- **CGH compatibility** — Trivial to port (CGH's interpolation speed is
  hardcoded at 1.5 m/s per CLAUDE.md; replace constant with per-instance
  field and expose endpoint).
- **Dependencies** — None
- **Port effort — Small (<30 min).** Handy for faster demo runs.

### 6. Alert auto-responder — MEDIUM

- **What it does** — ROS2 node subscribes to `/alert`, auto-responds
  "success" to any alert that lists it in `responses_available` after a
  configurable delay (default 5 s). Production scenario: human clicks
  "done" on a ward-floor tablet, or a kick sensor fires. This simulates
  that unattended.
- **TTSH implementation** — `mock_robots/alert_auto_responder.py` (82 LOC);
  launched in `start_cgh_sim.sh` with `--delay` flag.
- **CGH compatibility** — Same RMF alert mechanism; no code changes needed
  to the responder itself. Question: do CGH's `rmf_cart_delivery` /
  `rmf_milkrun_delivery` plugins actually emit `wait_until` alerts? Need
  to check before assuming value.
- **Dependencies** — API server on :8000 (for the POST response) — CGH
  already has this
- **Port effort — Small (<1 h)** _once confirmed CGH actually emits alerts
  that need responding to._ If CGH doesn't emit any, value drops to near-zero.

### 7. Dashboard indicators (orange cart, grey disconnect) — LOW

- **What it does** — Robot dot on dashboard turns grey when disconnected
  (priority 1) or orange when carrying a cart (priority 2). Uses RMF
  IssueTicket mechanism — no new ROS messages.
- **TTSH implementation** — Four patches totalling ~115 LOC:
  - `patch_cart_delivery_carrying_issue.py` — fleet adapter raises ticket
    on pickup
  - `patch_fleet_adapter_disconnect_issue.py` — fleet adapter raises ticket
    when `status_get` returns None
  - `patch_dashboard_cart_color.py`, `patch_dashboard_disconnect_color.py`
    — modify `map-app.tsx` React component
- **CGH compatibility**
  - Fleet-side patches should work as-is on CGH's cart delivery plugins
  - Dashboard-side patches target specific TSX file/component names in the
    TTSH rmf-web branch; CGH's rmf-web on `cgh/deploy` branch may differ.
    Could require rewrite
- **Dependencies** — Runtime patch system (feature #9) or equivalent
- **Port effort — Medium (3–4 h).** Fleet-side is easy; dashboard-side is
  the wildcard.

### 8. Per-adapter log splitter — LOW

- **What it does** — Splits combined ROS2 log output into per-adapter files
  (e.g., `adapter_kitchen_fleet.log`) for easier grep.
- **TTSH implementation** — `scripts/split_logs.sh` (231 LOC)
- **CGH compatibility** — CGH's `start_cgh_sim.sh` already writes per-process
  log files in `simulation/logs/` using `> logfile 2>&1` redirection for
  each service. The feature gap is smaller than it first looks.
- **Dependencies** — None
- **Port effort — Low (1 h)** — but value is marginal; CGH's approach is
  arguably cleaner already.

### 9. Runtime patch system — LOW (strategic decision, not a feature)

- **What it does** — Applies text/regex substitutions to installed Python
  files at startup, reverts them on stop (via `git restore`). Lets TTSH
  inject sim behaviour without rebuilding.
- **TTSH implementation** — `patches/apply_patches.sh` (~200 LOC) + 17
  individual patch scripts (~300 LOC).
- **CGH compatibility** — CGH's policy (per CLAUDE.md) is "simulation code
  lives in simulation/, runtime patches are applied by the launch script".
  But CGH currently has no such patches — all sim behaviour is in the mock
  scripts or configs.
- **Dependencies** — `git` (for revert), shell
- **Port effort — Not applicable as a feature.** Only adopt this if we
  later decide CGH needs a no-rebuild injection path. Until then, leave
  alone.

### 10. Dispatch task CLI helper — LOW

- **What it does** — `./dispatch_task.sh pharmacy --pickup X --destination Y`
  wraps the raw HTTP/ROS task-dispatch call.
- **TTSH implementation** — `scripts/dispatch_task.sh` (373 LOC)
- **CGH compatibility** — CGH operators already use
  `ros2 run rmf_demos_tasks dispatch_patrol` / `dispatch_delivery` from the
  ROS stack. TTSH's wrapper is mostly ergonomic sugar on top of the same
  commands.
- **Port effort — Low (2 h)** — but benefit is small, and adding a wrapper
  forks the UX away from standard RMF tooling. Probably not worth it unless
  there's a specific friction point.

---

## Recommendation — ranked

1. **E-stop (feature #1) — do first.** It's the explicit ask, it's the
   smallest port, and it unlocks scenarios the rest of the list depends on
   (e.g., you e-stop a robot, then test that other robots deconflict via
   the lane-closure supervisor).

2. **WiFi disconnect (feature #2) — do second.** Next-highest production
   value: it exercises the fleet adapter's reconnection path, which is the
   single thing most likely to break in the field and hardest to test
   without a fault-injection tool.

3. **Alert auto-responder (feature #6) — do third, if CGH emits the
   alerts.** Verify first — if CGH's delivery plugins don't use
   `wait_until`, this drops to LOW. If they do, this is an unlock for
   unattended overnight runs.

4. **Sim speed (feature #5) — do opportunistically.** 30 min of work,
   speeds up every subsequent test.

5. **Mission cancellation (feature #3) — do if testing cart latch state
   robustness becomes a priority.** Otherwise defer.

6. **Lift stutter (feature #4) — do only if targeting a specific lift bug
   for regression.** Higher effort, narrow use case.

7. **Dashboard indicators, log splitter, patch system, dispatch helper —
   defer indefinitely.** Nice-to-haves with low operational payoff.

**Non-obvious call-out:** The e-stop and the lane-closure supervisor are
complementary. E-stopping a robot near the L3 lift on the OT fleet should
trigger deconfliction behaviour via the already-wired `OT_L3_deconfliction`
supervisor. That combination is probably the first end-to-end integration
test the team should run after porting feature #1.

---

## Appendix — evaluated and excluded

| Feature | TTSH location | Why excluded |
|---------|---------------|--------------|
| Coordinate nudge tables | fleet YAMLs | Foundational, not a feature; CGH has its own |
| MQTT lift/door protocol mocks | `mock_lifts/`, `mock_doors/` | CGH already has these |
| Position interpolation core | `mock_mir_robot.py movement loop` | Both sims already have; not portable as a delta |
| Gazebo helper scripts | `gazebo/` | CGH has its own Gazebo path separately; TTSH helpers are TTSH-specific |
| rmf-web branch patches | `patches/patch_rmf_web_*.py` | Branch-specific to TTSH's `rmf-web` checkout; CGH is on `cgh/deploy` and may already have different upstream fixes |
| Build orchestration | `build.sh` etc. | Out of scope (CGH has its own colcon workflow documented in CLAUDE.md) |

---

_End of inventory._
