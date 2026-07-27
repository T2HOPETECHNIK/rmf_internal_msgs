# Sim features added

Companion to `bugs-fixed.md`. Mirrors its format. Tracks sim-side
features added to CGH that were not present on this branch at the
start of the phase.

---

## Feature #1 — E-stop simulation (press / release / status)

**Date**: 2026-04-22
**Phase**: 5f
**Scope**: sim-side only. No `src/` edits. No fleet-adapter changes.
**Inspired by**: TTSH `push_out_of_lift` feature — but **does not port it**
(see "Design divergence" below).

### What it does

Adds three REST endpoints to the mock MiR HTTP server and a
helper script, so an operator can:

1. Press e-stop → target robot freezes at its current `(x, y)`; state
   becomes `state_id=12` / `state_text="EmergencyStop"` /
   `mission_text="EmergencyStop"`; any `Executing` mission is marked
   `Aborted` and the interpolation loop exits on its next tick via the
   existing `_cancel_event`.
2. Release e-stop → state restored to `Ready` (3) and `Idle`; robot
   ready to accept new missions.
3. Query status → reports `engaged` flag, engaged-for-seconds, current
   pose, current state.

The feature is sim-side only and per-robot. Other robots on other
ports are unaffected (state lives on the single uvicorn process).

### Endpoints (mounted under both `/` and `/api/v2.0.0/`)

- `POST /simulate/estop/press`   — freeze + set EmergencyStop
- `POST /simulate/estop/release` — clear + set Ready
- `GET  /simulate/estop/status`  — current e-stop state

### Helper

`simulation/scripts/simulate_estop.sh` — maps robot name to port and
wraps `curl`:

```bash
./scripts/simulate_estop.sh press   STERI-1
./scripts/simulate_estop.sh status  STERI-1
./scripts/simulate_estop.sh release STERI-1
```

Known robots: `mir001..3`, `LINDI-1`, `LINDI-2`, `STERI-1..4`.

### Design decisions

1. **Freeze in place, not teleport.** Press captures the current
   `(x, y)` and holds; no position change. This matches the user-facing
   description "press e-stop on a specific robot — the robot freezes
   in place".
2. **Sticky EmergencyStop across `PUT /status`.** While `_estop_engaged`,
   the `PUT /status` handler silently refuses state / position writes.
   The CGH MC fleet adapter does not issue auto-clear PUTs the way the
   TTSH adapter does (`cgh_mc_fleet_adapter_mir/robot_adapter_mir.py:315`
   calls `more.override_status('error')`, not `status_put(READY)`), but
   the guard is there as defense-in-depth so neither this adapter nor
   any future auto-recovery path can silently cancel a press.
3. **Press aborts the running mission; release does not resume it.**
   The aborted mission is left as `Aborted` in the queue — the fleet
   adapter sees the Done/Aborted transition and decides whether to
   replan (which is the realistic response to a real e-stop).
4. **Pending missions stay queued during press.** Queue worker checks
   `_estop_engaged` before starting a Pending entry, so new dispatches
   stay Pending until release.

### Design divergence from TTSH

TTSH's only e-stop-like feature is `push_out_of_lift`
(`mock_mir_robot.py:678-758` + `scripts/simulate_push.sh`). Its behaviour:

- **Teleports** the robot 2.5 m radially away from the nearest lift
  waypoint (requires robot within 5 m of a lift, returns 400 otherwise).
- Sets EmergencyStop, which the TTSH fleet adapter **auto-clears
  within ~1 second** via `status_put(READY)` on every poll when
  `state_id==ERROR` (TTSH `robot_adapter_mir.py:354-357`).
- No `release` command exists — the release is implicit in the
  adapter's auto-clear.

That is a one-shot "hospital staff physically pushed a stuck robot out
of a lift" incident reproduction, not a general-purpose freeze.
Porting it as-is would not have satisfied the spec's bullets
"robot freezes in place" and "release the e-stop — robot resumes
normal operation". The feature here is a new design informed by TTSH
rather than a port.

### Files touched

- `simulation/mock_robots/mock_mir_robot.py` (+122 / ~5 lines)
  - `__init__` — new `_estop_engaged` flag and timestamp.
  - `execute_mission` — short-circuits if e-stopped on entry; skips
    the state-reset tail if e-stop engages mid-mission.
  - three new methods — `press_estop`, `release_estop`, `estop_status`.
  - `put_status` handler — writes are silently dropped while engaged
    (guards state_id, state_text, position, clear_error).
  - three new dual-mounted routes — `POST /simulate/estop/press`,
    `POST /simulate/estop/release`, `GET /simulate/estop/status`.
- `simulation/scripts/simulate_estop.sh` (new, 113 lines). Executable.
- `simulation/docs/HANDOVER.md` — new "E-stop simulation" section.
- `simulation/docs/features-added.md` — this file.

No changes to `start_cgh_sim.sh`, fleet configs, RMF core, or any `src/`
package. Syntax-validated with `ast.parse` (Python) and `bash -n`
(shell).

### Verification

**Mock-level (verified 2026-04-22):**

| Check | Result |
|-------|--------|
| `press` on STERI-1 — state transitions | `Ready`(3) → `EmergencyStop`(12), `mission_text` → `EmergencyStop` |
| position frozen for 3 s during active move mission | pos=(26.74, 180.25) unchanged t0 → t3 |
| sticky EmergencyStop — `PUT /status {state_id:3, state_text:"Ready"}` rejected | state remained `EmergencyStop`/12 |
| `release` on STERI-1 | state → `Ready`(3), `mission_text` → `Idle`, position preserved, engaged-for reported |
| isolation — other robot (STERI-2:22007) | `engaged=false`, `state_text=Ready` throughout |
| post-release new mission | robot starts executing, position advances from (26.74, 180.25) → (27.76, 180.25) toward target |
| `GET /simulate/estop/status` | returns engaged, timestamps, position, state fields |
| bash helper `press`/`release`/`status` | all three commands OK, correct HTTP codes parsed |
| idempotence — `press` twice | second call returns `status: already_engaged`, no side effect |
| idempotence — `release` without press | returns `status: not_engaged`, no side effect |

**Full-stack (blocked):**

End-to-end dispatch-from-dashboard verification requires the full
`start_cgh_sim.sh start --fleet all` path to complete. On the current work
desktop as of 2026-04-22, the `rmf_visualization` node's
`schedule_visualizer_node` internal 10 s mirror-init timeout (hardcoded
in `rmf_visualization_schedule`) fires reproducibly before the RMF
schedule database mirror is discoverable, so `:8006` never binds and
`start_cgh_sim.sh` aborts with `ERROR: rmf_visualization did not bind :8006
within 15s`. Schedule node log confirms the mirror registration
succeeds at ~T+60-68 s, well past the 10 s window. This is a
pre-existing environmental issue (present on three consecutive clean
stop / start cycles, independent of `--fleet all` vs `--fleet mc-linen`).
The e-stop code change cannot affect it — my diff is pure FastAPI HTTP
in a mock process with no ROS2 dependency.

Unblocking the full-stack verification needs either (a) a longer
internal timeout in `rmf_visualization_schedule`, or (b) soft-failing
`start_trajectory_server` in `start_cgh_sim.sh`, or (c) root-causing why
DDS schedule-mirror discovery slowed from <15 s to >60 s on this host
since the Phase 5d verification run on 2026-04-15. None of those is in
scope for this phase; flagging for the next session.

### Rollback

- Remove `simulation/scripts/simulate_estop.sh`
- Revert `simulation/mock_robots/mock_mir_robot.py` (search for
  `_estop_engaged` — remove every block that references it)
- Revert the HANDOVER.md and this file
