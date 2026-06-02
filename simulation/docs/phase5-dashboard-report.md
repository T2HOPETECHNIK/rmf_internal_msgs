# Phase 5 — RMF Web Dashboard (partial)

Date: 2026-04-15

## Status
- **API server (rmf-web/packages/api-server)**: integrated into `start_cgh_sim.sh`.
- **Dashboard (React)**: NOT started yet — deferred to next session.

## What works
- `start_cgh_sim.sh start --fleet all` now also launches the RMF API server on :8000.
- `--no-web` flag skips it.
- `stop_fleet_all` also tears it down.
- Endpoints verified:
  - `GET /building_map` → 200, returns CGH map with 8 levels (cached PNGs rendered).
  - `GET /doors` → 200, 29 doors.
  - `GET /lifts` → 200, 2 lifts (cgh-mb-romi-lf001, cgh-mc-romi-lf002).
  - `GET /openapi.json` → 200.
- Auth is disabled (api_server logs `authentication is disabled`).

## How we integrated it

### Install
```
cd ~/CGH_Sim/src/rmf-web/packages/api-server
~/CGH_Sim/src/rmf-web/.venv/bin/python3 -m pip install -e .
~/CGH_Sim/src/rmf-web/.venv/bin/python3 -m pip install aiohttp
```
Missing deps: `aiohttp` (for `smart_cart_access` repository) and `aiofiles` (auto-pulled).

### start_cgh_sim.sh additions
- New flag `--no-web`.
- `start_api_server` / `stop_api_server` functions.
- Launch pattern mirrors TTSH: `cd api-server && PYTHONNOUSERSITE=1 RMF_API_SERVER_CONFIG=sqlite_local_config.py setsid venv/bin/python3 -m api_server`.
- Wait-for-ready uses `curl http://localhost:8000/building_map`.
- Added to tail of `start_fleet_all` and head of `stop_fleet_all`.

## Known issue: `/fleets` returns []
Even when `/fleet_states` ROS topic clearly publishes (`name: mir`,
`name: mir_mc_cssd` observed), the api-server's `/fleets` endpoint returns `[]`.
- Building map, doors, lifts ingest fine — proves rclpy bridge works.
- Hypothesis: QoS mismatch on `/fleet_states` or api-server populates fleet
  list only after receiving a `RobotState`/task event. Needs deeper look next
  session (check `api_server/ros/fleets.py` subscription QoS).
- Does not block dashboard investigation — map/doors/lifts already render.

Note: same session had the known MC-Linen first-boot scheduler race; only 2
of 3 fleets publish `/fleet_states` after a single stop+start.

## Next steps (next session)
1. Debug `/fleets` empty list — probably QoS / subscription setup in api_server.
2. Build React dashboard (adapt TTSH `configs/dashboard/{config-overrides.js,https-mock.js}` + `patches/patch_web_deps.sh`).
3. Add `start_dashboard` / `stop_dashboard` to `start_cgh_sim.sh`.
4. Verify browser UI at http://localhost:3000.

## Files added/changed
- `simulation/start_cgh_sim.sh`: `--no-web` flag, RMF_WEB_ROOT/API_SERVER_DIR/API_SERVER_PY globals, `start_api_server`/`stop_api_server`, wired into `start_fleet_all`/`stop_fleet_all`.
- `simulation/docs/phase5-dashboard-report.md` (this file).

No src/ edits. No commits.
