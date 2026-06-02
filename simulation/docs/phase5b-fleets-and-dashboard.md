# Phase 5b — /fleets fix + React dashboard

Date: 2026-04-15

## /fleets fix

### Root cause
api-server (rmf-web) does **not** subscribe to `/fleet_states` over ROS2.
Fleet state reaches the api-server via a websocket push from each fleet
adapter. Endpoint: `ws://<host>:8000/_internal`. Without `server_uri`, the
adapter never pushes and `/fleets` stays `[]`. Map/doors/lifts work because
those routes use the rclpy bridge in `gateway.py`.

### Fix
Pass `server_uri` to each fleet adapter in `start_cgh_sim.sh`:
- OT (`cgh_fleet_adapter_mir`) accepts `-s <uri>` CLI flag.
- MC-Linen / MC-CSSD (`cgh_mc_fleet_adapter_mir`) — no `-s` CLI; pass via
  ROS param: `--ros-args -p server_uri:=ws://localhost:8000/_internal`.

Also moved `start_api_server` to run before adapters so the ws endpoint is
up when they connect.

### Verification
```
curl -s http://localhost:8000/fleets | python3 -c "..."
[('mir_mc_linen', ['mir004','mir005']),
 ('mir_mc_cssd', ['cssdmir001'..'004']),
 ('mir',         ['mir001','mir002','mir003'])]
```

## Dashboard

CGH rmf-web dashboard builds and runs **without** TTSH's patches
(no three-mesh-bvh downgrade, no https-mock, no config-overrides).
Plain `react-scripts start` works on Node 22 with
`NODE_OPTIONS=--openssl-legacy-provider`.

### `start_dashboard` in start_cgh_sim.sh
```
cd src/rmf-web/packages/dashboard
DISABLE_ESLINT_PLUGIN=true TSC_COMPILE_ON_ERROR=true \
  GENERATE_SOURCEMAP=false NODE_OPTIONS=--openssl-legacy-provider \
  BROWSER=none setsid npx react-scripts start
```
- Reads existing `.env`: `REACT_APP_RMF_SERVER=http://localhost:8000`,
  `REACT_APP_TRAJECTORY_SERVER=ws://localhost:8006`.
- First build ~15–20s, dashboard responds on http://localhost:3000.
- Gated by `--no-web` flag.
- Wired into tail of `start_fleet_all`; `stop_fleet_all` stops it first.

## Files changed
- `simulation/start_cgh_sim.sh`:
  - All 3 fleet adapter launches now pass `server_uri`.
  - `start_api_server` moved before adapters in `start_fleet_all`.
  - New `start_dashboard` / `stop_dashboard` + `DASHBOARD_DIR` global.

No `src/` edits. No commits.
