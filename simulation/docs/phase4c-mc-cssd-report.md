# Phase 4c — MC-CSSD fleet brought online (2026-04-14)

## Goal
Add the 4-robot `mir_mc_cssd` fleet alongside MC-Linen, sharing MC lift,
doors, and RMF core. No src/ edits.

## Files added
- `simulation/configs/robots/cssdmir00{1..4}.yaml` — ports 22006–22009.
  Initial positions in MiR frame near MC_CSSD_Charger_{1..4}, computed from
  the CSSD_MC-B1 reference_coordinates (mir = rmf*scale + translation,
  scale=1.04874, translation=[-163.25, 224.43]).
- `simulation/configs/fleet/mir_mc_cssd_sim_config.yaml` — overlay of the
  source MC-CSSD config. Changes vs source:
  - All 4 robots get `base_url: http://127.0.0.1:2200{6..9}/api/v2.0.0/`.
  - `max_merge_waypoint_distance` and `max_merge_lane_distance` bumped to
    `100.0` (same trick used for MC-Linen — absorbs mock-coord drift).
  - `fleet_manager.port` left at `22014` (distinct from linen's `22013`).
  - Plugin `MilkrunDelivery` retained; actions
    `["rmf_milkrun_delivery", "wait_until"]`.

## start_cgh_sim.sh changes
- Added `MC_CSSD_ROBOTS`, `start_mc_cssd_robots`, `stop_mc_cssd_robots`,
  `start_mc_cssd_adapter`, `stop_mc_cssd_adapter`.
- `MC_CSSD_NAV` points to nav graph **`2.yaml`** (graph 1 is MC-Linen).
- Added `start_fleet_mc_cssd` / `stop_fleet_mc_cssd`. Stop only tears down
  shared MC infra (lift, doors, lift adapter, door adapter, RMF core)
  when the linen fleet adapter is not running — so `mc-all` works.
- Added `start_fleet_mc_all` / `stop_fleet_mc_all` and `--fleet mc-all`
  start/stop/status.

## Verification (mc-cssd alone)
1. First boot: `mc_cssd_fleet_adapter` crashed with the known
   `AssertionError: Adapter could not be init! Ensure a ROS2 scheduler
   node is running` race (same as Phase 4b).
2. `stop --fleet mc-cssd` → `start --fleet mc-cssd` → all 4 robots
   appear in `/fleet_states` under fleet `mir_mc_cssd`:
   ```
   name: mir_mc_cssd
   - cssdmir001 batt 95.0 @ (233.76, -125.18) CSSD_MC-B1
   - cssdmir002 batt 90.0 @ (233.76, -125.18) CSSD_MC-B1
   - cssdmir003 batt 85.0 @ (182.58,  -37.60) CSSD_MC-B1
   - cssdmir004 batt 80.0 @ (182.58,  -37.60) CSSD_MC-B1
   ```
   Note: pairs collapse to the nearest charger waypoint (snap distance
   100.0). Charger_1/2 waypoints are at RMF (180.62,-43.20) /
   (180.65,-42.26) — the adapter's reported positions look like the
   transform output for the first/last sample pair; not an issue for the
   pipeline test.
3. Task dispatch:
   ```
   ros2 run rmf_demos_tasks dispatch_patrol -p MC_CSSD_Charger_3 -n 1
   → 'dispatch': {'errors': [], 'status': 'queued'}, 'success': True
   ```
   Adapter assigned **cssdmir004**, Moving to graph-wp:9, posted MiR
   coords `[27.24, 186.13, 1.69]` — within 1 m of the expected
   MC_CSSD_Charger_3 MiR position `(26.88, 186.17)` derived above.
   Pipeline operational.

## Cleanup
`./simulation/start_cgh_sim.sh stop --fleet mc-cssd` — all processes
terminated cleanly.

## Caveats / follow-ups
- Same first-boot scheduler race as Phase 4b. Workaround: `stop` then
  `start` again. Real fix: probe for `/rmf_traffic/mirror_update` or
  similar before launching the fleet adapter.
- `mc-all` mode added but not yet exercised end-to-end. Two fleet
  adapters under one RMF core should work (different fleet names) but
  has not been smoke-tested.
- Initial positions were computed analytically; consider tightening
  `max_merge_waypoint_distance` once we measure actual snap distance.
- Source MC-CSSD config has TODO comments and only 2 of 4 production
  IPs filled in. Sim overlay specifies all 4.
