# Phase 4d — OT fleet online

## Goal
Bring up the OT fleet (3× MiR200: mir001/mir002/mir003) alongside the existing
MC-Linen and MC-CSSD fleets. OT has its own lift (cgh-mb-romi-lf001) and 3 doors
(dr001-dr003). RMF core is shared with the MC fleets.

## Files added
- `simulation/configs/robots/mir001.yaml`
- `simulation/configs/robots/mir002.yaml`
- `simulation/configs/robots/mir003.yaml`
- `simulation/configs/fleet/ot_mir_sim_config.yaml`
- `simulation/configs/lifts/ot_lift_lf001.yaml`
- `simulation/configs/doors/ot_doors.yaml`
- `simulation/configs/lift_adapters/ot_lift_sim.yaml`
- `simulation/configs/door_adapters/ot_door_sim.yaml`

## start_cgh_sim.sh changes
- Added `OT_*` variables: `OT_NAV` → `nav_graphs/0.yaml`, fleet/lift/door configs,
  and `OT_ROBOTS=(mir001:22001 mir002:22002 mir003:22003)`.
- New functions: `start_ot_robots`, `stop_ot_robots`, `start_ot_lift`,
  `stop_ot_lift`, `start_ot_doors`, `stop_ot_doors`, `start_ot_lift_adapter`,
  `stop_ot_lift_adapter`, `start_ot_door_adapter`, `stop_ot_door_adapter`,
  `start_ot_adapter` (uses package `cgh_fleet_adapter_mir`, not the mc variant;
  CLI uses `-a` for missions, not `-r`), `stop_ot_adapter`.
- New dispatchers: `start_fleet_ot` / `stop_fleet_ot` (shared RMF core only torn
  down if no MC adapter is still running), `start_fleet_all` / `stop_fleet_all`
  (linen + cssd + ot).
- Case branches for `start`, `stop`, `status` updated to handle `ot` and `all`.
- New `status_fleet_ot`.

## Port table
| Fleet     | Robots                 | Ports        | Fleet manager |
|-----------|------------------------|--------------|---------------|
| MC-Linen  | mir004, mir005         | 22004-22005  | 22013         |
| MC-CSSD   | cssdmir001-004         | 22006-22009  | 22014         |
| OT        | mir001, mir002, mir003 | 22001-22003  | 22012         |

## Initial positions
Using raw nav-graph RMF coords from `nav_graphs/0.yaml` with
`max_merge_waypoint_distance: 100.0` and `max_merge_lane_distance: 100.0` to
absorb drift — same trick as MC fleets. All three chargers live on
`CSSD_OT-L3` (map name "CGH MOT Level 3").

- mir001 → 24V_Charger_1 @ (145.30, -50.68)
- mir002 → 24V_Charger_2 @ (144.84, -51.87)
- mir003 → 24V_Charger_3 @ (144.71, -54.05)

## Verification (to fill in after running)
```bash
cd ~/CGH_Sim/simulation
./start_cgh_sim.sh start --fleet ot
./start_cgh_sim.sh status --fleet ot
source /opt/ros/humble/setup.bash && source ../install/setup.bash
ros2 topic echo /fleet_states --once   # expect fleet "mir" with mir001-3
ros2 topic echo /lift_states --once    # cgh-mb-romi-lf001 present
ros2 topic echo /door_states --once    # 3 OT doors CLOSED
./start_cgh_sim.sh stop --fleet ot

# Full stack
./start_cgh_sim.sh start --fleet all
./start_cgh_sim.sh status --fleet all
./start_cgh_sim.sh stop --fleet all
```

## Cleanup
`./start_cgh_sim.sh stop --fleet ot` — stops OT robots/lift/doors/adapters; leaves
RMF core up if MC fleets are still running.

## Caveats
- Mock robot's `MAPS_BY_NAME` dict only knows the MC map names. The OT level
  names ("CGH MOT Level 3", "CGH MOT Basement 1") pass through as literal map
  guids in the mock's state — harmless for RMF-side bringup but the dict could
  be extended in a later phase.
- Initial positions use raw RMF coords (not nudged-transformed MiR frame).
  Relies on `max_merge=100.0` to register. Same approach as MC-Linen/MC-CSSD.
- OT adapter source config sets `finishing_request: charge` and
  `account_for_battery_drain: True` — retained verbatim. If first-boot behavior
  differs from MC fleets, may need tweaking.
- Same first-boot scheduler race as 4b/4c may apply (workaround: stop then
  start once).
- No src/ edits were made. No git commits made.
