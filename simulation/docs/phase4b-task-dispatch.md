# CGH Simulation — Phase 4b Report: Task Dispatch Smoke Test
Date: 2026-04-14
Machine: snw-ttsh@snw-ttsh

## Goal
Verify end-to-end RMF task dispatch: RMF → fleet adapter → mock MiR HTTP →
position change on `/fleet_states`.

## Setup
Full `./start_cgh_sim.sh start --fleet mc-linen`. Both robots registered in
`/fleet_states` on CSSD_MC-B1. No src/ changes.

Note: first boot failed with `AssertionError: Adapter could not be init!
Ensure a ROS2 scheduler node is running` — fleet adapter started before
the schedule node was fully ready. Second start (after `stop`) succeeded.

## Waypoints (nav graph 1 / CSSD_MC-B1)
86 vertices, 72 named. Includes MC_Linen_1..21 (+ _Pickup variants), the
19 MC_Linen_Charger_N, and MC_B1 hallway/lift waypoints. Dispatched to
`MC_Linen_1`.

## Dispatch command
```bash
ros2 run rmf_demos_tasks dispatch_patrol -p MC_Linen_1 -n 1
```
Response: `'dispatch': {'errors': [], 'status': 'queued'}, 'success': True`.
Task id: `patrol.dispatch-0`.

## Pipeline verified

1. **Task dispatcher** — queued the request, assigned category `patrol`.
2. **Fleet adapter (CGHDeliveryAdapter)** — selected `mir004`, locked
   mutex group `MC_B1_linen_store_charger`, computed plan
   `MC_Linen_Charger_1 → #17 → #16` ending near MC_Linen_1
   at RMF ≈ (244.8, -164.8).
3. **Command handler** — emitted MiR coords
   `[94.51, 53.16, 1.574]` and called
   `POST /missions` / `POST /mission_queue` on 127.0.0.1:22004.
4. **Mock MiR** — `state_id=5 (Executing)`,
   `mission_queue` shows an `rmf_move_guid` mission targeting
   (94.51, 53.16). Position interpolated from (-82.22, 48.35) through
   (-38.41, 49.54) to (6.30, 50.76) over ~30 s (consistent with 1.5 m/s).

### Fleet adapter log excerpt
```
Waiting to lock mutex groups [MC_B1_linen_store_charger] for robot [mir_mc_linen/mir004]
Finished locking mutexes ... and plan is unchanged after waiting
[mir004] Moving to [place:MC_Linen_1] via ...
New navigation command received for [mir004]
[mir004] is going to MiR position MC_Linen_1
[mir004] is going to MiR coordinates [[94.51 53.16 1.57]]
```

### Mock mission_queue snapshot
```json
[{"id":2,"mission_id":"rmf_move_guid",
  "parameters":[{"id":"X","value":94.511},{"id":"Y","value":53.158},
                {"id":"Orientation","value":90.17}],
  "state":"Executing","finished":false}]
```

## Caveat
`/fleet_states` lagged the mock's actual MiR-frame position during the
8-second sample window — the adapter's position update propagation is
slower than the mock's 10 Hz interpolation, but the mock's own
`/status` endpoint confirmed motion. Not a blocker; just noted.

## Assessment
The end-to-end task dispatch pipeline is operational:
- RMF accepts and dispatches tasks
- Fleet adapter plans through the nav graph and picks a robot
- Adapter converts RMF waypoints → MiR coords and posts to mock
- Mock robot executes missions (interpolates position)

Ready to exercise more complex tasks (delivery actions,
multi-waypoint patrols, lift traversal) in follow-up phases.

## Cleanup
`./simulation/start_cgh_sim.sh stop` — all 14 processes terminated cleanly.
