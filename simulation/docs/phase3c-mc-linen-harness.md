# Phase 3c — MC-Linen Simulation Harness

## What was created

### Mock components (under `simulation/`)
- `mock_robots/mock_mir_robot.py` — FastAPI MiR250 REST mock. Endpoints mounted
  under both `/` and `/api/v2.0.0/`. Covers status, missions, mission_queue,
  registers, maps, positions, io_modules, footprints, docking_offsets, wifi,
  users. Async mission worker does 1.5 m/s linear interpolation, supports
  cancel. Battery drain on motion. Mission lifecycle Pending → Executing →
  Done/Aborted. Supports CGH MC missions: rmf_move, rmf_dock_and_charge,
  rmf_localize, rmf_dock_to_cart, rmf_pickup_cart, rmf_dropoff_cart,
  rmf_exit_lot, rmf_move_to_position, rmf_update_footprint, rmf_wait.
- `mock_lifts/mock_lift_plc.py` — MQTT PLC mock for ORIO lift. Configurable.
  Modes NORMAL/OOS/FIRE/EMERGENCY/AGV/OFFLINE. 10s travel. Starts HUMAN/NORMAL,
  switches AGV on control acquisition. front_door=1 in AGV when at destination.
- `mock_doors/mock_door_mqtt.py` — MQTT door server. Subscribes request topics,
  responds immediately on open/close, publishes periodic door_state at 1Hz.

### Configs
- `configs/robots/mir004.yaml`, `mir005.yaml` — ports 22004/22005, start CSSD_MC-B1
- `configs/lifts/mc_lift_lf002.yaml` — 5 floors B1..L4, 10s travel
- `configs/doors/mc_doors.yaml` — 28 MC doors (see note)
- `configs/fleet/mir_mc_linen_sim_config.yaml` — sim overlay; mir004/mir005
  ACTIVE via 127.0.0.1:2200{4,5}
- `configs/lift_adapters/mc_lift_sim.yaml` — server_url localhost
- `configs/door_adapters/mc_door_sim.yaml` — copy of source with
  cghromivsapp01 → localhost, mock:True

### Orchestrator
- `start_cgh_sim.sh` — supports start|stop|status|restart with `--fleet
  mc-linen|mc-cssd|ot|all` (default mc-linen) and `--no-rmf-core`. PIDs in
  `logs/pids/`, logs in `logs/`. chmod +x applied.

## Issues / discrepancies

1. **mir004/mir005 missing from source config.** Source
   `mir_mc_linen_config.yaml` lists only `mir003` (uncommented / active). Per
   CLAUDE.md the MC-Linen fleet is 2× MiR250 (mir004/mir005 / LINDI-1,
   LINDI-2). The sim overlay creates mir004 and mir005 by pattern — **needs
   verification** that actual robot names used in deployment match, and the
   real base_url/credentials. The listed open question in CLAUDE.md
   ("MC-Linen config says 'mir003' vs docs saying mir004/mir005") is confirmed
   by this phase.
2. **Door count.** Spec says 31 MC doors; source `mc_door_adapter_config.yaml`
   actually defines **28 doors** (dr004 .. dr031, but some numbers in the
   range do not exist — counted 28 entries). `configs/doors/mc_doors.yaml`
   reflects the 28 actually in the source config. The file footer comment
   notes this.
3. **RMF core launch not wired.** start_cgh_sim.sh stubs `start_rmf_core`,
   `start_mc_lift_adapter`, `start_mc_door_adapter`,
   `start_mc_linen_adapter` as log-only placeholders — Phase 3c deliberately
   covers the mock harness only. Integration with
   `src/SNW-CGH/cgh/launch/*.launch.xml` is a Phase 3d concern.

## Smoke test

Started `mock_mir_robot.py --name test --port 22099` with no config.
- `GET /api/v2.0.0/status` → `200` with full status JSON
  (state_id=3 Ready, battery 100, map_id=map_mc_b1_guid, pos 5,5).
- `GET /status` → same payload (dual-mount works).
- `GET /api/v2.0.0/maps` → full 5-map array.

Python syntax: `ast.parse` over all three mock scripts → **OK**.
`start_cgh_sim.sh` is executable.

## Files written
```
simulation/mock_robots/mock_mir_robot.py
simulation/mock_lifts/mock_lift_plc.py
simulation/mock_doors/mock_door_mqtt.py
simulation/configs/robots/mir004.yaml
simulation/configs/robots/mir005.yaml
simulation/configs/lifts/mc_lift_lf002.yaml
simulation/configs/doors/mc_doors.yaml
simulation/configs/fleet/mir_mc_linen_sim_config.yaml
simulation/configs/lift_adapters/mc_lift_sim.yaml
simulation/configs/door_adapters/mc_door_sim.yaml
simulation/start_cgh_sim.sh
simulation/docs/phase3c-mc-linen-harness.md
```
