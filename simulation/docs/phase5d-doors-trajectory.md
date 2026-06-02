# Phase 5d — Door handshake + trajectory server (2026-04-15)

## Problems fixed
1. **Doors stuck CLOSED under `--fleet all`**: MC and OT door adapters both
   use hardcoded MQTT client id `cgh_door_adapter` (in `DoorClientAPI.py`,
   src/ — not editable). When both run concurrently the broker kicks one off
   every ~1s with rc=7, so read/open/close requests were flaky and doors
   never confirmed OPEN. Robots (e.g. LINDI-1 at dr009) stalled.
2. **Door mode "UNKNOWN" on dashboard**: same root cause — when adapter is
   disconnected from the broker, `door_states[id]` stays None and
   `get_mode()` returns MODE_OFFLINE (3); dashboard renders 3 as "UNKNOWN".
3. **No trajectory lines on dashboard**: `rmf_visualization` (schedule
   visualizer WebSocket on port 8006) was never launched.

## Fix (simulation-side only, no src/ edits)
- New combined door configs:
  - `configs/doors/all_doors.yaml` (31 doors: MC 28 + OT 3)
  - `configs/door_adapters/all_door_sim.yaml` (same split, adapter-side)
- `mock_doors/mock_door_mqtt.py`: MQTT client id is now `mock_doors_cgh_{pid}`
  (previously hardcoded `mock_doors_cgh_mc` — would collide if two mock
  door servers ran at once). Config may override via `mqtt_client_id`.
- `start_cgh_sim.sh`:
  - `start_fleet_all` / `stop_fleet_all` now launch ONE combined door
    adapter (`all_door_adapter`) + ONE combined mock (`mock_doors_all`)
    instead of separate MC and OT ones. Eliminates client-id collision.
  - New `start_trajectory_server` / `stop_trajectory_server` runs
    `ros2 launch rmf_visualization visualization.launch.xml headless:=true
    map_name:=CSSD_MC-B1`. Wired into every fleet's start/stop (linen,
    cssd, mc-all, ot, all).
  - Per-fleet modes (mc-linen / mc-cssd / ot) already only run a single
    door adapter each, so their door path is unchanged except for the
    trajectory server addition.

## Verification (2026-04-15)
- `/door_states` publishes 0 (CLOSED) for all 31 doors; no MODE_OFFLINE.
- Manual test on `cgh-mc-b1romi-dr009`:
  - Publish DoorRequest MODE_OPEN → adapter log "Requesting door open" →
    mock log "-> OPEN" → `/door_states` value transitions 0 → 2.
  - Publish DoorRequest MODE_CLOSED → adapter "Close Command" → mock
    "-> CLOSED" → `/door_states` value back to 0.
- End-to-end patrol: `dispatch_patrol -p MC_Linen_19 -F mir_mc_linen
  -R LINDI-1`. Fleet adapter emits "Opening door [cgh-mc-b1romi-dr009]",
  door opens, LINDI-1 proceeds past (new nav command issued immediately
  after door open confirms). Previously stuck at Linen_Store_Exit_Point.
- `curl http://localhost:8006` returns HTTP 426 (Upgrade Required) —
  schedule_visualizer WebSocket is live. Dashboard `.env` already points
  to `ws://localhost:8006`.
- `/fleets` returns all 3 fleets: `mir_mc_linen` (LINDI-1/2),
  `mir_mc_cssd` (STERI-1..4), `mir` (mir001..3) = 9 robots.
- Door adapter MQTT: after killing stale MC/OT adapter processes from the
  previous run, the all_door_adapter ran 2+ minutes without a single
  disconnect (was cycling every 1s before).

## Gotchas
- **Stale PIDs after upgrading**: if you had MC/OT door adapters running
  from before this patch, a normal stop may not clean them (PID files
  were for the old adapter names). Use
  `pkill -9 -f mc_door_sim.yaml; pkill -9 -f ot_door_sim.yaml` and remove
  `logs/pids/{mc,ot}_door_adapter.pid` before the next `start --fleet all`.
- `mc-linen` and `ot` (and other single-fleet modes) keep their own door
  adapter configs — the combined adapter is only used under `--fleet all`.
- `map_name` for visualization is hardcoded to `CSSD_MC-B1`; the dashboard
  switches maps client-side, so this only affects rviz (which is headless).
