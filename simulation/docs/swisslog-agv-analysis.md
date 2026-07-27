# Swisslog AGV Integration Analysis

## Overview
Swisslog AGVs (OTSAW) are hospital logistics AGVs integrated into RMF as a
**read-only fleet**. They are externally controlled by the Swisslog fleet
controller; RMF only observes them for traffic visualization and separation.

## Architecture

```
Swisslog controller --UDP JSON--> swisslog_mqtt_server.py
                                    |
                                    v (MQTT publish, localhost:1883)
                             orio/read_only_state (user orio / oriopw)
                                    |
                                    v
                           read_only_fleet_driver  (cgh_mc_fleet_adapter_mir)
                                    |
                                    v
                          /fleet_states (fleet_name: read_only_bots)
                                    |
                                    v
                         rmf_fleet_adapter control_type=read_only
```

* Production UDP: MB zone port 11301, IB zone port 11300.
* MQTT: single shared topic `orio/read_only_state`. All robots keyed inside
  one JSON payload as `robots: [ {id, ...}, ... ]`.
* No per-robot IP/port (unlike MiR). No command channel from RMF back.
* In sim, a recorded path JSON is replayed by a publisher, bypassing the
  Swisslog controller entirely.

## MQTT JSON schema (what the driver expects)

Topic `orio/read_only_state`, QoS 0:

```json
{"robots": [{
  "id": "cgh-romi-swisslog-MB-1",
  "name": "swisslog_ReadOnly",
  "batteryLevel": 95,
  "currentPose": {"x": 218.16, "y": -107.53, "orientation": 0.0, "level": 1},
  "currentNode": {"name": "after_lift_RDU"},
  "checkpoints": [
    {"name": "after_bend", "x": 211.59, "y": -105.42, "orientation": 0.0, "level": 1}
  ]
}]}
```

Key facts from `read_only_fleet_driver.py`:

* Filter `if 'cgh-romi-swisslog-MB' not in str(robot['id']): continue` — the
  id MUST contain that substring.
* `currentPose.level` is cast to `str` and mapped via `conversions.map`
  (e.g. `"1"` -> `CSSD_MC-B1`).
* `currentPose.orientation` in degrees; converted to radians.
* `checkpoints[*]` same shape plus a `name`.
* `currentNode.name` used only for renal-area direction detection — safe to
  omit.

## Launch: `cgh_read_only.launch.xml`

1. `read_only_fleet_driver` (cgh_mc_fleet_adapter_mir) — MQTT -> /fleet_states.
2. `rmf_fleet_adapter/fleet_adapter.launch.xml` with
   `control_type=read_only`, `fleet_name=read_only_bots`.
3. (sim only) `read_only_publisher` — replays recorded path.
4. (sim only) `rmf_demos_fleet_adapter/fleet_manager` — unused by us.

## Nav graphs

* Production: `cgh_maps/maps/cgh_deploy/nav_graphs/2.yaml`.
* Sim ref: `cgh_maps/maps/cgh_sim_1/nav_graphs/4.yaml` (not on this host).
* Available on this host: `cgh_maps/maps/cgh_deploy/nav_graphs/4.yaml`.

## Differences vs MiR

| Axis           | MiR adapter            | Swisslog read-only          |
|----------------|------------------------|-----------------------------|
| Direction      | RMF -> robot (command) | Robot -> RMF (observe only) |
| Protocol       | HTTPS REST per robot   | Shared MQTT topic           |
| Spawn          | 1 proc / robot         | 1 publisher, N in array     |
| Tasks          | RMF issues missions    | None; pure telemetry        |
| Mock pattern   | FastAPI per robot      | One MQTT publisher total    |
| IDs            | IP-addressable         | String key in JSON array    |

## Integration plan (simulation side only, no src/ edits)

* Mock publisher `simulation/mock_swisslog/mock_swisslog_publisher.py` pubs
  to `orio/read_only_state` at ~5 Hz. Optional replay from
  `read_only_path_multi_agv.json`.
* Sim config overlay `simulation/configs/swisslog/read_only_sim.yaml`
  mirrors source `read_only_config.yaml` with identity reference coords.
* `start_cgh_sim.sh` additions: `start/stop_swisslog_mock`,
  `start/stop_swisslog_adapter` (launches `cgh_read_only.launch.xml` with
  `use_sim_time:=true`), new `--fleet swisslog`, hooks in fleet_all.
* Reuses existing Mosquitto on :1883. No new ports.

## Results (appended below)


## Results (verified 2026-04-15)

End-to-end run `./simulation/start_cgh_sim.sh start --fleet swisslog`:

* `swisslog_mock` connects to Mosquitto (rc=0), publishes 2-robot payload
  at 5 Hz to `orio/read_only_state`. Verified 13 msgs in 2.5 s.
* `swisslog_driver` (read_only_fleet_driver) connects, receives MQTT, and
  publishes `/fleet_states name=read_only_bots` with both
  `cgh-romi-swisslog-MB-1` and `-3` at their configured poses on
  `CSSD_MC-B1`.
* `swisslog_fleet_adapter` (rmf_fleet_adapter control_type=read_only)
  starts, registers to the traffic schedule, and mirrors updates.

### Blocked / known limits

* `/fleets` (rmf-web API) does NOT include `read_only_bots`. RMF's
  read-only adapter does not push state to the api-server `_internal`
  websocket the way the easy_full_control adapters do. Use
  `/fleet_states` (ROS) directly. Not fixable simulation-side.
* The `-n` nav graph path uses `cgh_maps/maps/cgh_deploy/nav_graphs/4.yaml`
  (what is installed on this host). The upstream sim launch file expects
  `cgh_sim_1/nav_graphs/4.yaml` which isn't present locally.
* Driver logs per-tick warnings `Current node not in any lists` — these
  are the renal-area direction detector rejecting our synthetic
  waypoints. Harmless for the observation use case.

### No src/ edits
All work is under `simulation/` (the `src/SNW-CGH/simulation/` real path).
No changes to adapters or source packages. `cgh_mc_fleet_adapter_mir`
already exported `read_only_fleet_driver` so no rebuild was needed.
