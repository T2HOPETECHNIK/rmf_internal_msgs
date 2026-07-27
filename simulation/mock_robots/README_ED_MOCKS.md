# CGH simulation — mock robots

All simulation is started via **`start_cgh_sim.sh`** (single entry point).

Default `./start_cgh_sim.sh start` runs **`all`** fleets (includes MB-B1 plus LINDI/STERI/OT/Swisslog).
Use `--fleet mb-b1` (or `ed-food` / `medication`) to run only ED basement slices.

## Fleets

| Fleet flag | Robots | Adapter | Nav graph |
|------------|--------|---------|-----------|
| `ed-food` | ed_food_1, ed_food_2 (MiR HTTP) | mir_ed_food | 5 |
| `medication` | medi_1..03 (Flashbot MQTT) | flashbot_medication | 6 |
| `mb-b1` | food + medication + portering | ed-food + medication + portering adapters | 5 + 6 + 7 |
| `all` *(default)* | above + legacy MC/OT/Swisslog | all wired in `start_fleet_all` | — |

| Role | Count | Hardware | Notes |
|------|-------|----------|-------|
| **STERIS** | 4 | MiR | `start_cgh_sim.sh --fleet mc-cssd` |
| **Medication** | 3 | Flashbot | medi_1..medi_3; `flashbot_medication` adapter (graph 6) |
| **Portering** | 4 | Flashbot | port_1..port_4; `flashbot_portering` adapter (graph 7) |
| **Food** | 2 | MiR | ed_food_1/ed_food_2 on ED food route |

## Robot naming

| RMF name | Role | Config |
|----------|------|--------|
| medi_1, medi_2 | MED-1, MED-2 | `configs/robots/medi_1.yaml` … |
| medi_3 | MED-3 | `configs/robots/medi_3.yaml` |
| port_1 … port_4 | PORT-1 … PORT-4 | `configs/robots/port_1.yaml` … |
| ed_food_1, ed_food_2 | ED food | `configs/robots/ed_food_1.yaml`, `ed_food_2.yaml` |

## `waypoints.yaml`

Name → `{x, y}` lookup for MQTT Flashbot mocks when the adapter sends `rmf/goto` with a waypoint name. Food MiRs do not use this file.

## Scripts

| File | Purpose |
|------|---------|
| `../start_cgh_sim.sh` | **Start/stop everything** |
| `mock_flashbot_mqtt.py` | Pudu-style MQTT mock |
| `mock_mir_robot.py` | MiR HTTP mock (food + MC fleets) |

## Quick start

```bash
cd src/SNW-CGH/simulation

# Full sim (default — includes MB-B1 + LINDI/STERI/OT/Swisslog)
./start_cgh_sim.sh start

# ED basement only (lighter)
./start_cgh_sim.sh start --fleet mb-b1

# ED food only
./start_cgh_sim.sh start --fleet ed-food

# Medication only
./start_cgh_sim.sh start --fleet medication

# MC CSSD (STERIS)
./start_cgh_sim.sh start --fleet mc-cssd
```

Configs: `configs/fleet/mir_ed_food_sim_config.yaml`, `configs/fleet/flashbot_medication_sim_config.yaml`
