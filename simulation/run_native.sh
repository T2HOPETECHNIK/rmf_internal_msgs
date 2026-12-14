#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /home/wailinn/project/cgh/cgh_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=14

SIM=/home/wailinn/project/cgh/cgh_ws/src/SNW-CGH/simulation
WS=/home/wailinn/project/cgh/cgh_ws
NAV="$WS/install/cgh_maps/share/cgh_maps/maps/updated_cgh_deploy/nav_graphs"
MISSIONS="$WS/src/SNW-CGH/cgh_adapters/missions/rmf_missions.json"
BUILDING_YAML="$WS/install/cgh_maps/share/cgh_maps/cgh/updated_cgh_deploy.building.yaml"
mkdir -p "$SIM/logs"

nc -z 127.0.0.1 1883 || sudo systemctl start mosquitto

# --- mocks ---
declare -A MIR_ROBOTS=(
  [mir001]=22001 [mir002]=22002 [mir003]=22003
  [LINDI-1]=22004 [LINDI-2]=22005
  [STERI-1]=22006 [STERI-2]=22007 [STERI-3]=22008 [STERI-4]=22009
  [ed_food_1]=22015 [ed_food_2]=22016
  [mir_porter_1]=22021 [mir_porter_2]=22022 [mir_porter_3]=22023 [mir_porter_4]=22024
)
for name in "${!MIR_ROBOTS[@]}"; do
  port="${MIR_ROBOTS[$name]}"
  python3 -u "$SIM/mock_robots/mock_mir_robot.py" --name "$name" --port "$port" \
    --config "$SIM/configs/robots/${name}.yaml" > "$SIM/logs/mock_robot_${name}.log" 2>&1 &
done

for n in medi_1 medi_2 medi_3 port_1 port_2 port_3 port_4; do
  python3 -u "$SIM/mock_robots/mock_flashbot_mqtt.py" --config "$SIM/configs/robots/${n}.yaml" > "$SIM/logs/mock_flashbot_${n}.log" 2>&1 &
done

# --- mock lift PLCs ---
python3 -u "$SIM/mock_lifts/mock_lift_plc.py" --config "$SIM/configs/lifts/mc_lift_lf002.yaml" > "$SIM/logs/mock_lift_mc.log" 2>&1 &
python3 -u "$SIM/mock_lifts/mock_lift_plc.py" --config "$SIM/configs/lifts/ot_lift_lf001.yaml" > "$SIM/logs/mock_lift_ot.log" 2>&1 &

# --- mock doors (combined) ---
python3 -u "$SIM/mock_doors/mock_door_mqtt.py" --config "$SIM/configs/doors/all_doors.yaml" > "$SIM/logs/mock_doors_all.log" 2>&1 &

# --- Swisslog mock (only if used) ---
python3 -u "$SIM/mock_swisslog/mock_swisslog_publisher.py" --config "$SIM/configs/swisslog/mock_swisslog.yaml" --rate 5 > "$SIM/logs/swisslog_mock.log" 2>&1 &

# --- Blanki mock robots + fleet adapter (updated_cgh_deploy building) ---
# use_rmf_core:=false / use_web:=false: this script already starts RMF core
# (step 3, common.launch.xml) and rmf-web is managed separately -- without
# these flags sim_blanki_robots.launch.py would start a second, conflicting
# RMF core and try to bind :8000 itself.
ros2 launch cgh_mock_robots sim_blanki_robots.launch.py \
  building:=updated_cgh_deploy use_rmf_core:=false use_web:=false \
  > "$SIM/logs/mock_blanki_robots.log" 2>&1 &

echo "Mocks launched, waiting 3s..."
sleep 3

# --- RMF core + trajectory server (single launch) ---
ros2 launch cgh common.launch.xml \
  config_file:="$BUILDING_YAML" \
  server_uri:="ws://localhost:8001/_internal" \
  initial_map:=CSSD_MC-B1 \
  headless:=true \
  bidding_time_window:=10.0 \
  > "$SIM/logs/rmf_core.log" 2>&1 &

echo "RMF core launched, waiting 15s for schedule + /map..."
sleep 15
ros2 topic list | grep -E '/map$|rmf_traffic/(mirror_update|schedule_inconsistency|registration)' || echo "WARN: schedule/map not seen yet"

# --- lift / door adapters ---
ros2 run cgh_lift_adapter cgh_lift_adapter -n cgh-mc-romi-lf002 -c "$SIM/configs/lift_adapters/mc_lift_sim.yaml" > "$SIM/logs/mc_lift_adapter.log" 2>&1 &
ros2 run cgh_lift_adapter cgh_lift_adapter -n cgh-mb-romi-lf001 -c "$SIM/configs/lift_adapters/ot_lift_sim.yaml" > "$SIM/logs/ot_lift_adapter.log" 2>&1 &
ros2 run cgh_door_adapter cgh_door_adapter -c "$SIM/configs/door_adapters/all_door_sim.yaml" > "$SIM/logs/all_door_adapter.log" 2>&1 &

# --- nav-graph patches (medication/portering only) ---
MEDICATION_NAV="$NAV/Medication.yaml"
PORTERING_NAV="$NAV/Portering.yaml"
sed -i -E 's/, ?mutex: [^,}]+//g; s/mutex: [^,}]+, ?//g; s/\{ ?mutex: [^,}]+ ?\}//g' "$MEDICATION_NAV"
sed -i -E 's/, ?mutex: [^,}]+//g; s/mutex: [^,}]+, ?//g; s/\{ ?mutex: [^,}]+ ?\}//g' "$PORTERING_NAV"
python3 - "$MEDICATION_NAV" <<'PY'
import sys, yaml
f = sys.argv[1]
doc = yaml.safe_load(open(f)) or {}
for v in doc["levels"]["CSSD_MC-B1"]["vertices"]:
    if len(v) >= 3 and isinstance(v[2], dict) and v[2].get("name") in {"Medi_Temp_Charger_1","Medi_Temp_Charger_2","Medi_Temp_Charger_3"}:
        v[2]["is_charger"] = True
yaml.safe_dump(doc, open(f, "w"), sort_keys=False)
PY
python3 - "$PORTERING_NAV" <<'PY'
import sys, yaml
f = sys.argv[1]
doc = yaml.safe_load(open(f)) or {}
for v in doc["levels"]["CSSD_MC-B1"]["vertices"]:
    if len(v) >= 3 and isinstance(v[2], dict) and v[2].get("name") in {"Port_Temp_Charger_1","Port_Temp_Charger_2","Port_Temp_Charger_3","Port_Temp_Charger_4"}:
        v[2]["is_charger"] = True
yaml.safe_dump(doc, open(f, "w"), sort_keys=False)
PY
python3 - "$PORTERING_NAV" <<'PY'
import sys, yaml
f = sys.argv[1]
doc = yaml.safe_load(open(f)) or {}
lanes = doc["levels"]["CSSD_MC-B1"].setdefault("lanes", [])
have = {(a, b) for a, b, *_ in lanes if isinstance(a, int) and isinstance(b, int)}
for a, b in ((6, 10), (10, 6)):
    if (a, b) not in have:
        lanes.append([a, b, {}])
yaml.safe_dump(doc, open(f, "w"), sort_keys=False)
PY

# --- fleet adapters ---
# OT (nav graph 0) — has a launch.xml wrapper
ros2 launch cgh cgh_fleet_adapter_mir.launch.xml \
  config_file:="$SIM/configs/fleet/ot_mir_sim_config.yaml" \
  nav_graph_file:="$NAV/0.yaml" \
  missions_file:="$MISSIONS" \
  server_uri:="ws://localhost:8001/_internal" \
  > "$SIM/logs/ot_fleet_adapter.log" 2>&1 &

# MC-Linen (graph 1)
ros2 run cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
  -c "$SIM/configs/fleet/mir_mc_linen_sim_config.yaml" -n "$NAV/1.yaml" -r "$MISSIONS" \
  --ros-args -p server_uri:=ws://localhost:8001/_internal > "$SIM/logs/mc_linen_fleet_adapter.log" 2>&1 &

# MC-CSSD (graph 2)
ros2 run cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
  -c "$SIM/configs/fleet/mir_mc_cssd_sim_config.yaml" -n "$NAV/CSSD.yaml" -r "$MISSIONS" \
  --ros-args -p server_uri:=ws://localhost:8001/_internal > "$SIM/logs/mc_cssd_fleet_adapter.log" 2>&1 &

# ED food (graph 5)
ros2 run cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
  -c "$SIM/configs/fleet/mir_ed_food_sim_config.yaml" -n "$NAV/ED-Food.yaml" -r "$MISSIONS" \
  --ros-args -p server_uri:=ws://localhost:8001/_internal > "$SIM/logs/ed_food_fleet_adapter.log" 2>&1 &

# mir_porter (graph 7) — new MiR-based portering fleet alongside flashbot_portering,
# supports rmf_milkrun_delivery (single pickup, multiple dropoff) via the same
# cgh_mc_fleet_adapter_mir + cgh_fleet_adapter_mir_actions plugin mechanism as CSSD.
ros2 run cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
  -c "$SIM/configs/fleet/mir_porter_sim_config.yaml" -n "$NAV/Portering.yaml" -r "$MISSIONS" \
  --ros-args -p server_uri:=ws://localhost:8001/_internal > "$SIM/logs/mir_porter_fleet_adapter.log" 2>&1 &

sleep 8   # let flashbot mocks be ready before their adapters connect

# Medication (graph 6)
ros2 run fleet_adapter_flashbot_full_control fleet_adapter \
  -c "$SIM/configs/fleet/flashbot_medication_sim_config.yaml" -n "$MEDICATION_NAV" \
  -e "$SIM/configs/fleet/flashbot_medication_sim.env" \
  --server_uri ws://localhost:8001/_internal > "$SIM/logs/medication_fleet_adapter.log" 2>&1 &

# Portering (graph 7)
ros2 run fleet_adapter_flashbot_full_control fleet_adapter \
  -c "$SIM/configs/fleet/flashbot_portering_sim_config.yaml" -n "$PORTERING_NAV" \
  -e "$SIM/configs/fleet/flashbot_portering_sim.env" \
  --server_uri ws://localhost:8001/_internal > "$SIM/logs/portering_fleet_adapter.log" 2>&1 &

# Swisslog (read-only, only if used)
ros2 run cgh_mc_fleet_adapter_mir read_only_fleet_driver \
  -c "$SIM/configs/swisslog/read_only_sim.yaml" -n "$NAV/Swisslog.yaml" \
  --ros-args -r /fleet_states:=/read_only_fleet_states > "$SIM/logs/swisslog_driver.log" 2>&1 &
ros2 run rmf_fleet_adapter read_only --ros-args \
  -r __node:=read_only_bots_fleet_adapter -r /fleet_states:=/read_only_fleet_states \
  -p fleet_name:=read_only_bots -p linear_velocity:=0.5 -p angular_velocity:=0.6 \
  -p linear_acceleration:=0.75 -p angular_acceleration:=2.0 -p footprint_radius:=0.9 \
  -p vicinity_radius:=1.2 -p battery_voltage:=12.0 -p battery_capacity:=24.0 \
  -p battery_charging_current:=5.0 -p mass:=20.0 -p inertia:=10.0 \
  -p friction_coefficient:=0.22 -p ambient_power_drain:=20.0 -p tool_power_drain:=0.0 \
  -p delay_threshold:=5.0 -p discovery_timeout:=60.0 > "$SIM/logs/swisslog_fleet_adapter.log" 2>&1 &

# --- lane closure supervisors ---
ros2 run cgh_mc_fleet_adapter_mir lane_closure --config_file "$SIM/configs/fleet/mir_mc_linen_sim_config.yaml" --nav_graph "$NAV/1.yaml" > "$SIM/logs/lane_closure_mc_linen.log" 2>&1 &
ros2 run cgh_mc_fleet_adapter_mir lane_closure --config_file "$SIM/configs/fleet/mir_mc_cssd_sim_config.yaml" --nav_graph "$NAV/CSSD.yaml" > "$SIM/logs/lane_closure_mc_cssd.log" 2>&1 &
ros2 run cgh_mc_fleet_adapter_mir lane_closure --config_file "$SIM/configs/fleet/ot_mir_sim_config.yaml" --nav_graph "$NAV/0.yaml" > "$SIM/logs/lane_closure_ot.log" 2>&1 &

# --- mock task handlers ---
MOCK_HANDLER_GUIDS="ED_Food_Clean_Pickup,ED_Food_Dirty_Dropoff,ED_Food_Clean_Dropoff,ED_Food_Dirty_Pickup,Food_Port_Medi_hold_Pickup,Food_Port_Medi_hold_Dropoff,Medi_Pickup,MB_B1_Pharmacy_Dropoff,Port_Pickup,Xray_Port_Dropoff,Lab_Port_Dropoff,GS_Lot_1_Pickup,GS_Lot_1_Dropoff,GS_Lot_2_Pickup,GS_Lot_2_Dropoff,MB_B1_RH_Pickup,MB_B1_RH_Dropoff,MB_B1_Pharmacy_Pickup,MB_B1_Pharmacy_Dropoff,Port_Demo_Pickup,Port_Demo_Dropoff,Port_Demo_2_Pickup,Port_Demo_2_Dropoff" \
  python3 "$SIM/mock_handlers/mock_handlers.py" > "$SIM/logs/mock_handlers.log" 2>&1 &

echo "All components launched. Logs in $SIM/logs/"
