#!/bin/bash
#
# CGH Simulation Orchestrator — demo PC MiR variant (start_cgh_sim_mir_pc.sh)
#
# Intended for the demo machine workspace ~/cgh_sim_ws (not ~/cgh_ws).
# Uses ROS_DOMAIN_ID=30 to avoid clashing with the dev PC (domain 77).
#
# Like start_cgh_sim_pc.sh, but the basement medication/portering mocks run on
# the MiR HTTP pipeline (mock_mir_robot.py + cgh_mc_fleet_adapter_mir) as fleets
# "medic" (graph 6, :22018-:22020) and "porter" (graph 7, :22021-:22024), so RMF
# handles deconfliction natively. The flashbot path is left untouched in
# start_cgh_sim_pc.sh.
#
# Usage:
#   ./start_cgh_sim_mir_pc.sh start   [--fleet ...] [--no-rmf-core] [--no-web] [--no-delivery-log]
#   ./start_cgh_sim_mir_pc.sh stop    [--fleet ...]
#   ./start_cgh_sim_mir_pc.sh status  [--fleet ...]
#   ./start_cgh_sim_mir_pc.sh restart [--fleet ...]
#
# Default --fleet is all (MC linen, MC CSSD, OT, Swisslog, MB-B1 basement).
# Pass --fleet <name> to start only that slice (e.g. mb-b1, mc-linen).
#
# Optional env overrides (non-standard layout on demo PC):
#   CGH_SIM_WORKSPACE=~/cgh_sim_ws   colcon workspace root (auto-detected if unset)
#   RMF_WEB_ROOT=~/cgh_sim_ws/src/rmf-web
#   SCAS_DIR=~/cgh_sim_ws/src/smart_cart_api_server

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_ROOT="$(dirname "$SCRIPT_DIR")"
# Resolves to the colcon workspace root (e.g. ~/cgh_sim_ws when repo is at
# ~/cgh_sim_ws/src/SNW-CGH/simulation/).
WORKSPACE_ROOT="${CGH_SIM_WORKSPACE:-$(cd "$SCRIPT_DIR/../../.." && pwd)}"
LOG_DIR="$SCRIPT_DIR/logs"
PID_DIR="$SCRIPT_DIR/logs/pids"

# Use CycloneDDS for ALL ROS2 processes in this simulation. FastDDS (the
# default) fails to serialize the large CGH BuildingMap message ("sequence size
# exceeds remaining buffer"), so the api_server never receives the building map
# and the dashboard shows a stale or empty map.  All ROS nodes in the same
# session must share the same RMW implementation.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Demo PC domain — isolated from the dev machine (domain 77) and default LAN traffic.
# ROS_LOCALHOST_ONLY=1 would also work but breaks CycloneDDS because the
# loopback interface (lo) is not multicast-capable, causing DDS participant
# discovery failures and rmf_visualization to crash on startup.
export ROS_DOMAIN_ID=30

FLEET="all"
NO_RMF_CORE=false
NO_WEB=false
NO_DELIVERY_LOG=false
DELIVERY_TIMING_DIR="$LOG_DIR/delivery_timing"
DELIVERY_LOGGER_SCRIPT="$SCRIPT_DIR/scripts/delivery_task_logger.py"

COMMAND="${1:-help}"
shift || true
while [[ $# -gt 0 ]]; do
    case "$1" in
        --fleet)        FLEET="$2"; shift 2 ;;
        --no-rmf-core)  NO_RMF_CORE=true; shift ;;
        --no-web)       NO_WEB=true; shift ;;
        --no-delivery-log) NO_DELIVERY_LOG=true; shift ;;
        *)              echo "Unknown flag: $1"; exit 1 ;;
    esac
done

log() { echo "[$(date '+%H:%M:%S')] $*"; }

save_pid()      { echo "$2" > "$PID_DIR/$1.pid"; }
kill_by_pid()   {
    local pf="$PID_DIR/$1.pid"
    [[ -f "$pf" ]] || return 0
    local pid; pid=$(cat "$pf")
    if kill -0 "$pid" 2>/dev/null; then
        kill -- -"$pid" 2>/dev/null || kill "$pid" 2>/dev/null || true
        log "Stopped $1 (PID $pid)"
    fi
    rm -f "$pf"
}
check_pid() {
    local pf="$PID_DIR/$1.pid"
    if [[ -f "$pf" ]]; then
        local pid; pid=$(cat "$pf")
        if kill -0 "$pid" 2>/dev/null; then
            echo "  $1: RUNNING (PID $pid)"; return 0
        else
            echo "  $1: DEAD (stale PID $pid)"; return 1
        fi
    fi
    echo "  $1: NOT STARTED"; return 1
}

wait_for_http() {
    local url="$1" max="${2:-10}"
    for i in $(seq 1 "$max"); do
        curl -sf "$url" >/dev/null 2>&1 && return 0
        sleep 1
    done
    return 1
}

setup_env() {
    set +u
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_DOMAIN_ID=30
    source /opt/ros/humble/setup.bash
    if [[ -f "$WORKSPACE_ROOT/install/setup.bash" ]]; then
        source "$WORKSPACE_ROOT/install/setup.bash"
    elif [[ -f "$SIM_ROOT/install/setup.bash" ]]; then
        source "$SIM_ROOT/install/setup.bash"
    fi
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_DOMAIN_ID=30
    set -u
}

# --- MQTT ---
MQTT_COMPOSE_DIR="$SCRIPT_DIR/mqtt-server/mqt55"
MQTT_PWFILE="$MQTT_COMPOSE_DIR/config/pwfile"

wait_for_mqtt() {
    local max="${1:-15}"
    for _ in $(seq 1 "$max"); do
        if nc -z 127.0.0.1 1883 2>/dev/null; then
            return 0
        fi
        sleep 1
    done
    return 1
}

start_native_mosquitto() {
    if ! command -v mosquitto >/dev/null 2>&1; then
        return 1
    fi
    if [[ -f "$PID_DIR/mqtt_broker.pid" ]]; then
        local old_pid; old_pid=$(cat "$PID_DIR/mqtt_broker.pid")
        if kill -0 "$old_pid" 2>/dev/null; then
            wait_for_mqtt 3 && return 0
        fi
    fi
    local conf="$PID_DIR/mosquitto_sim.conf"
    cat > "$conf" <<EOF
allow_anonymous false
listener 1883 127.0.0.1
password_file $MQTT_PWFILE
persistence false
EOF
    log "  starting native mosquitto (no Docker)..."
    setsid mosquitto -c "$conf" > "$LOG_DIR/mqtt_broker.log" 2>&1 &
    save_pid "mqtt_broker" $!
    if wait_for_mqtt 5; then
        log "  native mosquitto up on :1883"
        return 0
    fi
    log "  native mosquitto failed (see $LOG_DIR/mqtt_broker.log)"
    kill_by_pid "mqtt_broker"
    return 1
}

start_docker_mosquitto() {
    command -v docker >/dev/null 2>&1 || return 1
    if ! docker info >/dev/null 2>&1; then
        log "  Docker installed but daemon not running (try: sudo systemctl start docker)"
        return 1
    fi
    mkdir -p "$MQTT_COMPOSE_DIR/data" "$MQTT_COMPOSE_DIR/log"
    local compose="$MQTT_COMPOSE_DIR/mqtt-docker-compose.yaml"
    local dlog="$LOG_DIR/mqtt_docker.log"
    local has_compose=0
    if docker compose version >/dev/null 2>&1 || command -v docker-compose >/dev/null 2>&1; then
        has_compose=1
    fi
    if [[ $has_compose -eq 1 && -f "$compose" ]]; then
        log "  starting MQTT broker (docker compose)..."
        if (cd "$MQTT_COMPOSE_DIR" && { docker compose up -d || docker-compose up -d; }) >> "$dlog" 2>&1; then
            wait_for_mqtt 15 && log "  MQTT broker up on :1883 (docker compose)" && return 0
        fi
        log "  docker compose failed (see $dlog)"
    elif [[ -f "$compose" ]]; then
        log "  docker compose not installed; using docker run instead"
    fi
    if docker ps -a --format '{{.Names}}' 2>/dev/null | grep -qx 'mqtt-server'; then
        log "  restarting existing mqtt-server container..."
        docker start mqtt-server >> "$dlog" 2>&1 || true
    else
        log "  starting MQTT broker (docker run eclipse-mosquitto)..."
        docker run -d --restart unless-stopped --name mqtt-server \
            -p 1883:1883 -p 9001:9001 \
            -v "$MQTT_COMPOSE_DIR/config:/mosquitto/config:ro" \
            -v "$MQTT_COMPOSE_DIR/data:/mosquitto/data" \
            -v "$MQTT_COMPOSE_DIR/log:/mosquitto/log" \
            eclipse-mosquitto >> "$dlog" 2>&1 || true
    fi
    if wait_for_mqtt 15; then
        log "  MQTT broker up on :1883 (docker)"
        return 0
    fi
    log "  docker MQTT failed (see $dlog)"
    return 1
}

ensure_mqtt_broker() {
    if nc -z 127.0.0.1 1883 2>/dev/null; then
        log "  MQTT broker already on :1883"
        return 0
    fi
    if systemctl is-active --quiet mosquitto 2>/dev/null; then
        log "  mosquitto (systemd) is active"
        return 0
    fi
    if systemctl start mosquitto 2>/dev/null; then
        sleep 1
        if wait_for_mqtt 5; then
            log "  started mosquitto via systemd"
            return 0
        fi
    fi
    if docker ps --format '{{.Names}}' 2>/dev/null | grep -qx 'mqtt-server'; then
        log "  MQTT container running"
        wait_for_mqtt 5 && return 0
    fi
    start_docker_mosquitto && return 0
    start_native_mosquitto && return 0
    log "  ERROR: no MQTT broker on :1883 (medication Flashbots require it)"
    log "  Fix: sudo systemctl start docker   OR   sudo apt install mosquitto"
    return 1
}

stop_mqtt_broker() {
    kill_by_pid "mqtt_broker"
}

check_mqtt() {
    log "Checking MQTT broker..."
    ensure_mqtt_broker || true
}

# --- MC-Linen robots ---
MC_LINEN_ROBOTS=("LINDI-1:22004" "LINDI-2:22005")

start_mc_linen_robots() {
    log "Starting MC-Linen mock robots..."
    for e in "${MC_LINEN_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        local cfg="$SCRIPT_DIR/configs/robots/${name}.yaml"
        local lf="$LOG_DIR/mock_robot_${name}.log"
        if [[ -f "$PID_DIR/mock_robot_${name}.pid" ]]; then
            local pid; pid=$(cat "$PID_DIR/mock_robot_${name}.pid")
            if kill -0 "$pid" 2>/dev/null; then
                log "  $name already running (PID $pid)"; continue
            fi
        fi
        PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_robots/mock_mir_robot.py" \
            --name "$name" --port "$port" --config "$cfg" \
            > "$lf" 2>&1 &
        save_pid "mock_robot_${name}" $!
        log "  $name (port $port) PID $!"
    done
    sleep 2
    for e in "${MC_LINEN_ROBOTS[@]}"; do
        local port="${e##*:}"
        if wait_for_http "http://127.0.0.1:${port}/status" 5; then
            log "  robot on :${port} responding"
        else
            log "  WARNING: robot on :${port} not responding"
        fi
    done
}

stop_mc_linen_robots() {
    for e in "${MC_LINEN_ROBOTS[@]}"; do
        local name="${e%%:*}"
        kill_by_pid "mock_robot_${name}"
    done
}

# --- MC Lift ---
start_mc_lift() {
    log "Starting MC lift PLC (cgh-mc-romi-lf002)..."
    local cfg="$SCRIPT_DIR/configs/lifts/mc_lift_lf002.yaml"
    local lf="$LOG_DIR/mock_lift_mc_lf002.log"
    if [[ -f "$PID_DIR/mock_lift_mc_lf002.pid" ]]; then
        local pid; pid=$(cat "$PID_DIR/mock_lift_mc_lf002.pid")
        if kill -0 "$pid" 2>/dev/null; then
            log "  already running (PID $pid)"; return 0
        fi
    fi
    PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_lifts/mock_lift_plc.py" \
        --config "$cfg" > "$lf" 2>&1 &
    save_pid "mock_lift_mc_lf002" $!
    log "  PID $!"
    sleep 2
}

stop_mc_lift() { kill_by_pid "mock_lift_mc_lf002"; }

# --- MC Doors ---
start_mc_doors() {
    log "Starting MC mock doors..."
    local cfg="$SCRIPT_DIR/configs/doors/mc_doors.yaml"
    local lf="$LOG_DIR/mock_doors_mc.log"
    if [[ -f "$PID_DIR/mock_doors_mc.pid" ]]; then
        local pid; pid=$(cat "$PID_DIR/mock_doors_mc.pid")
        if kill -0 "$pid" 2>/dev/null; then
            log "  already running (PID $pid)"; return 0
        fi
    fi
    PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_doors/mock_door_mqtt.py" \
        --config "$cfg" > "$lf" 2>&1 &
    save_pid "mock_doors_mc" $!
    log "  PID $!"
    sleep 1
}

stop_mc_doors() { kill_by_pid "mock_doors_mc"; }

# --- RMF core + adapters (Phase 3d: wired to built install overlay) ---
# Map 
BUILDING_YAML="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/cgh/cgh_deploy.building.yaml"
OT_NAV="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/0.yaml"
MC_LINEN_NAV="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/1.yaml"
MC_CSSD_NAV="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/2.yaml"

MC_LINEN_MISSIONS="$WORKSPACE_ROOT/src/SNW-CGH/cgh_adapters/missions/rmf_missions.json"
MC_CSSD_MISSIONS="$MC_LINEN_MISSIONS"
OT_MISSIONS="$MC_LINEN_MISSIONS"
OT_FLEET_CONFIG="$SCRIPT_DIR/configs/fleet/ot_mir_sim_config.yaml"
OT_LIFT_CONFIG="$SCRIPT_DIR/configs/lifts/ot_lift_lf001.yaml"
OT_DOORS_CONFIG="$SCRIPT_DIR/configs/doors/ot_doors.yaml"
OT_LIFT_ADAPTER_CONFIG="$SCRIPT_DIR/configs/lift_adapters/ot_lift_sim.yaml"
OT_DOOR_ADAPTER_CONFIG="$SCRIPT_DIR/configs/door_adapters/ot_door_sim.yaml"
OT_ROBOTS=("mir001:22001" "mir002:22002" "mir003:22003")

MC_CSSD_ROBOTS=("STERI-1:22006" "STERI-2:22007" "STERI-3:22008" "STERI-4:22009")

ED_FOOD_NAV="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/5.yaml"
ED_FOOD_CFG="$SCRIPT_DIR/configs/fleet/mir_ed_food_sim_config.yaml"
ED_FOOD_ROBOTS=("ed_food_1:22015" "ed_food_2:22016")

# MiR-adapter medic/porter fleets (replace flashbot medi/port on graphs 6/7).
MEDICATION_NAV="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/6.yaml"
MEDICATION_CFG="$SCRIPT_DIR/configs/fleet/mir_medic_sim_config.yaml"
MEDIC_ROBOTS=("medic_1:22018" "medic_2:22019" "medic_3:22020")
PORTERING_NAV="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/7.yaml"
PORTERING_CFG="$SCRIPT_DIR/configs/fleet/mir_porter_sim_config.yaml"
PORTER_ROBOTS=("porter_1:22021" "porter_2:22022" "porter_3:22023" "porter_4:22024")

FOOD_HANDLER_GUIDS="ED_Food_Clean_Pickup,ED_Food_Dirty_Dropoff,ED_Food_Clean_Dropoff,ED_Food_Dirty_Pickup,Food_Port_Medi_hold_Pickup,Food_Port_Medi_hold_Dropoff"
MEDICATION_HANDLER_GUIDS="Medi_Pickup,MB_B1_Pharmacy_Dropoff,Food_Port_Medi_hold_Pickup,Food_Port_Medi_hold_Dropoff"
PORTERING_HANDLER_GUIDS="Port_Pickup,Xray_Port_Dropoff,Lab_Port_Dropoff,GS_Lot_1_Pickup,GS_Lot_1_Dropoff,GS_Lot_2_Pickup,GS_Lot_2_Dropoff,MB_B1_RH_Pickup,MB_B1_RH_Dropoff,MB_B1_Pharmacy_Pickup,MB_B1_Pharmacy_Dropoff,Port_Demo_Pickup,Port_Demo_Dropoff,Port_Demo_2_Pickup,Port_Demo_2_Dropoff,Food_Port_Medi_hold_Pickup,Food_Port_Medi_hold_Dropoff"
MB_B1_HANDLER_GUIDS="${FOOD_HANDLER_GUIDS},${MEDICATION_HANDLER_GUIDS},${PORTERING_HANDLER_GUIDS}"

start_mc_cssd_robots() {
    log "Starting MC-CSSD mock robots..."
    for e in "${MC_CSSD_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        local cfg="$SCRIPT_DIR/configs/robots/${name}.yaml"
        local lf="$LOG_DIR/mock_robot_${name}.log"
        if [[ -f "$PID_DIR/mock_robot_${name}.pid" ]]; then
            local pid; pid=$(cat "$PID_DIR/mock_robot_${name}.pid")
            if kill -0 "$pid" 2>/dev/null; then
                log "  $name already running (PID $pid)"; continue
            fi
        fi
        PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_robots/mock_mir_robot.py" \
            --name "$name" --port "$port" --config "$cfg" \
            > "$lf" 2>&1 &
        save_pid "mock_robot_${name}" $!
        log "  $name (port $port) PID $!"
    done
    sleep 2
    for e in "${MC_CSSD_ROBOTS[@]}"; do
        local port="${e##*:}"
        if wait_for_http "http://127.0.0.1:${port}/status" 5; then
            log "  robot on :${port} responding"
        else
            log "  WARNING: robot on :${port} not responding"
        fi
    done
}

stop_mc_cssd_robots() {
    for e in "${MC_CSSD_ROBOTS[@]}"; do
        kill_by_pid "mock_robot_${e%%:*}"
    done
}

start_mc_cssd_adapter() {
    $NO_RMF_CORE && return 0
    local cfg="$SCRIPT_DIR/configs/fleet/mir_mc_cssd_sim_config.yaml"
    log "Starting MC-CSSD fleet adapter..."
    if [[ ! -f "$MC_CSSD_NAV" ]]; then
        log "  WARNING: nav graph missing — skipping MC-CSSD adapter: $MC_CSSD_NAV"; return 0
    fi
    _launch_ros "mc_cssd_fleet_adapter" cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
        -c "$cfg" -n "$MC_CSSD_NAV" -r "$MC_CSSD_MISSIONS" \
        --ros-args -p server_uri:=ws://localhost:8000/_internal
    sleep 3
}

stop_mc_cssd_adapter() { kill_by_pid "mc_cssd_fleet_adapter"; }

# --- ED food robots (MiR HTTP, nav graph 5) ---
start_ed_food_robots() {
    log "Starting ED food mock MiRs..."
    for e in "${ED_FOOD_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        local cfg="$SCRIPT_DIR/configs/robots/${name}.yaml"
        local lf="$LOG_DIR/mock_robot_${name}.log"
        if _already_running "mock_robot_${name}"; then
            log "  $name already running"; continue
        fi
        PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_robots/mock_mir_robot.py" \
            --name "$name" --port "$port" --config "$cfg" > "$lf" 2>&1 &
        save_pid "mock_robot_${name}" $!
        log "  $name (port $port) PID $!"
    done
    sleep 2
    for e in "${ED_FOOD_ROBOTS[@]}"; do
        local port="${e##*:}"
        if wait_for_http "http://127.0.0.1:${port}/status" 5; then
            log "  :${port} OK"
        else
            log "  WARNING: :${port} not responding"
        fi
    done
}

stop_ed_food_robots() {
    for e in "${ED_FOOD_ROBOTS[@]}"; do
        kill_by_pid "mock_robot_${e%%:*}"
    done
}

start_ed_food_adapter() {
    $NO_RMF_CORE && return 0
    if [[ ! -f "$ED_FOOD_NAV" ]]; then
        log "  WARNING: nav graph missing — skipping ED food adapter (rebuild cgh_maps): $ED_FOOD_NAV"; return 0
    fi
    log "Starting mir_ed_food fleet adapter (graph 5)..."
    _launch_ros "ed_food_fleet_adapter" cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
        -c "$ED_FOOD_CFG" -n "$ED_FOOD_NAV" -r "$MC_LINEN_MISSIONS" \
        --ros-args -p server_uri:=ws://localhost:8000/_internal
    sleep 3
}

stop_ed_food_adapter() { kill_by_pid "ed_food_fleet_adapter"; }

# --- Medic / porter MiR mocks (HTTP, nav graphs 6/7) ---
_start_mir_mocks() {
    # _start_mir_mocks <label> <robot_entry...>  (entries are name:port)
    local label="$1"; shift
    log "Starting ${label} MiR mocks..."
    local entries=("$@")
    for e in "${entries[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        local cfg="$SCRIPT_DIR/configs/robots/${name}.yaml"
        local lf="$LOG_DIR/mock_robot_${name}.log"
        if _already_running "mock_robot_${name}"; then
            log "  $name already running"; continue
        fi
        PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_robots/mock_mir_robot.py" \
            --name "$name" --port "$port" --config "$cfg" > "$lf" 2>&1 &
        save_pid "mock_robot_${name}" $!
        log "  $name (port $port) PID $!"
    done
    sleep 2
    for e in "${entries[@]}"; do
        local port="${e##*:}"
        if wait_for_http "http://127.0.0.1:${port}/status" 5; then
            log "  :${port} OK"
        else
            log "  WARNING: :${port} not responding"
        fi
    done
}

start_medication_flashbots() { _start_mir_mocks "medic" "${MEDIC_ROBOTS[@]}"; }

stop_medication_flashbots() {
    for e in "${MEDIC_ROBOTS[@]}"; do kill_by_pid "mock_robot_${e%%:*}"; done
}

start_portering_flashbots() { _start_mir_mocks "porter" "${PORTER_ROBOTS[@]}"; }

stop_portering_flashbots() {
    for e in "${PORTER_ROBOTS[@]}"; do kill_by_pid "mock_robot_${e%%:*}"; done
}

_patch_portering_nav_charger_shortcut() {
    # Portering graph 7 routes from the temp charger cluster to Portering_Pickup
    # through ED-Sim_Door6 (vertices 8<->9) unless a direct 6<->10 lane exists.
    # That door segment is for MiR food traffic, not Flashbots — add a shortcut.
    local nav_file="$1"
    [[ -f "$nav_file" ]] || return 0
    python3 - "$nav_file" <<'PY'
import sys
import yaml

nav_file = sys.argv[1]
with open(nav_file, "r") as f:
    doc = yaml.safe_load(f) or {}

level = (doc.get("levels") or {}).get("CSSD_MC-B1", {})
lanes = level.get("lanes", [])
have = {(a, b) for a, b, *_ in lanes if isinstance(a, int) and isinstance(b, int)}
added = []
for a, b in ((6, 10), (10, 6)):
    if (a, b) not in have:
        lanes.append([a, b, {}])
        have.add((a, b))
        added.append(f"{a}->{b}")
if added:
    level["lanes"] = lanes
    with open(nav_file, "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    print("portering nav shortcut lanes added: " + ", ".join(added))
PY
}

_remove_portering_nav_charger_shortcut() {
    # TE lane 579<->201 becomes nav 6<->10 and lets MiR porters skip ED-Sim_Door6.
    # Remove it so routes use 6->7->8->47 (door)->...->10 (MC-Renal_Exit).
    local nav_file="$1"
    [[ -f "$nav_file" ]] || return 0
    python3 - "$nav_file" <<'PY'
import sys
import yaml

nav_file = sys.argv[1]
with open(nav_file, "r") as f:
    doc = yaml.safe_load(f) or {}

level = (doc.get("levels") or {}).get("CSSD_MC-B1", {})
lanes = level.get("lanes", [])
removed = []
kept = []
for lane in lanes:
    if not (isinstance(lane, list) and len(lane) >= 2):
        kept.append(lane)
        continue
    a, b = lane[0], lane[1]
    if {a, b} == {6, 10}:
        removed.append(f"{a}->{b}")
        continue
    kept.append(lane)

if removed:
    level["lanes"] = kept
    with open(nav_file, "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    print("portering nav shortcut lanes removed: " + ", ".join(removed))
PY
}

_strip_nav_graph_mutexes() {
    local nav_file="$1"
    local graph_name="$2"
    if grep -q 'mutex:' "$nav_file" 2>/dev/null; then
        log "  Stripping mutex annotations from ${graph_name} (avoids flashbot adapter segfault)"
        sed -i -E 's/, ?mutex: [^,}]+//g; s/mutex: [^,}]+, ?//g; s/\{ ?mutex: [^,}]+ ?\}//g' "$nav_file"
    fi
}

_ensure_nav_graph_chargers() {
    local nav_file="$1"
    local level_name="$2"
    shift 2
    local charger_names=("$@")
    [[ ${#charger_names[@]} -eq 0 ]] && return 0

    local chargers_csv
    chargers_csv=$(IFS=, ; echo "${charger_names[*]}")

    CHARGER_NAMES_CSV="$chargers_csv" python3 - "$nav_file" "$level_name" <<'PY'
import os
import sys
import yaml

nav_file = sys.argv[1]
level_name = sys.argv[2]
charger_names = {n for n in os.environ.get("CHARGER_NAMES_CSV", "").split(",") if n}

try:
    with open(nav_file, "r") as f:
        doc = yaml.safe_load(f) or {}
except Exception:
    sys.exit(1)

levels = (doc or {}).get("levels", {})
level = levels.get(level_name, {})
vertices = level.get("vertices", [])

changed = False
for v in vertices:
    if not (isinstance(v, list) and len(v) >= 3 and isinstance(v[2], dict)):
        continue
    attrs = v[2]
    name = attrs.get("name")
    if name in charger_names and not attrs.get("is_charger", False):
        attrs["is_charger"] = True
        changed = True

if changed:
    with open(nav_file, "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
PY
}

start_medication_adapter() {
    $NO_RMF_CORE && return 0
    if [[ ! -f "$MEDICATION_NAV" ]]; then
        log "  WARNING: nav graph missing — skipping medic adapter (rebuild cgh_maps): $MEDICATION_NAV"; return 0
    fi
    # MiR adapter handles deconfliction via the RMF schedule, so no MQTT broker,
    # no mutex stripping. Ensure the medic temp chargers are flagged so dock/charge
    # resolves against graph 6.
    _ensure_nav_graph_chargers "$MEDICATION_NAV" "CSSD_MC-B1" \
        "Medi_Temp_Charger_1" "Medi_Temp_Charger_2" "Medi_Temp_Charger_3"
    log "Starting medic MiR fleet adapter (graph 6)..."
    _launch_ros "medication_fleet_adapter" cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
        -c "$MEDICATION_CFG" -n "$MEDICATION_NAV" -r "$MC_LINEN_MISSIONS" \
        --ros-args -p server_uri:=ws://localhost:8000/_internal
    sleep 3
}

stop_medication_adapter() { kill_by_pid "medication_fleet_adapter"; }

start_portering_adapter() {
    $NO_RMF_CORE && return 0
    if [[ ! -f "$PORTERING_NAV" ]]; then
        log "  WARNING: nav graph missing — skipping porter adapter (rebuild cgh_maps): $PORTERING_NAV"; return 0
    fi
    _remove_portering_nav_charger_shortcut "$PORTERING_NAV"
    _ensure_nav_graph_chargers "$PORTERING_NAV" "CSSD_MC-B1" \
        "Port_Temp_Charger_1" "Port_Temp_Charger_2" \
        "Port_Temp_Charger_3" "Port_Temp_Charger_4"
    log "Starting porter MiR fleet adapter (graph 7)..."
    _launch_ros "portering_fleet_adapter" cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
        -c "$PORTERING_CFG" -n "$PORTERING_NAV" -r "$MC_LINEN_MISSIONS" \
        --ros-args -p server_uri:=ws://localhost:8000/_internal
    sleep 3
}

stop_portering_adapter() { kill_by_pid "portering_fleet_adapter"; }

_start_mock_handlers() {
    local guids="$1"
    local lf="$LOG_DIR/mock_handlers.log"
    setup_env
    MOCK_HANDLER_GUIDS="$guids" \
      setsid python3 "$SCRIPT_DIR/mock_handlers/mock_handlers.py" > "$lf" 2>&1 &
    save_pid "mock_handlers" $!
    log "  mock_handlers PID $! ($guids)"
}

_already_running() {
    local pf="$PID_DIR/$1.pid"
    [[ -f "$pf" ]] || return 1
    local pid; pid=$(cat "$pf")
    kill -0 "$pid" 2>/dev/null
}

_launch_ros() {
    # _launch_ros <label> <pkg> <exec> [args...]
    local label="$1"; shift
    if _already_running "$label"; then
        log "  $label already running"; return 0
    fi
    local lf="$LOG_DIR/${label}.log"
    log "  launch: ros2 run $*"
    ( setup_env
      set +u
      exec setsid ros2 run "$@" > "$lf" 2>&1 ) &
    save_pid "$label" $!
    log "  $label PID $!"
}

start_rmf_core() {
    $NO_RMF_CORE && { log "Skipping RMF core (--no-rmf-core)"; return 0; }
    log "Starting RMF core nodes..."
    if [[ ! -f "$BUILDING_YAML" ]]; then
        log "  ERROR: building yaml missing: $BUILDING_YAML"; return 1
    fi
    local _src_building="$WORKSPACE_ROOT/src/SNW-CGH/cgh_maps/maps/cgh/cgh_deploy.building.yaml"
    local _inst_graph="$WORKSPACE_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/6.yaml"
    if [[ -f "$_src_building" && -f "$_inst_graph" ]] && [[ "$_src_building" -nt "$_inst_graph" ]]; then
        log "  WARN: Traffic Editor map source is newer than installed nav graphs."
        log "         Run: colcon build --packages-select cgh_maps --symlink-install"
    fi
    # Reset a wedged ros2 CLI daemon (fast-fail; do not block startup on this).
    ( setup_env; timeout 3 ros2 daemon stop ) >/dev/null 2>&1 || true
    _launch_ros "rmf_traffic_schedule" rmf_traffic_ros2 rmf_traffic_schedule
    _launch_ros "rmf_traffic_blockade" rmf_traffic_ros2 rmf_traffic_blockade
    _launch_ros "rmf_building_map_server" rmf_building_map_tools building_map_server "$BUILDING_YAML"
    _launch_ros "rmf_mutex_group_supervisor" rmf_fleet_adapter mutex_group_supervisor
    _launch_ros "rmf_door_supervisor" rmf_fleet_adapter door_supervisor
    _launch_ros "rmf_lift_supervisor" rmf_fleet_adapter lift_supervisor
    _launch_ros "rmf_task_dispatcher" rmf_task_ros2 rmf_task_dispatcher --ros-args \
        -p use_sim_time:=false \
        -p bidding_time_window:=10.0 \
        -p use_unique_hex_string_with_task_id:=true \
        -p server_uri:=ws://localhost:8000/_internal
    
    # Readiness via process logs — avoids wedged `ros2 topic list`.
    log "  Waiting for RMF schedule + map (up to 45s)..."
    local ok_sched=0 ok_map=0
    local sched_log="$LOG_DIR/rmf_traffic_schedule.log"
    local map_log="$LOG_DIR/rmf_building_map_server.log"
    for i in $(seq 1 45); do
        sleep 1
        [[ $ok_sched -eq 0 ]] && [[ -f "$sched_log" ]] \
            && grep -q "Beginning traffic schedule node" "$sched_log" 2>/dev/null \
            && { ok_sched=1; log "  OK: schedule node ready (${i}s)"; }
        [[ $ok_map -eq 0 ]] && [[ -f "$map_log" ]] \
            && grep -q "ready to serve map" "$map_log" 2>/dev/null \
            && { ok_map=1; log "  OK: building map server ready (${i}s)"; }
        [[ $ok_sched -eq 1 && $ok_map -eq 1 ]] && return 0
    done
    [[ $ok_sched -eq 0 ]] && log "  WARN: schedule node not detected after 45s (see $sched_log)"
    [[ $ok_map -eq 0 ]] && log "  WARN: building map not ready after 45s (see $map_log)"
    return 0
}

stop_rmf_core() {
    for l in rmf_traffic_schedule rmf_traffic_blockade rmf_building_map_server \
             rmf_mutex_group_supervisor rmf_door_supervisor rmf_lift_supervisor \
             rmf_task_dispatcher; do
        kill_by_pid "$l"
    done
}

start_mc_lift_adapter() {
    $NO_RMF_CORE && return 0
    local cfg="$SCRIPT_DIR/configs/lift_adapters/mc_lift_sim.yaml"
    log "Starting MC lift adapter..."
    _launch_ros "mc_lift_adapter" cgh_lift_adapter cgh_lift_adapter -n cgh-mc-romi-lf002 -c "$cfg"
    sleep 2
}

stop_mc_lift_adapter() { kill_by_pid "mc_lift_adapter"; }

start_mc_door_adapter() {
    $NO_RMF_CORE && return 0
    local cfg="$SCRIPT_DIR/configs/door_adapters/mc_door_sim.yaml"
    log "Starting MC door adapter..."
    _launch_ros "mc_door_adapter" cgh_door_adapter cgh_door_adapter -c "$cfg"
    sleep 2
}

stop_mc_door_adapter() { kill_by_pid "mc_door_adapter"; }

start_mc_linen_adapter() {
    $NO_RMF_CORE && return 0
    local cfg="$SCRIPT_DIR/configs/fleet/mir_mc_linen_sim_config.yaml"
    log "Starting MC-Linen fleet adapter..."
    if [[ ! -f "$MC_LINEN_NAV" ]]; then
        log "  WARNING: nav graph missing — skipping MC-Linen adapter: $MC_LINEN_NAV"; return 0
    fi
    _launch_ros "mc_linen_fleet_adapter" cgh_mc_fleet_adapter_mir cgh_mc_fleet_adapter_mir \
        -c "$cfg" -n "$MC_LINEN_NAV" -r "$MC_LINEN_MISSIONS" \
        --ros-args -p server_uri:=ws://localhost:8000/_internal
    sleep 3
    if (setup_env; timeout 8 ros2 topic list 2>/dev/null | grep -q '/fleet_states'); then
        log "  OK: /fleet_states topic present"
    else
        log "  WARN: /fleet_states topic not seen after 3s"
    fi
}

stop_mc_linen_adapter() { kill_by_pid "mc_linen_fleet_adapter"; }

# --- Lane closure supervisors (Phase 5e) ---
# One supervisor per fleet; each subscribes to /fleet_states and publishes
# LaneRequest on /lane_closure_requests when robots converge on target
# waypoints configured under rmf_fleet.lane_closures in the fleet YAML.
start_lane_closure_mc_linen() {
    $NO_RMF_CORE && return 0
    local cfg="$SCRIPT_DIR/configs/fleet/mir_mc_linen_sim_config.yaml"
    log "Starting MC-Linen lane closure supervisor..."
    _launch_ros "lane_closure_mc_linen" cgh_mc_fleet_adapter_mir lane_closure \
        --config_file "$cfg" --nav_graph "$MC_LINEN_NAV"
    sleep 1
}
stop_lane_closure_mc_linen() { kill_by_pid "lane_closure_mc_linen"; }

start_lane_closure_mc_cssd() {
    $NO_RMF_CORE && return 0
    local cfg="$SCRIPT_DIR/configs/fleet/mir_mc_cssd_sim_config.yaml"
    log "Starting MC-CSSD lane closure supervisor..."
    _launch_ros "lane_closure_mc_cssd" cgh_mc_fleet_adapter_mir lane_closure \
        --config_file "$cfg" --nav_graph "$MC_CSSD_NAV"
    sleep 1
}
stop_lane_closure_mc_cssd() { kill_by_pid "lane_closure_mc_cssd"; }

start_lane_closure_ot() {
    $NO_RMF_CORE && return 0
    log "Starting OT lane closure supervisor..."
    _launch_ros "lane_closure_ot" cgh_mc_fleet_adapter_mir lane_closure \
        --config_file "$OT_FLEET_CONFIG" --nav_graph "$OT_NAV"
    sleep 1
}
stop_lane_closure_ot() { kill_by_pid "lane_closure_ot"; }

# --- OT robots ---
start_ot_robots() {
    log "Starting OT mock robots..."
    for e in "${OT_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        local cfg="$SCRIPT_DIR/configs/robots/${name}.yaml"
        local lf="$LOG_DIR/mock_robot_${name}.log"
        if [[ -f "$PID_DIR/mock_robot_${name}.pid" ]]; then
            local pid; pid=$(cat "$PID_DIR/mock_robot_${name}.pid")
            if kill -0 "$pid" 2>/dev/null; then
                log "  $name already running (PID $pid)"; continue
            fi
        fi
        PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_robots/mock_mir_robot.py" \
            --name "$name" --port "$port" --config "$cfg" \
            > "$lf" 2>&1 &
        save_pid "mock_robot_${name}" $!
        log "  $name (port $port) PID $!"
    done
    sleep 2
    for e in "${OT_ROBOTS[@]}"; do
        local port="${e##*:}"
        if wait_for_http "http://127.0.0.1:${port}/status" 5; then
            log "  robot on :${port} responding"
        else
            log "  WARNING: robot on :${port} not responding"
        fi
    done
}

stop_ot_robots() {
    for e in "${OT_ROBOTS[@]}"; do
        kill_by_pid "mock_robot_${e%%:*}"
    done
}

# --- OT lift ---
start_ot_lift() {
    log "Starting OT lift PLC (cgh-mb-romi-lf001)..."
    local lf="$LOG_DIR/mock_lift_ot_lf001.log"
    if [[ -f "$PID_DIR/mock_lift_ot_lf001.pid" ]]; then
        local pid; pid=$(cat "$PID_DIR/mock_lift_ot_lf001.pid")
        if kill -0 "$pid" 2>/dev/null; then
            log "  already running (PID $pid)"; return 0
        fi
    fi
    PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_lifts/mock_lift_plc.py" \
        --config "$OT_LIFT_CONFIG" > "$lf" 2>&1 &
    save_pid "mock_lift_ot_lf001" $!
    log "  PID $!"
    sleep 2
}

stop_ot_lift() { kill_by_pid "mock_lift_ot_lf001"; }

# --- OT doors ---
start_ot_doors() {
    log "Starting OT mock doors..."
    local lf="$LOG_DIR/mock_doors_ot.log"
    if [[ -f "$PID_DIR/mock_doors_ot.pid" ]]; then
        local pid; pid=$(cat "$PID_DIR/mock_doors_ot.pid")
        if kill -0 "$pid" 2>/dev/null; then
            log "  already running (PID $pid)"; return 0
        fi
    fi
    PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_doors/mock_door_mqtt.py" \
        --config "$OT_DOORS_CONFIG" > "$lf" 2>&1 &
    save_pid "mock_doors_ot" $!
    log "  PID $!"
    sleep 1
}

stop_ot_doors() { kill_by_pid "mock_doors_ot"; }

# --- OT lift / door / fleet adapters ---
start_ot_lift_adapter() {
    $NO_RMF_CORE && return 0
    log "Starting OT lift adapter..."
    _launch_ros "ot_lift_adapter" cgh_lift_adapter cgh_lift_adapter -n cgh-mb-romi-lf001 -c "$OT_LIFT_ADAPTER_CONFIG"
    sleep 2
}
stop_ot_lift_adapter() { kill_by_pid "ot_lift_adapter"; }

start_ot_door_adapter() {
    $NO_RMF_CORE && return 0
    log "Starting OT door adapter..."
    _launch_ros "ot_door_adapter" cgh_door_adapter cgh_door_adapter -c "$OT_DOOR_ADAPTER_CONFIG"
    sleep 2
}
stop_ot_door_adapter() { kill_by_pid "ot_door_adapter"; }

start_ot_adapter() {
    $NO_RMF_CORE && return 0
    log "Starting OT fleet adapter..."
    if [[ ! -f "$OT_NAV" ]]; then
        log "  WARNING: nav graph missing — skipping OT adapter: $OT_NAV"; return 0
    fi
    # NOTE: cgh_fleet_adapter_mir uses -a for missions (not -r like the mc variant)
    _launch_ros "ot_fleet_adapter" cgh_fleet_adapter_mir cgh_fleet_adapter_mir \
        -c "$OT_FLEET_CONFIG" -n "$OT_NAV" -a "$OT_MISSIONS" -s ws://localhost:8000/_internal
    sleep 3
}
stop_ot_adapter() { kill_by_pid "ot_fleet_adapter"; }


# --- Combined doors (all) ---
# Used by --fleet all to avoid MQTT client-id collision between separate
# MC and OT door adapters (upstream DoorClientAPI hardcodes client id).
ALL_DOORS_CONFIG="$SCRIPT_DIR/configs/doors/all_doors.yaml"
ALL_DOOR_ADAPTER_CONFIG="$SCRIPT_DIR/configs/door_adapters/all_door_sim.yaml"

start_all_doors() {
    log "Starting combined (MC+OT) mock doors..."
    local lf="$LOG_DIR/mock_doors_all.log"
    if [[ -f "$PID_DIR/mock_doors_all.pid" ]]; then
        local pid; pid=$(cat "$PID_DIR/mock_doors_all.pid")
        if kill -0 "$pid" 2>/dev/null; then
            log "  already running (PID $pid)"; return 0
        fi
    fi
    PYTHONNOUSERSITE= setsid python3 -u "$SCRIPT_DIR/mock_doors/mock_door_mqtt.py" \
        --config "$ALL_DOORS_CONFIG" > "$lf" 2>&1 &
    save_pid "mock_doors_all" $!
    log "  PID $!"
    sleep 1
}
stop_all_doors() { kill_by_pid "mock_doors_all"; }

start_all_door_adapter() {
    $NO_RMF_CORE && return 0
    if [[ ! -f "$ALL_DOOR_ADAPTER_CONFIG" ]]; then
        log "  ERROR: missing door config $ALL_DOOR_ADAPTER_CONFIG"
        log "  Robots will hang at doors (e.g. cgh-mb-b1romi-dr006). Restore simulation/configs/door_adapters/"
        return 1
    fi
    log "Starting combined (MC+OT) door adapter..."
    _launch_ros "all_door_adapter" cgh_door_adapter cgh_door_adapter -c "$ALL_DOOR_ADAPTER_CONFIG"
    sleep 2
    local pf="$PID_DIR/all_door_adapter.pid"
    if [[ -f "$pf" ]]; then
        local pid; pid=$(cat "$pf")
        if ! kill -0 "$pid" 2>/dev/null; then
            log "  WARNING: all_door_adapter exited — check logs/all_door_adapter.log"
            log "  Continuing — dashboard and remaining adapters will still start."
            return 0
        fi
    fi
}
stop_all_door_adapter() { kill_by_pid "all_door_adapter"; }

# --- Trajectory / schedule visualizer (provides ws://localhost:8006) ---
start_trajectory_server() {
    $NO_RMF_CORE && return 0
    log "Starting RMF visualization (trajectory server on :8006)..."
    if _already_running "rmf_visualization"; then
        log "  rmf_visualization already running"; return 0
    fi
    local lf="$LOG_DIR/rmf_visualization.log"
    ( setup_env
      set +u
      exec setsid ros2 launch rmf_visualization visualization.launch.xml \
          headless:=true map_name:=CSSD_MC-B1 > "$lf" 2>&1 ) &
    save_pid "rmf_visualization" $!
    log "  rmf_visualization PID $!"
    # Readiness: port 8006 must bind within 15s, else fail loudly.
    local i
    for i in $(seq 1 30); do
        if ss -tln 2>/dev/null | grep -q ':8006 '; then
            log "  rmf_visualization ws://localhost:8006 ready"
            return 0
        fi
        sleep 0.5
    done
    log "  WARNING: rmf_visualization did not bind :8006 within 15s (see $lf)"
    log "  Continuing without trajectory WS — api-server and dashboard will still start."
    return 0
}
stop_trajectory_server() { kill_by_pid "rmf_visualization"; }

# --- Fleet dispatchers ---

start_fleet_mc_linen() {
    start_mc_linen_robots
    start_mc_lift
    start_mc_doors
    start_rmf_core
    start_trajectory_server
    start_mc_lift_adapter
    start_mc_door_adapter
    start_mc_linen_adapter
    start_lane_closure_mc_linen
}

stop_fleet_mc_linen() {
    stop_lane_closure_mc_linen
    stop_mc_linen_adapter
    stop_mc_door_adapter
    stop_mc_lift_adapter
    stop_rmf_core
    stop_trajectory_server
    stop_mc_linen_robots
    stop_mc_lift
    stop_mc_doors
}

start_fleet_mc_cssd() {
    start_mc_cssd_robots
    start_mc_lift
    start_mc_doors
    start_rmf_core
    start_trajectory_server
    start_mc_lift_adapter
    start_mc_door_adapter
    start_mc_cssd_adapter
    start_lane_closure_mc_cssd
}

stop_fleet_mc_cssd() {
    stop_lane_closure_mc_cssd
    stop_mc_cssd_adapter
    stop_mc_cssd_robots
    # Shared infra (lift, doors, RMF core, mc adapters) only stopped if no other MC fleet running
    if ! _already_running mc_linen_fleet_adapter && ! _already_running ed_food_fleet_adapter \
         && ! _already_running medication_fleet_adapter; then
        stop_mc_door_adapter
        stop_mc_lift_adapter
        stop_rmf_core
    stop_trajectory_server
        stop_mc_lift
        stop_mc_doors
    fi
}

# ED food portering: 2x MiR on nav graph 5 (ed_food_1/ed_food_2).
start_fleet_ed_food() {
    log "Starting ED food stack (RMF core + doors + web + mir_ed_food)..."
    start_mc_doors
    start_rmf_core
    start_trajectory_server
    start_api_server
    start_dashboard
    start_mc_door_adapter
    start_ed_food_robots
    start_ed_food_adapter
    _start_mock_handlers "$FOOD_HANDLER_GUIDS"
}

stop_fleet_ed_food() {
    stop_ed_food_adapter
    stop_ed_food_robots
    kill_by_pid "mock_handlers" 2>/dev/null || true
    if ! _already_running mc_linen_fleet_adapter && ! _already_running mc_cssd_fleet_adapter \
         && ! _already_running medication_fleet_adapter; then
        stop_mc_door_adapter
        stop_dashboard
        stop_api_server
        stop_rmf_core
        stop_trajectory_server
        stop_mc_doors
    fi
}

status_fleet_ed_food() {
    echo "ED food components:"
    for e in "${ED_FOOD_ROBOTS[@]}"; do check_pid "mock_robot_${e%%:*}"; done
    check_pid "ed_food_fleet_adapter" || true
    check_pid "mock_handlers" || true
    if ! $NO_RMF_CORE; then
        echo "  RMF / web:"
        for l in rmf_traffic_schedule rmf_building_map_server rmf_task_dispatcher \
                 mc_door_adapter api_server dashboard; do
            check_pid "$l" || true
        done
    fi
}

# Medication portering: 3x Flashbot on nav graph 6 (medi_1..3).
start_fleet_medication() {
    log "Starting medic stack (RMF core + doors + web + medic MiR fleet)..."
    start_mc_doors
    start_rmf_core
    start_trajectory_server
    start_api_server
    start_dashboard
    start_mc_door_adapter
    start_medication_flashbots
    start_medication_adapter
    _start_mock_handlers "$MEDICATION_HANDLER_GUIDS"
}

stop_fleet_medication() {
    stop_medication_adapter
    stop_medication_flashbots
    kill_by_pid "mock_handlers" 2>/dev/null || true
    if ! _already_running mc_linen_fleet_adapter && ! _already_running mc_cssd_fleet_adapter \
         && ! _already_running ed_food_fleet_adapter; then
        stop_mc_door_adapter
        stop_dashboard
        stop_api_server
        stop_rmf_core
        stop_trajectory_server
        stop_mc_doors
        stop_mqtt_broker
    fi
}

status_fleet_medication() {
    echo "Medication components:"
    for e in "${MEDIC_ROBOTS[@]}"; do check_pid "mock_robot_${e%%:*}"; done
    check_pid "medication_fleet_adapter" || true
    check_pid "mock_handlers" || true
    if ! $NO_RMF_CORE; then
        echo "  RMF / web:"
        for l in rmf_traffic_schedule rmf_building_map_server rmf_task_dispatcher \
                 mc_door_adapter api_server dashboard; do
            check_pid "$l" || true
        done
    fi
}

# MB B1 traffic test: ED food (graph 5) + medication (graph 6) sharing basement routes.
_wait_flashbot_mocks_ready() {
    local wait_s="${1:-8}"
    log "  Waiting ${wait_s}s for mock robots to settle..."
    sleep "$wait_s"
}

start_fleet_mb_b1() {
    log "Starting MB B1 stack (ED food + medic + porter MiR fleets)..."
    start_mc_doors
    start_rmf_core
    start_trajectory_server
    start_api_server
    start_dashboard
    start_mc_door_adapter
    start_ed_food_robots
    start_medication_flashbots
    start_portering_flashbots
    start_ed_food_adapter
    start_medication_adapter
    start_portering_adapter
    _start_mock_handlers "$MB_B1_HANDLER_GUIDS"
}

stop_fleet_mb_b1() {
    stop_ed_food_adapter
    stop_medication_adapter
    stop_portering_adapter
    stop_ed_food_robots
    stop_medication_flashbots
    stop_portering_flashbots
    kill_by_pid "mock_handlers" 2>/dev/null || true
    if ! _already_running mc_linen_fleet_adapter && ! _already_running mc_cssd_fleet_adapter; then
        stop_mc_door_adapter
        stop_dashboard
        stop_api_server
        stop_rmf_core
        stop_trajectory_server
        stop_mc_doors
        stop_mqtt_broker
    fi
}

status_fleet_mb_b1() {
    echo "MB B1 (food + medication + portering) components:"
    for e in "${ED_FOOD_ROBOTS[@]}"; do check_pid "mock_robot_${e%%:*}"; done
    check_pid "ed_food_fleet_adapter" || true
    for e in "${MEDIC_ROBOTS[@]}"; do check_pid "mock_robot_${e%%:*}"; done
    for e in "${PORTER_ROBOTS[@]}"; do check_pid "mock_robot_${e%%:*}"; done
    check_pid "medication_fleet_adapter" || true
    check_pid "portering_fleet_adapter" || true
    check_pid "mock_handlers" || true
}

start_fleet_mc_all() {
    start_mc_linen_robots
    start_mc_cssd_robots
    start_mc_lift
    start_mc_doors
    start_rmf_core
    start_trajectory_server
    start_mc_lift_adapter
    start_mc_door_adapter
    start_mc_linen_adapter
    start_mc_cssd_adapter
    start_lane_closure_mc_linen
    start_lane_closure_mc_cssd
}

stop_fleet_mc_all() {
    stop_lane_closure_mc_cssd
    stop_lane_closure_mc_linen
    stop_mc_cssd_adapter
    stop_mc_linen_adapter
    stop_mc_door_adapter
    stop_mc_lift_adapter
    stop_rmf_core
    stop_trajectory_server
    stop_mc_linen_robots
    stop_mc_cssd_robots
    stop_mc_lift
    stop_mc_doors
}

start_fleet_ot() {
    start_ot_robots
    start_ot_lift
    start_ot_doors
    start_rmf_core
    start_trajectory_server
    start_ot_lift_adapter
    start_ot_door_adapter
    start_ot_adapter
    start_lane_closure_ot
}

stop_fleet_ot() {
    stop_lane_closure_ot
    stop_ot_adapter
    stop_ot_door_adapter
    stop_ot_lift_adapter
    # Shared RMF core: only stop if no MC fleet adapter still up
    if ! _already_running mc_linen_fleet_adapter && ! _already_running mc_cssd_fleet_adapter; then
        stop_rmf_core
    stop_trajectory_server
    fi
    stop_ot_robots
    stop_ot_lift
    stop_ot_doors
}

RMF_WEB_ROOT="${RMF_WEB_ROOT:-$WORKSPACE_ROOT/src/rmf-web}"
API_SERVER_DIR="$RMF_WEB_ROOT/packages/api-server"
API_SERVER_PY="$RMF_WEB_ROOT/.venv/bin/python3"

start_api_server() {
    $NO_WEB && { log "Skipping API server (--no-web)"; return 0; }
    if [[ ! -d "$API_SERVER_DIR" ]]; then
        log "  WARNING: api-server dir not found, skipping"; return 0
    fi
    if [[ ! -x "$API_SERVER_PY" ]]; then
        log "  WARNING: rmf-web venv missing ($API_SERVER_PY), skipping"; return 0
    fi
    log "Starting RMF API server..."
    # Pre-sweep any stale process holding :8000 — a zombie `python3 -m api_server`
    # from a prior session will hold the port, causing the fresh server to fail
    # silently (Errno 98 bind) and leaving dashboard dispatch broken.
    local stale_pids
    stale_pids=$(lsof -tiTCP:8000 -sTCP:LISTEN 2>/dev/null || true)
    if [[ -n "$stale_pids" ]]; then
        log "  Sweeping stale :8000 listeners: $stale_pids"
        kill -9 $stale_pids 2>/dev/null || true
        sleep 1
    fi
    mkdir -p "$API_SERVER_DIR/run/cache"
    rm -rf "$API_SERVER_DIR/run/cache"/* 2>/dev/null || true
    # Remove stale fleet rows from DB on startup.
    # In simulation we want the dashboard/API to reflect only currently-running
    # adapters. Keeping historical fleetstate rows can make old fleets (e.g.
    # LINDI/STERI from a prior run) appear "launched" even when they are not.
    local db="$API_SERVER_DIR/run/db.sqlite3"
    [[ -f "$db" ]] && sqlite3 "$db" "DELETE FROM fleetstate;" 2>/dev/null || true
    # Remove ALL stale building maps on startup. The building_map_server will
    # repopulate the correct 'cgh' map after the ROS subscription fires.
    # Note: Do NOT filter by id here since a prior EGH map published from
    # another machine via multicast could re-insert 'egh' after cleanup.
    [[ -f "$db" ]] && sqlite3 "$db" "DELETE FROM buildingmap;" 2>/dev/null || true
    local lf="$LOG_DIR/api_server.log"
    local cwd; cwd="$(pwd)"
    cd "$API_SERVER_DIR"
    PYTHONNOUSERSITE=1 PYTHONUNBUFFERED=1 \
      RMF_API_SERVER_CONFIG=sqlite_local_config.py \
      setsid "$API_SERVER_PY" -m api_server > "$lf" 2>&1 &
    save_pid "api_server" $!
    cd "$cwd"
    log "  api_server launched (PID $!)"
    if wait_for_http "http://localhost:8000/building_map" 20; then
        log "  API server responding on :8000"
        start_delivery_task_logger
    else
        log "  WARNING: API server not responding (see $lf)"
    fi
}

start_delivery_task_logger() {
    $NO_WEB && return 0
    $NO_DELIVERY_LOG && { log "Skipping delivery task logger (--no-delivery-log)"; return 0; }
    _already_running delivery_task_logger && return 0
    if [[ ! -f "$DELIVERY_LOGGER_SCRIPT" ]]; then
        log "  WARNING: delivery logger missing ($DELIVERY_LOGGER_SCRIPT)"
        return 0
    fi
    log "Starting delivery task timing logger..."
    mkdir -p "$DELIVERY_TIMING_DIR"
    local lf="$LOG_DIR/delivery_task_logger.log"
    setsid python3 "$DELIVERY_LOGGER_SCRIPT" \
        --api-url "http://127.0.0.1:8000" \
        --log-dir "$DELIVERY_TIMING_DIR" \
        --fresh-session \
        > "$lf" 2>&1 &
    save_pid "delivery_task_logger" $!
    log "  delivery_task_logger PID $! -> $DELIVERY_TIMING_DIR/delivery_timing_all.csv"
}

stop_delivery_task_logger() {
    local pf="$PID_DIR/delivery_task_logger.pid"
    if [[ -f "$pf" ]]; then
        local pid; pid=$(cat "$pf")
        if kill -0 "$pid" 2>/dev/null; then
            kill -TERM -- -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
            sleep 2
        fi
    fi
    # Orphan loggers survive restarts when the PID file is missing or stale.
    local stale
    stale=$(pgrep -f "delivery_task_logger\\.py" 2>/dev/null || true)
    if [[ -n "$stale" ]]; then
        log "Stopping delivery_task_logger stragglers: $stale"
        kill -TERM $stale 2>/dev/null || true
        sleep 2
        stale=$(pgrep -f "delivery_task_logger\\.py" 2>/dev/null || true)
        [[ -n "$stale" ]] && kill -9 $stale 2>/dev/null || true
    fi
    kill_by_pid "delivery_task_logger"
}

stop_api_server() {
    stop_delivery_task_logger
    kill_by_pid "api_server"
}

DASHBOARD_DIR="$RMF_WEB_ROOT/packages/dashboard"
build_react_components() {
    local rc_dir="$RMF_WEB_ROOT/packages/react-components"
    [[ -d "$rc_dir" ]] || return 0
    log "Building react-components (dashboard map downscale)..."
    local lf="$LOG_DIR/dashboard-build.log"
    local cwd; cwd="$(pwd)"
    cd "$rc_dir"
    if command -v pnpm >/dev/null 2>&1; then
        pnpm run build > "$lf" 2>&1 \
            && log "  react-components build OK" \
            || log "  WARNING: react-components build failed (see $lf)"
    elif [[ -x "$rc_dir/node_modules/typescript/bin/tsc" ]]; then
        "$rc_dir/node_modules/typescript/bin/tsc" --build > "$lf" 2>&1 \
            && log "  react-components build OK" \
            || log "  WARNING: react-components build failed (see $lf)"
    else
        log "  WARNING: pnpm/tsc not found; dashboard may load stale react-components dist"
    fi
    cd "$cwd"
}

start_dashboard() {
    $NO_WEB && { log "Skipping Dashboard (--no-web)"; return 0; }
    if [[ ! -d "$DASHBOARD_DIR" ]]; then
        log "  WARNING: dashboard dir not found, skipping"; return 0
    fi
    build_react_components
    log "Starting Dashboard (first build ~60s)..."
    local lf="$LOG_DIR/dashboard.log"
    local cwd; cwd="$(pwd)"
    cd "$DASHBOARD_DIR"
    local _node_bin="$HOME/.nvm/versions/node/v22.22.2/bin/node"
    [[ -x "$_node_bin" ]] || _node_bin="$(command -v node)"
    NODE_OPTIONS=--openssl-legacy-provider DISABLE_ESLINT_PLUGIN=true TSC_COMPILE_ON_ERROR=true \
      GENERATE_SOURCEMAP=false BROWSER=none \
      PATH="$(dirname "$_node_bin"):$PATH" \
      setsid "$_node_bin" ./node_modules/react-scripts/bin/react-scripts.js start > "$lf" 2>&1 &
    save_pid "dashboard" $!
    cd "$cwd"
    log "  dashboard launched (PID $!)"
    if wait_for_http "http://localhost:3000" 120; then
        log "  Dashboard responding on :3000"
    else
        log "  WARNING: Dashboard not responding (see $lf)"
    fi
}

stop_dashboard() {
    kill_by_pid "dashboard"
    pkill -f "react-scripts start" 2>/dev/null || true
    pkill -f "react-scripts/scripts/start" 2>/dev/null || true
}

SCAS_DIR="${SCAS_DIR:-$WORKSPACE_ROOT/src/smart_cart_api_server}"
start_scas() {
    $NO_WEB && { log "Skipping SCAS (--no-web)"; return 0; }
    if [[ ! -d "$SCAS_DIR" ]]; then
        log "  WARNING: SCAS dir not found, skipping"; return 0
    fi
    if ! command -v poetry >/dev/null 2>&1 && [[ ! -x "$HOME/.local/bin/poetry" ]]; then
        log "  WARNING: poetry not installed, skipping SCAS"; return 0
    fi
    log "Starting SCAS (Smart Cart API Server)..."
    local lf="$LOG_DIR/scas.log"
    local cwd; cwd="$(pwd)"
    cd "$SCAS_DIR"
    PATH="$HOME/.local/bin:$PATH" \
      API_SERVER_URL=http://localhost:8000 \
      RMF_SCAS_CARD_ID_CSV="$SCAS_DIR/CardId.csv" \
      setsid poetry run uvicorn smart_cart_api_server.endpoints.endpoints:app \
        --host 0.0.0.0 --port 9090 > "$lf" 2>&1 &
    save_pid "scas" $!
    cd "$cwd"
    log "  scas launched (PID $!)"
    if wait_for_http "http://localhost:9090/docs" 30; then
        log "  SCAS responding on :9090"
    else
        log "  WARNING: SCAS not responding (see $lf)"
    fi
}

stop_scas() {
    kill_by_pid "scas"
    pkill -f "smart_cart_api_server.endpoints.endpoints:app" 2>/dev/null || true
}

# --- Swisslog (read-only OTSAW) fleet ---
SWISSLOG_MOCK_CFG="$SCRIPT_DIR/configs/swisslog/mock_swisslog.yaml"
SWISSLOG_DRIVER_CFG="$SCRIPT_DIR/configs/swisslog/read_only_sim.yaml"
SWISSLOG_NAV="$SIM_ROOT/install/cgh_maps/share/cgh_maps/maps/cgh_deploy/nav_graphs/4.yaml"

start_swisslog_mock() {
    log "Starting Swisslog mock MQTT publisher..."
    if [[ -f "$PID_DIR/swisslog_mock.pid" ]]; then
        local pid; pid=$(cat "$PID_DIR/swisslog_mock.pid")
        if kill -0 "$pid" 2>/dev/null; then
            log "  already running (PID $pid)"; return 0
        fi
    fi
    local lf="$LOG_DIR/swisslog_mock.log"
    PYTHONNOUSERSITE= setsid python3 -u \
        "$SCRIPT_DIR/mock_swisslog/mock_swisslog_publisher.py" \
        --config "$SWISSLOG_MOCK_CFG" --rate 5 > "$lf" 2>&1 &
    save_pid "swisslog_mock" $!
    log "  PID $! (log: $lf)"
    sleep 1
}
stop_swisslog_mock() { kill_by_pid "swisslog_mock"; }

start_swisslog_adapter() {
    $NO_RMF_CORE && return 0
    if _already_running "swisslog_driver"; then
        log "  swisslog_driver already running"
    else
        log "Starting Swisslog read_only_fleet_driver..."
        local extra=()
        [[ -f "$SWISSLOG_NAV" ]] && extra=( -n "$SWISSLOG_NAV" )
        _launch_ros "swisslog_driver" cgh_mc_fleet_adapter_mir read_only_fleet_driver \
            -c "$SWISSLOG_DRIVER_CFG" "${extra[@]}" \
            --ros-args -r /fleet_states:=/read_only_fleet_states
    fi
    if _already_running "swisslog_fleet_adapter"; then
        log "  swisslog_fleet_adapter already running"
    else
        log "Starting read-only rmf_fleet_adapter..."
        local lf="$LOG_DIR/swisslog_fleet_adapter.log"
        ( setup_env
          set +u
          exec setsid ros2 run rmf_fleet_adapter read_only \
              --ros-args -r __node:=read_only_bots_fleet_adapter \
              -r /fleet_states:=/read_only_fleet_states \
              -p fleet_name:=read_only_bots \
              -p linear_velocity:=0.5 -p angular_velocity:=0.6 \
              -p linear_acceleration:=0.75 -p angular_acceleration:=2.0 \
              -p footprint_radius:=0.9 -p vicinity_radius:=1.2 \
              -p battery_voltage:=12.0 -p battery_capacity:=24.0 \
              -p battery_charging_current:=5.0 -p mass:=20.0 -p inertia:=10.0 \
              -p friction_coefficient:=0.22 -p ambient_power_drain:=20.0 \
              -p tool_power_drain:=0.0 -p delay_threshold:=5.0 \
              -p discovery_timeout:=60.0 \
              > "$lf" 2>&1 ) &
        save_pid "swisslog_fleet_adapter" $!
        log "  swisslog_fleet_adapter PID $!"
    fi
    sleep 2
}
stop_swisslog_adapter() {
    kill_by_pid "swisslog_fleet_adapter"
    kill_by_pid "swisslog_driver"
}


start_fleet_swisslog() {
    start_swisslog_mock
    start_rmf_core
    start_trajectory_server
    start_swisslog_adapter
}

stop_fleet_swisslog() {
    stop_swisslog_adapter
    if ! _already_running mc_linen_fleet_adapter \
         && ! _already_running mc_cssd_fleet_adapter \
         && ! _already_running ot_fleet_adapter; then
        stop_rmf_core
        stop_trajectory_server
    fi
    stop_swisslog_mock
}

status_fleet_swisslog() {
    echo "Swisslog components:"
    check_pid "swisslog_mock" || true
    check_pid "swisslog_driver" || true
    check_pid "swisslog_fleet_adapter" || true
}

start_fleet_all() {
    log "Starting full CGH simulation (all fleets incl. MB-B1)..."
    start_mc_linen_robots
    start_mc_cssd_robots
    start_ot_robots
    start_swisslog_mock
    start_ed_food_robots
    start_medication_flashbots
    start_portering_flashbots
    start_mc_lift
    start_ot_lift
    start_all_doors
    start_rmf_core
    start_trajectory_server
    start_api_server
    start_dashboard
    start_scas
    start_mc_lift_adapter
    start_ot_lift_adapter
    start_all_door_adapter
    start_mc_linen_adapter
    start_mc_cssd_adapter
    start_ot_adapter
    start_swisslog_adapter
    _wait_flashbot_mocks_ready 8
    start_ed_food_adapter
    start_medication_adapter
    start_portering_adapter
    start_lane_closure_mc_linen
    start_lane_closure_mc_cssd
    start_lane_closure_ot
    _start_mock_handlers "$MB_B1_HANDLER_GUIDS"
}

stop_fleet_all() {
    stop_dashboard
    stop_lane_closure_ot
    stop_lane_closure_mc_cssd
    stop_lane_closure_mc_linen
    stop_scas
    stop_api_server
    kill_by_pid "mock_handlers" 2>/dev/null || true
    stop_ed_food_adapter
    stop_medication_adapter
    stop_portering_adapter
    stop_swisslog_adapter
    stop_ot_adapter
    stop_mc_cssd_adapter
    stop_mc_linen_adapter
    stop_all_door_adapter
    stop_ot_lift_adapter
    stop_mc_lift_adapter
    stop_trajectory_server
    stop_rmf_core
    stop_swisslog_mock
    stop_ed_food_robots
    stop_medication_flashbots
    stop_portering_flashbots
    stop_mc_linen_robots
    stop_mc_cssd_robots
    stop_ot_robots
    stop_mc_lift
    stop_ot_lift
    stop_all_doors
    stop_mqtt_broker
}

status_fleet_ot() {
    echo "OT components:"
    for e in "${OT_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        check_pid "mock_robot_${name}" || true
        if curl -sf "http://127.0.0.1:${port}/status" >/dev/null 2>&1; then
            echo "    HTTP :${port}: OK"
        fi
    done
    check_pid "mock_lift_ot_lf001" || true
    check_pid "mock_doors_all" || check_pid "mock_doors_ot" || true
    if $NO_RMF_CORE; then return; fi
    echo "  OT adapters:"
    check_pid "ot_lift_adapter" || true
    check_pid "all_door_adapter" || check_pid "ot_door_adapter" || true
    check_pid "ot_fleet_adapter" || true
    check_pid "lane_closure_ot" || true
}

status_fleet_mc_cssd() {
    echo "MC-CSSD components:"
    for e in "${MC_CSSD_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        check_pid "mock_robot_${name}" || true
        if curl -sf "http://127.0.0.1:${port}/status" >/dev/null 2>&1; then
            echo "    HTTP :${port}: OK"
        fi
    done
    check_pid "mc_cssd_fleet_adapter" || true
    check_pid "lane_closure_mc_cssd" || true
}

status_fleet_mc_linen() {
    echo "MC-Linen components:"
    for e in "${MC_LINEN_ROBOTS[@]}"; do
        local name="${e%%:*}" port="${e##*:}"
        check_pid "mock_robot_${name}" || true
        if curl -sf "http://127.0.0.1:${port}/status" >/dev/null 2>&1; then
            echo "    HTTP :${port}: OK"
        fi
    done
    check_pid "mock_lift_mc_lf002" || true
    check_pid "mock_doors_all" || check_pid "mock_doors_mc" || true
    if $NO_RMF_CORE; then return; fi
    echo "  RMF core:"
    for l in rmf_traffic_schedule rmf_traffic_blockade rmf_building_map_server \
             rmf_mutex_group_supervisor rmf_door_supervisor rmf_lift_supervisor \
             rmf_task_dispatcher; do
        check_pid "$l" || true
    done
    check_pid "rmf_visualization" || true
    if ss -tln 2>/dev/null | grep -q ':8006 '; then
        echo "    ws://localhost:8006 (trajectory server): OK"
    else
        echo "    ws://localhost:8006 (trajectory server): DEAD"
    fi
    echo "  MC adapters:"
    check_pid "mc_lift_adapter" || true
    check_pid "all_door_adapter" || check_pid "mc_door_adapter" || true
    check_pid "mc_linen_fleet_adapter" || true
    check_pid "lane_closure_mc_linen" || true
    check_pid "scas" || true
}

# --- Commands ---

cmd_start() {
    mkdir -p "$LOG_DIR" "$PID_DIR"
    setup_env
    log "======================================"
    log "Starting CGH Simulation (fleet=$FLEET)"
    log "======================================"
    log "Pre-start cleanup (sweep stale processes from prior aborted runs)..."
    stop_delivery_task_logger
    stop_cleanup_stragglers
    ( setup_env; timeout 3 ros2 daemon stop ) >/dev/null 2>&1 || true
    rm -f "$PID_DIR"/*.pid 2>/dev/null || true
    check_mqtt
    case "$FLEET" in
        mc-linen)  start_fleet_mc_linen ;;
        mc-cssd)   start_fleet_mc_cssd ;;
        mc-all)    start_fleet_mc_all ;;
        ed-food)     start_fleet_ed_food ;;
        medication)  start_fleet_medication ;;
        mb-b1)       start_fleet_mb_b1 ;;
        ot)        start_fleet_ot ;;
        swisslog)  start_fleet_swisslog ;;
        all)       start_fleet_all ;;
        *)         log "Unknown fleet: $FLEET"; exit 1 ;;
    esac
    if wait_for_http "http://localhost:8000/tasks?limit=1" 3; then
        start_delivery_task_logger
    fi
    log "Start complete. Logs in $LOG_DIR/"
}

stop_cleanup_stragglers() {
    local patterns=(
        "rmf_traffic_schedule"
        "rmf_traffic_blockade"
        "rmf_fleet_adapter"
        "rmf_task_dispatcher"
        "rmf_door_supervisor"
        "rmf_lift_supervisor"
        "rmf_mutex_group_supervisor"
        "rmf_building_map_server"
        "building_map_server"
        "rmf_visualization"
        "schedule_visualizer"
        "cgh_mc_fleet_adapter_mir"
        "cgh_fleet_adapter_mir"
        "lane_closure"
        "cgh_lift_adapter"
        "cgh_door_adapter"
        "read_only_fleet_driver"
        "fleet_adapter_flashbot_full_control"
        "mock_mir_robot"
        "mock_flashbot_mqtt.py"
        "mock_lift"
        "mock_doors"
        "mock_swisslog"
        "react-scripts"
        "uvicorn.*api_server"
        "uvicorn.*smart_cart_api_server"
        "api_server.app"
        "-m api_server"
        "-m smart_cart_api_server"
        "delivery_task_logger.py"
    )
    local killed=0
    local self=$$
    local parent=$PPID
    local pat pids pid
    for pat in "${patterns[@]}"; do
        pids=$(pgrep -f "$pat" 2>/dev/null | grep -vE "^(${self}|${parent})$" || true)
        for pid in $pids; do
            if kill -9 "$pid" 2>/dev/null; then
                log "Swept stale process matching '$pat' (PID $pid)"
                killed=$((killed+1))
            fi
        done
    done
    if [[ $killed -gt 0 ]]; then
        log "Cleanup killed $killed straggler process(es)"
    fi
}

cmd_stop() {
    log "======================================"
    log "Stopping CGH Simulation (fleet=$FLEET)"
    log "======================================"
    case "$FLEET" in
        mc-linen) stop_fleet_mc_linen ;;
        mc-cssd)  stop_fleet_mc_cssd ;;
        mc-all)   stop_fleet_mc_all ;;
        ed-food)    stop_fleet_ed_food ;;
        medication) stop_fleet_medication ;;
        mb-b1)      stop_fleet_mb_b1 ;;
        ot)       stop_fleet_ot ;;
        swisslog) stop_fleet_swisslog ;;
        all)      stop_fleet_all ;;
    esac
    stop_delivery_task_logger
    stop_cleanup_stragglers
    log "Stop complete."
}

cmd_status() {
    case "$FLEET" in
        mc-linen) status_fleet_mc_linen ;;
        mc-cssd)  status_fleet_mc_cssd ;;
        mc-all)   status_fleet_mc_linen; status_fleet_mc_cssd ;;
        ed-food)    status_fleet_ed_food ;;
        medication) status_fleet_medication ;;
        mb-b1)      status_fleet_mb_b1 ;;
        ot)       status_fleet_ot ;;
        swisslog) status_fleet_swisslog ;;
        all)      status_fleet_mc_linen; status_fleet_mc_cssd; status_fleet_ot; status_fleet_swisslog; status_fleet_mb_b1 ;;
        *) log "status for $FLEET not implemented"; exit 1 ;;
    esac
}

case "$COMMAND" in
    start)   cmd_start ;;
    stop)    cmd_stop ;;
    status)  cmd_status ;;
    restart) cmd_stop; cmd_start ;;
    help|*)
        sed -n '2,12p' "$0" | sed 's/^# //; s/^#//'
        ;;
esac
