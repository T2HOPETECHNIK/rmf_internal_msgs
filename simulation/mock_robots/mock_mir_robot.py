#!/usr/bin/env python3
"""
Mock MiR Robot Server for CGH RMF Simulation (MC-Linen fleet).

FastAPI server mimicking the MiR250 REST API. The fleet adapter connects
to this instead of a real robot. Supports movement interpolation, map
switching, mission lifecycle, registers, and battery simulation.

Endpoints are mounted under both `/` and `/api/v2.0.0/` so the adapter
base_url `http://127.0.0.1:<port>/api/v2.0.0/` works directly.

Usage:
  python3 mock_mir_robot.py --port 22004 --name mir004 --config configs/robots/mir004.yaml
"""

import argparse
import asyncio
import math
import time
import uuid
from typing import Optional

import uvicorn
import yaml
from fastapi import FastAPI, Request

# ---------------------------------------------------------------------------
# CGH MC map / mission definitions
# ---------------------------------------------------------------------------

MAPS = [
    {"name": "CGH MC Basement 1", "guid": "map_mc_b1_guid"},
    {"name": "CGH MC Level 1", "guid": "map_mc_l1_guid"},
    {"name": "CGH MC Level 2", "guid": "map_mc_l2_guid"},
    {"name": "CGH MC Level 3", "guid": "map_mc_l3_guid"},
    {"name": "CGH MC Level 4", "guid": "map_mc_l4_guid"},
    {"name": "CGH MOT Basement 1", "guid": "map_ot_b1_guid"},
    {"name": "CGH MOT Level 3", "guid": "map_ot_l3_guid"},
]
MAPS_BY_NAME = {m["name"]: m["guid"] for m in MAPS}
MAPS_BY_GUID = {m["guid"]: m["name"] for m in MAPS}

# RMF level <-> MiR map
RMF_LEVEL_TO_MAP = {
    "CSSD_MC-B1": "CGH MC Basement 1",
    "CSSD_MC-L1": "CGH MC Level 1",
    "CSSD_MC-L2": "CGH MC Level 2",
    "CSSD_MC-L3": "CGH MC Level 3",
    "CSSD_MC-L4": "CGH MC Level 4",
    "CSSD_OT-B1": "CGH MOT Basement 1",
    "CSSD_OT-L3": "CGH MOT Level 3",
}

MISSIONS = [
    {"name": "rmf_move", "guid": "rmf_move_guid"},
    {"name": "rmf_move_to_position", "guid": "rmf_move_to_position_guid"},
    {"name": "rmf_dock_and_charge", "guid": "rmf_dock_and_charge_guid"},
    {"name": "rmf_localize", "guid": "rmf_localize_guid"},
    {"name": "rmf_dock_to_cart", "guid": "rmf_dock_to_cart_guid"},
    {"name": "rmf_pickup_cart", "guid": "rmf_pickup_cart_guid"},
    {"name": "rmf_dropoff_cart", "guid": "rmf_dropoff_cart_guid"},
    {"name": "rmf_exit_lot", "guid": "rmf_exit_lot_guid"},
    {"name": "rmf_update_footprint", "guid": "rmf_update_footprint_guid"},
    {"name": "rmf_cart_footprint", "guid": "rmf_cart_footprint_guid"},
    {"name": "rmf_wait", "guid": "rmf_wait_guid"},
]
MISSIONS_BY_GUID = {m["guid"]: m for m in MISSIONS}
MISSIONS_BY_NAME = {m["name"]: m for m in MISSIONS}

# Lift waypoints for MC lift cgh-mc-romi-lf002 (one per level)
# Coordinates from mir_mc_linen_config.yaml reference_coordinates.
_POSITIONS: list[dict] = []


def _add_pos(name, type_id, map_name, x=0.0, y=0.0, orientation=0.0):
    map_guid = MAPS_BY_NAME.get(map_name, map_name)
    p = {
        "name": name,
        "guid": f"pos_{len(_POSITIONS) + 1:04d}_guid",
        "type_id": type_id,
        "pos_x": x,
        "pos_y": y,
        "orientation": orientation,
        "map_id": map_guid,
        "map": map_guid,
    }
    _POSITIONS.append(p)


# MiR position type for charging/docking stations.
_CHARGER_TYPE_IDS = {20}


def _robot_at_charger(robot, tol=2.0):
    """True if the robot is physically parked on a charger waypoint (type 20)
    on its current map, within `tol` metres. Used to re-report the charging
    state after a dock-and-charge mission was interrupted by fleet re-planning."""
    pos = robot.status.get("position") or {}
    rx, ry = pos.get("x"), pos.get("y")
    if rx is None or ry is None:
        return False
    rmap = robot.status.get("map_id")
    for p in _POSITIONS:
        if p["type_id"] not in _CHARGER_TYPE_IDS:
            continue
        if rmap and p.get("map_id") and p["map_id"] != rmap:
            continue
        if abs(p["pos_x"] - rx) <= tol and abs(p["pos_y"] - ry) <= tol:
            return True
    return False


# Lift waypoints
_add_pos("MC_B1_Lift", 25, "CGH MC Basement 1", 144.073,  3.138)
_add_pos("MC_L1_Lift", 25, "CGH MC Level 1",     23.562,  2.801)
_add_pos("MC_L1_Lift_Entry", 11, "CGH MC Level 1",  19.8,    3.05)
_add_pos("MC_L2_Lift", 25, "CGH MC Level 2",     62.177,  2.802)
_add_pos("MC_L2_Lift_Entry", 11, "CGH MC Level 2",  54.5,    8.4)
_add_pos("MC_L3_Lift", 25, "CGH MC Level 3",     84.711,  2.679)
_add_pos("MC_L4_Lift", 25, "CGH MC Level 4",     67.243,  2.692)

# Chargers (MiR-frame coords; must match each robot's spawn in configs/robots/)
_add_pos("MC_Linen_Charger_1", 20, "CGH MC Basement 1", 94.229, 48.345)
_add_pos("MC_Linen_Charger_2", 20, "CGH MC Basement 1", 94.243, 49.418)
_add_pos("MC_CSSD_Charger_1",  20, "CGH MC Basement 1", 26.440, 180.248)
_add_pos("MC_CSSD_Charger_2",  20, "CGH MC Basement 1", 26.459, 181.238)
_add_pos("MC_CSSD_Charger_3",  20, "CGH MC Basement 1", 27.100, 187.315)
_add_pos("MC_CSSD_Charger_4",  20, "CGH MC Basement 1", 28.270, 187.334)

# ED food portering (nav graph 5; MiR coords from 2-pair B1 lstsq fit)
_add_pos("ED_MB_Food_Charger_1", 20, "CGH MC Basement 1", 26.342, 183.072)
_add_pos("ED_MB_Food_Charger_2", 20, "CGH MC Basement 1", 26.313, 184.151)
_add_pos("Kitchen_Trolley_Clean_Pick-up1", 11, "CGH MC Basement 1", 16.526, 115.857)
_add_pos("Kitchen_Trolley_Clean_Pick-up2", 11, "CGH MC Basement 1", 16.545, 114.325)
_add_pos("Kitchen_Trolley_Dirty_Drop-off", 11, "CGH MC Basement 1", 24.005, 128.826)
_add_pos("Kitchen_Trolley_Clean_Dropoff", 11, "CGH MC Basement 1", 119.375, 162.595)
_add_pos("Kitchen_Trolley_Dirty_Pick-up", 11, "CGH MC Basement 1", 117.099, 164.933)

# Medication MiR fleet "medic" (nav graph 6; MiR-frame charger coords, must
# match medic_1..3 spawns in configs/robots/). Non-charger task waypoints are
# created at runtime by the adapter via positions_post.
_add_pos("Medi_Temp_Charger_1", 20, "CGH MC Basement 1", 29.277, 177.324)
_add_pos("Medi_Temp_Charger_2", 20, "CGH MC Basement 1", 30.269, 177.306)
_add_pos("Medi_Temp_Charger_3", 20, "CGH MC Basement 1", 126.012, 155.522)

# Portering MiR fleet "porter" (nav graph 7; MiR-frame charger coords, must
# match porter_1..4 spawns in configs/robots/).
_add_pos("Port_Temp_Charger_1", 20, "CGH MC Basement 1", 71.637, 116.369)
_add_pos("Port_Temp_Charger_2", 20, "CGH MC Basement 1", 72.414, 115.567)
_add_pos("Port_Temp_Charger_3", 20, "CGH MC Basement 1", 73.174, 114.803)
_add_pos("Port_Temp_Charger_4", 20, "CGH MC Basement 1", 73.882, 114.095)

# OT lift waypoints (cgh-mb-romi-lf001)
# Coords transformed from nav-graph RMF coords via OT reference_coordinates
# (4-pair lstsq fit per level). Switched the formerly type-11 "entry"
# siblings to type-26 (LIFT_ENTRY) so the adapter's update_known_positions
# allow-list keeps them; the production MiR uses them as direction-keyed
# localize markers.
_add_pos("CSSD_B1_to_L3_Lift", 25, "CGH MOT Basement 1", 133.291, -11.511)
_add_pos("CSSD_L3_to_B1_Lift", 26, "CGH MOT Basement 1", 133.291, -11.511)
_add_pos("MOT_L3_to_B1_Lift",  25, "CGH MOT Level 3",     31.122, -50.452)
_add_pos("MOT_B1_to_L3_Lift",  26, "CGH MOT Level 3",     31.122, -50.452)

# Line-follow start markers referenced by the enter_lift dock_name JSON in
# cgh_deploy.building.yaml. They exist only inside that JSON (no nav-graph
# waypoint of these names) -- production MiRs have them registered via the
# MiR web UI as line-follow start markers. The mock needs them so
# mir_api.dock() does not trip its `assert start_wp is not None`. Place
# at the cabin coord; only the start_waypoint's existence (not its
# position) drives behaviour.
_add_pos("B1_Lift_Entry",       26, "CGH MOT Basement 1", 133.291, -11.511)
_add_pos("Lift_L3_to_B1_Stop",  26, "CGH MOT Level 3",     31.122, -50.452)

# MC line-follow start markers referenced by enter_lift dock JSON in the
# building yaml (MC_B1/L1/L2_Lift_Entry) plus localize start markers used
# by non-lift rmf_follow_line missions (2E_Localise_point_2,
# MC_L4_Door_3_Entry_Linen). Type 26 (LIFT_ENTRY) so the OT/MC adapter
# update_known_positions filter keeps them. Coords are placeholders --
# the dock() assertion only checks existence; movement is driven by
# end_waypoint, not start_waypoint.
# Coords transformed from nav-graph RMF coords via fleet config
# reference_coordinates (B1 = explicit affine; L1-L4 = 4-pair lstsq fit).
# See bugs-fixed.md #12 for derivation.
_add_pos("MC_B1_Lift_Entry",            26, "CGH MC Basement 1", 140.118,  2.869)
_add_pos("MC_L1_Lift_Entry",            26, "CGH MC Level 1",     19.741,  3.064)
_add_pos("MC_L2_Lift_Entry",            26, "CGH MC Level 2",     58.442,  2.787)
_add_pos("MC_L4_Door_3_Entry_Linen",    26, "CGH MC Level 4",     41.398, 27.134)
_add_pos("2E_Localise_point_2",         26, "CGH MC Level 2",     14.136, 21.672)

# OT chargers (MiR-frame coords; must match mir001/002/003 spawn positions)
_add_pos("24V_Charger_1", 20, "CGH MOT Level 3", 35.996, -7.851)
_add_pos("24V_Charger_2", 20, "CGH MOT Level 3", 34.747, -7.366)
_add_pos("24V_Charger_3", 20, "CGH MOT Level 3", 32.457, -7.231)

POSITIONS_BY_GUID = {p["guid"]: p for p in _POSITIONS}
POSITIONS_BY_NAME = {p["name"]: p for p in _POSITIONS}

# Mission action templates queried by the fleet adapter
_MISSION_ACTIONS = {
    "rmf_move_to_position_guid": [
        {"action_type": "move", "guid": str(uuid.uuid4()),
         "parameters": [{"id": "end_waypoint", "input_name": "end_waypoint", "value": ""}]}
    ],
    "rmf_dock_and_charge_guid": [
        {"action_type": "move", "guid": str(uuid.uuid4()),
         "parameters": [{"id": "end_waypoint", "input_name": "end_waypoint", "value": ""}]},
        {"action_type": "docking", "guid": str(uuid.uuid4()),
         "parameters": [
             {"id": "end_waypoint", "input_name": "end_waypoint", "value": ""},
             {"id": "charger_marker_type", "input_name": "charger_marker_type", "value": ""},
         ]}
    ],
    "rmf_dock_to_cart_guid": [
        {"action_type": "docking", "guid": str(uuid.uuid4()),
         "parameters": [
             {"id": "end_waypoint", "input_name": "end_waypoint", "value": ""},
             {"id": "cart_marker", "input_name": "cart_marker", "value": ""},
             {"id": "cart_marker_type", "input_name": "cart_marker_type", "value": ""},
         ]}
    ],
    "rmf_pickup_cart_guid": [
        {"action_type": "move", "guid": str(uuid.uuid4()),
         "parameters": [{"id": "end_waypoint", "input_name": "end_waypoint", "value": ""}]}
    ],
    "rmf_dropoff_cart_guid": [
        {"action_type": "move", "guid": str(uuid.uuid4()),
         "parameters": [{"id": "end_waypoint", "input_name": "end_waypoint", "value": ""}]}
    ],
    "rmf_exit_lot_guid": [
        {"action_type": "move", "guid": str(uuid.uuid4()),
         "parameters": [{"id": "end_waypoint", "input_name": "end_waypoint", "value": ""}]}
    ],
}


class MockMirRobot:
    def __init__(self, name: str, port: int,
                 initial_map: str = "CGH MC Basement 1",
                 initial_x: float = 5.0, initial_y: float = 5.0,
                 initial_orientation: float = 0.0,
                 battery: float = 100.0,
                 move_speed: float = 1.5,
                 fleet_name: str = ""):
        self.name = name
        self.port = port
        self.move_speed = max(0.01, move_speed)
        self.fleet_name = fleet_name

        self.status = {
            "mode_id": 7,
            "mission_queue_id": 0,
            "errors": [],
            "distance_to_next_target": 0.0,
            "battery_percentage": float(battery),
            "map_id": MAPS_BY_NAME.get(initial_map, initial_map),
            # Start in "Charging..." state so the fleet adapter's is_charging()
            # check returns True immediately.  This lets the Python adapter call
            # override_status('charging') on its first update tick, which in turn
            # lets the C++ fleet adapter run its battery-SOC check and release the
            # robot (battery is already at recharge_soc=1.0 on first boot).
            "mission_text": "Charging... Waiting for new mission...",
            "state_id": 11,
            "state_text": "Charging",
            "position": {
                "x": float(initial_x),
                "y": float(initial_y),
                "orientation": float(initial_orientation),
            },
        }

        # PLC-style registers (0..99)
        self.registers = [{"id": i, "value": 0} for i in range(100)]

        self.mission_queue: list[dict] = []
        self.mission_queue_by_id: dict[int, dict] = {}
        self.next_queue_id = 1

        # Per-instance mission action templates (adapter may POST to register waypoints)
        self.mission_actions = {k: list(v) for k, v in _MISSION_ACTIONS.items()}

        # Positions registered at runtime by the adapter
        self.extra_positions: list[dict] = []

        # IO module state: pin 2 is cart latch (1 = no cart)
        self.io_state = [1, 1, 1, 1, 1, 1, 1, 1]

        self._cancel_event: Optional[asyncio.Event] = None

        # -- E-stop simulation --
        # When engaged: mission execution is aborted, the interpolation loop
        # halts in place, the queue worker refuses to start pending missions,
        # and PUT /status cannot silently flip state_id away from ERROR.
        # Released via POST /simulate/estop/release.
        self._estop_engaged = False
        self._estop_engaged_at: Optional[float] = None

    # -- helpers --

    def log(self, msg: str):
        pos = self.status["position"]
        map_name = MAPS_BY_GUID.get(self.status["map_id"], self.status["map_id"])
        print(f"[{self.name}:{self.port}] {msg}  "
              f"(pos={pos['x']:.1f},{pos['y']:.1f} map={map_name} "
              f"state={self.status['state_id']})", flush=True)

    def get_all_positions(self) -> list[dict]:
        return _POSITIONS + self.extra_positions

    def get_position_by_guid(self, guid: str) -> Optional[dict]:
        if guid in POSITIONS_BY_GUID:
            return POSITIONS_BY_GUID[guid]
        for p in self.extra_positions:
            if p.get("guid") == guid:
                return p
        return None

    def queue_mission(self, body: dict) -> dict:
        qid = self.next_queue_id
        self.next_queue_id += 1
        entry = {
            "id": qid,
            "mission_id": body.get("mission_id", ""),
            "parameters": body.get("parameters", []),
            "state": "Pending",
            "finished": False,
            "started": None,
        }
        self.mission_queue.append(entry)
        self.mission_queue_by_id[qid] = entry
        return entry

    def parse_target(self, entry: dict) -> Optional[dict]:
        mid = entry.get("mission_id", "")
        params = entry.get("parameters", [])

        if mid == "rmf_move_guid":
            t = {}
            for p in params:
                pid = p.get("id", "")
                if pid == "X": t["x"] = float(p["value"])
                elif pid == "Y": t["y"] = float(p["value"])
                elif pid == "Orientation": t["orientation"] = float(p["value"])
            if "x" in t and "y" in t:
                return t

        elif mid in ("rmf_move_to_position_guid", "rmf_dock_and_charge_guid",
                     "rmf_dock_to_cart_guid", "rmf_pickup_cart_guid",
                     "rmf_dropoff_cart_guid", "rmf_exit_lot_guid"):
            for p in params:
                inp = p.get("input_name", p.get("id", ""))
                if inp in ("end_waypoint", "position"):
                    pos = self.get_position_by_guid(p.get("value", ""))
                    if pos:
                        return {
                            "x": pos["pos_x"], "y": pos["pos_y"],
                            "orientation": pos.get("orientation", 0.0),
                            "map_guid": pos.get("map_id"),
                        }

        # rmf_follow_line / enter_lift -- mission GUID is assigned dynamically
        # at startup (POST /missions), so match by name. Both OT and MC
        # adapters use this for lift entry. Routes the robot to the
        # end_waypoint position (the lift cabin).
        elif MISSIONS_BY_GUID.get(mid, {}).get("name") == "rmf_follow_line":
            for p in params:
                inp = p.get("input_name", p.get("id", ""))
                if inp == "end_waypoint":
                    pos = self.get_position_by_guid(p.get("value", ""))
                    if pos:
                        return {
                            "x": pos["pos_x"], "y": pos["pos_y"],
                            "orientation": pos.get("orientation", 0.0),
                            "map_guid": pos.get("map_id"),
                        }

        elif mid == "rmf_localize_guid":
            target_map_guid = None
            target_pos = None
            for p in params:
                inp = p.get("input_name", p.get("id", ""))
                if inp == "position_estimate":
                    pos = self.get_position_by_guid(p.get("value", ""))
                    if pos:
                        target_pos = pos
                        target_map_guid = pos.get("map_id")
                elif inp == "map" and not target_map_guid:
                    target_map_guid = MAPS_BY_NAME.get(p.get("value", ""),
                                                       p.get("value"))
            if target_map_guid:
                self.status["map_id"] = target_map_guid
                self.log(f"Localized to {MAPS_BY_GUID.get(target_map_guid, target_map_guid)}")
                if target_pos:
                    self.status["position"]["x"] = target_pos["pos_x"]
                    self.status["position"]["y"] = target_pos["pos_y"]
                    self.status["position"]["orientation"] = target_pos.get("orientation", 0.0)
            return None

        elif mid == "rmf_update_footprint_guid":
            return None

        return None

    async def execute_mission(self, entry: dict):
        # E-stopped: refuse to start, leave pending for later release
        if self._estop_engaged:
            return
        entry["state"] = "Executing"
        entry["started"] = time.time()
        self.status["mission_queue_id"] = entry["id"]
        self.status["state_id"] = 5
        self.status["state_text"] = "Executing"
        mission_name = MISSIONS_BY_GUID.get(entry["mission_id"], {}).get(
            "name", entry["mission_id"])
        self.status["mission_text"] = mission_name

        self._cancel_event = asyncio.Event()
        target = self.parse_target(entry)

        if target is not None:
            if "map_guid" in target and target["map_guid"]:
                self.status["map_id"] = target["map_guid"]
            await self._interp_move(target["x"], target["y"],
                                    target.get("orientation", 0.0))

        # rmf_dock_and_charge: after reaching the charger, hold in a
        # "Charging..." state (real MiR behaviour).  The fleet adapter's
        # is_charging() checks for this text to confirm docking succeeded
        # and triggers override_status('charging').  We stay here until
        # the mission is explicitly aborted (i.e. a new navigation command
        # clears the queue via DELETE /mission_queue).
        if entry["state"] != "Aborted" and entry["mission_id"] == "rmf_dock_and_charge_guid":
            self.status["state_id"] = 11  # MiR charging state
            self.status["state_text"] = "Charging"
            self.status["mission_text"] = "Charging... Waiting for new mission..."
            while entry["state"] == "Executing":
                if self._cancel_event and self._cancel_event.is_set():
                    entry["state"] = "Aborted"
                    break
                await asyncio.sleep(0.2)

        if entry["state"] != "Aborted":
            entry["state"] = "Done"
            entry["finished"] = True

        self.status["mission_queue_id"] = 0
        # Don't clobber the EmergencyStop state if press_estop fired
        # while this mission was in flight.
        if not self._estop_engaged:
            self.status["state_id"] = 3
            self.status["state_text"] = "Ready"
            self.status["mission_text"] = "Idle"
        self._cancel_event = None

    async def _interp_move(self, tx: float, ty: float, to_: float):
        sx = self.status["position"]["x"]
        sy = self.status["position"]["y"]
        dist = math.hypot(tx - sx, ty - sy)
        if dist < 0.001:
            self.status["position"]["orientation"] = to_
            await asyncio.sleep(0.2)
            return
        duration = dist / self.move_speed
        steps = max(2, int(duration * 5))
        for i in range(1, steps + 1):
            if self._cancel_event and self._cancel_event.is_set():
                return
            f = i / steps
            self.status["position"]["x"] = sx + (tx - sx) * f
            self.status["position"]["y"] = sy + (ty - sy) * f
            self.status["distance_to_next_target"] = dist * (1 - f)
            # Battery drain 0.001% per tick
            self.status["battery_percentage"] = max(
                0.0, self.status["battery_percentage"] - 0.001)
            await asyncio.sleep(duration / steps)
        self.status["position"]["orientation"] = to_
        self.status["distance_to_next_target"] = 0.0

    # -- E-stop simulation --

    def press_estop(self) -> dict:
        """Engage the e-stop. Freezes the robot in place, aborts any running
        mission, and makes EmergencyStop state sticky across PUT /status
        calls. Pending missions stay queued but will not start until release.
        """
        if self._estop_engaged:
            return {
                "status": "already_engaged",
                "robot": self.name,
                "position": dict(self.status["position"]),
                "state_text": self.status["state_text"],
                "engaged_at": self._estop_engaged_at,
            }

        self._estop_engaged = True
        self._estop_engaged_at = time.time()

        # Abort any Executing mission and break out of the interpolation loop
        for entry in self.mission_queue:
            if entry.get("state") == "Executing":
                entry["state"] = "Aborted"
        if self._cancel_event is not None:
            self._cancel_event.set()

        # Freeze in place and set EmergencyStop state
        frozen_pos = dict(self.status["position"])
        self.status["state_id"] = 12  # MiRStateCode.ERROR
        self.status["state_text"] = "EmergencyStop"
        self.status["mission_text"] = "EmergencyStop"
        self.status["distance_to_next_target"] = 0.0
        self.status["mission_queue_id"] = 0

        self.log(f"ESTOP_PRESS: frozen at ({frozen_pos['x']:.2f},"
                 f"{frozen_pos['y']:.2f}) -> state=EmergencyStop")

        return {
            "status": "engaged",
            "robot": self.name,
            "position": frozen_pos,
            "state_text": "EmergencyStop",
            "state_id": 12,
            "engaged_at": self._estop_engaged_at,
        }

    def release_estop(self) -> dict:
        """Release the e-stop. Returns robot to Ready. Pending missions that
        were queued during the e-stop will now start naturally."""
        if not self._estop_engaged:
            return {
                "status": "not_engaged",
                "robot": self.name,
                "state_text": self.status["state_text"],
            }

        was_engaged_at = self._estop_engaged_at
        self._estop_engaged = False
        self._estop_engaged_at = None

        self.status["state_id"] = 3
        self.status["state_text"] = "Ready"
        self.status["mission_text"] = "Idle"
        self.status["errors"] = []

        self.log(f"ESTOP_RELEASE: engaged_for="
                 f"{time.time() - was_engaged_at:.1f}s -> state=Ready")

        return {
            "status": "released",
            "robot": self.name,
            "position": dict(self.status["position"]),
            "state_text": "Ready",
            "state_id": 3,
            "engaged_for_seconds": time.time() - was_engaged_at,
        }

    def estop_status(self) -> dict:
        return {
            "robot": self.name,
            "engaged": self._estop_engaged,
            "engaged_at": self._estop_engaged_at,
            "engaged_for_seconds": (
                time.time() - self._estop_engaged_at
                if self._estop_engaged_at is not None else None),
            "state_text": self.status["state_text"],
            "state_id": self.status["state_id"],
            "position": dict(self.status["position"]),
        }


# ---------------------------------------------------------------------------
# FastAPI app
# ---------------------------------------------------------------------------

def create_app(robot: MockMirRobot) -> FastAPI:
    app = FastAPI()

    async def queue_worker():
        while True:
            for entry in list(robot.mission_queue):
                if entry["state"] == "Pending":
                    try:
                        await robot.execute_mission(entry)
                    except Exception as e:
                        robot.log(f"mission error: {e}")
                        entry["state"] = "Aborted"
                        entry["finished"] = True
            await asyncio.sleep(0.2)

    async def battery_charger():
        """Charge battery at 0.5 %/s while docked (state_id 11) or idle, and
        keep an idle robot that is parked on its charger reporting the MiR
        charging state (11). Without this, a dock-and-charge mission that gets
        interrupted by fleet re-planning leaves the robot stuck at Ready/Idle
        (state 3) on the dashboard even though it is sitting on its charger."""
        while True:
            await asyncio.sleep(1.0)
            docked = robot.status["state_id"] == 11
            executing = any(e["state"] == "Executing" for e in robot.mission_queue)
            if (docked or not executing) and robot.status["battery_percentage"] < 100.0:
                robot.status["battery_percentage"] = min(
                    100.0, robot.status["battery_percentage"] + 0.5)
            # Re-report charging whenever the robot is idle on its charger so the
            # dashboard label stays correct regardless of mission churn. Never
            # override an EmergencyStop (12) or an in-flight mission (state 5).
            if (not executing and not robot._estop_engaged
                    and robot.status["state_id"] in (3, 11)
                    and _robot_at_charger(robot)):
                robot.status["state_id"] = 11
                robot.status["state_text"] = "Charging"
                robot.status["mission_text"] = "Charging... Waiting for new mission..."

    @app.on_event("startup")
    async def _start():
        asyncio.create_task(queue_worker())
        asyncio.create_task(battery_charger())

    # Register each handler under both /<path> and /api/v2.0.0/<path>.
    def dual(path, **kw):
        def deco(fn):
            app.add_api_route(path, fn, **kw)
            app.add_api_route("/api/v2.0.0" + path, fn, **kw)
            return fn
        return deco

    @dual("/status", methods=["GET"])
    async def get_status():
        return robot.status

    @dual("/status", methods=["PUT"])
    async def put_status(request: Request):
        body = await request.json()
        estopped = robot._estop_engaged
        if "state_id" in body and not estopped:
            robot.status["state_id"] = body["state_id"]
            if "state_text" not in body:
                robot.status["state_text"] = (
                    "Ready" if body["state_id"] == 3 else str(body["state_id"]))
        if "state_text" in body and not estopped:
            robot.status["state_text"] = body["state_text"]
        if "position" in body and not estopped:
            for k in ("x", "y", "orientation"):
                if k in body["position"]:
                    robot.status["position"][k] = float(body["position"][k])
        if "clear_error" in body and not estopped:
            robot.status["errors"] = []
        if "battery_percentage" in body:
            robot.status["battery_percentage"] = float(body["battery_percentage"])
        return robot.status

    @dual("/missions", methods=["GET"])
    async def get_missions():
        return MISSIONS

    @dual("/missions", methods=["POST"])
    async def post_mission(request: Request):
        body = await request.json()
        mission = {
            "name": body.get("name", "unnamed"),
            "guid": str(uuid.uuid4()),
            "hidden": body.get("hidden", False),
            "group_id": body.get("group_id", "default_group_guid"),
        }
        MISSIONS.append(mission)
        MISSIONS_BY_GUID[mission["guid"]] = mission
        return mission

    @dual("/missions/{mission_id}", methods=["GET"])
    async def get_mission(mission_id: str):
        return MISSIONS_BY_GUID.get(mission_id, {"name": "unknown", "guid": mission_id})

    @dual("/missions/{mission_id}/actions", methods=["GET"])
    async def get_mission_actions(mission_id: str):
        if mission_id in robot.mission_actions:
            return robot.mission_actions[mission_id]
        if mission_id == "rmf_localize_guid":
            return [{
                "action_type": "switch_map",
                "guid": str(uuid.uuid4()),
                "parameters": [
                    {"input_name": "map", "value": ""},
                    {"input_name": "position_estimate", "value": ""},
                ],
            }]
        return []

    @dual("/missions/{mission_id}/actions", methods=["POST"])
    async def post_mission_action(mission_id: str, request: Request):
        body = await request.json()
        robot.mission_actions.setdefault(mission_id, [])
        action = dict(body)
        action["guid"] = str(uuid.uuid4())
        robot.mission_actions[mission_id].append(action)
        return action

    @dual("/missions/{mission_id}", methods=["DELETE"])
    async def delete_mission(mission_id: str):
        return {"status": "ok"}

    @dual("/actions/{action_type}", methods=["GET"])
    async def get_action_type(action_type: str):
        return {"action_type": action_type, "parameters": []}

    @dual("/maps", methods=["GET"])
    async def get_maps():
        return MAPS

    @dual("/maps/{map_id}/positions", methods=["GET"])
    async def get_map_positions(map_id: str):
        return [p for p in robot.get_all_positions() if p.get("map_id") == map_id]

    @dual("/positions", methods=["GET"])
    async def get_positions():
        return robot.get_all_positions()

    @dual("/positions/{pos_guid}", methods=["GET"])
    async def get_position(pos_guid: str):
        p = robot.get_position_by_guid(pos_guid)
        return p if p else {"error": "not found"}

    @dual("/positions", methods=["POST"])
    async def create_position(request: Request):
        body = await request.json()
        body["guid"] = str(uuid.uuid4())
        robot.extra_positions.append(body)
        return body

    @dual("/positions/{pos_guid}", methods=["PUT"])
    async def update_position(pos_guid: str, request: Request):
        body = await request.json()
        p = robot.get_position_by_guid(pos_guid)
        if p:
            p.update(body)
            return p
        body["guid"] = pos_guid
        robot.extra_positions.append(body)
        return body

    @dual("/positions/{pos_guid}", methods=["DELETE"])
    async def delete_position(pos_guid: str):
        return {"guid": pos_guid}

    @dual("/mission_queue", methods=["GET"])
    async def get_mission_queue():
        return robot.mission_queue

    @dual("/mission_queue/{queue_id}", methods=["GET"])
    async def get_mission_queue_item(queue_id: int):
        if queue_id in robot.mission_queue_by_id:
            return robot.mission_queue_by_id[queue_id]
        return {"id": queue_id, "state": "Done", "finished": True}

    @dual("/mission_queue", methods=["POST"])
    async def post_mission_queue(request: Request):
        body = await request.json()
        entry = robot.queue_mission(body)
        return {"id": entry["id"], "state": "Pending",
                "mission_id": entry["mission_id"]}

    @dual("/mission_queue/{queue_id}", methods=["DELETE"])
    async def delete_mission_queue_item(queue_id: int):
        if queue_id in robot.mission_queue_by_id:
            entry = robot.mission_queue_by_id[queue_id]
            was = entry["state"] == "Executing"
            entry["state"] = "Aborted"
            if was and robot._cancel_event:
                robot._cancel_event.set()
        return {"id": queue_id}

    @dual("/mission_queue", methods=["DELETE"])
    async def delete_all_mission_queue():
        for entry in robot.mission_queue:
            if entry["state"] in ("Pending", "Executing"):
                entry["state"] = "Aborted"
        if robot._cancel_event:
            robot._cancel_event.set()
        return []

    @dual("/registers", methods=["GET"])
    async def get_registers():
        return robot.registers

    @dual("/registers/{reg_id}", methods=["PUT"])
    async def put_register(reg_id: int, request: Request):
        body = await request.json()
        if 0 <= reg_id < len(robot.registers):
            robot.registers[reg_id]["value"] = body.get("value", 0)
            return robot.registers[reg_id]
        return {"error": "invalid register"}

    @dual("/mission_groups", methods=["GET"])
    async def get_mission_groups():
        return [{"name": "default", "guid": "default_group_guid"}]

    @dual("/mission_groups", methods=["POST"])
    async def create_mission_group(request: Request):
        body = await request.json()
        return {"name": body.get("name", "new"), "guid": str(uuid.uuid4())}

    @dual("/io_modules", methods=["GET"])
    async def get_io_modules():
        return [{"name": "MiR internal IOs", "guid": "io_internal_guid"}]

    @dual("/io_modules/{io_guid}/status", methods=["GET"])
    async def get_io_status(io_guid: str):
        return {"input_state": robot.io_state}

    @dual("/footprints", methods=["GET"])
    async def get_footprints():
        return [
            {"name": "MiR 250 minimum", "guid": "fp_mir250_min_guid"},
            {"name": "CGH MC Linen Cart", "guid": "fp_mc_linen_cart_guid"},
            {"name": "CGH MIR200", "guid": "fp_cgh_mir200_guid"},
            {"name": "HostShelfCart850", "guid": "fp_hostshelfcart850_guid"},
        ]

    @dual("/docking_offsets", methods=["GET"])
    async def get_docking_offsets():
        return [
            {"name": "Narrow asymmetric MiR500/1000 shelf",
             "guid": "docking_offset_charger_guid"},
            {"name": "Asymmetric MiR250 shelf",
             "guid": "docking_offset_cart_guid"},
        ]

    @dual("/wifi/connections", methods=["GET"])
    async def get_wifi():
        return [{"ssid": "mock_wifi", "connected": True}]

    @dual("/users/me", methods=["GET"])
    async def get_user():
        return {"username": "mock", "guid": "mock_user_guid"}

    @dual("/simulate/estop/press", methods=["POST"])
    async def estop_press():
        return robot.press_estop()

    @dual("/simulate/estop/release", methods=["POST"])
    async def estop_release():
        return robot.release_estop()

    @dual("/simulate/estop/status", methods=["GET"])
    async def estop_status():
        return robot.estop_status()

    @app.get("/")
    async def root():
        return {"robot": robot.name, "status": "running", "port": robot.port}

    return app


def load_config(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def main():
    parser = argparse.ArgumentParser(description="Mock MiR Robot Server (CGH MC)")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--name", type=str, required=True)
    parser.add_argument("--config", type=str)
    parser.add_argument("--host", type=str, default="127.0.0.1")
    parser.add_argument("--speed", type=float, default=1.5)
    args = parser.parse_args()

    initial_map = "CGH MC Basement 1"
    initial_x, initial_y, initial_ori = 5.0, 5.0, 0.0
    battery = 100.0
    fleet_name = ""
    speed = args.speed

    if args.config:
        cfg = load_config(args.config)
        initial_map = cfg.get("initial_map", initial_map)
        fleet_name = cfg.get("fleet", fleet_name)
        ip = cfg.get("initial_position", {})
        initial_x = ip.get("x", initial_x)
        initial_y = ip.get("y", initial_y)
        initial_ori = ip.get("orientation", initial_ori)
        battery = cfg.get("initial_battery", battery)
        speed = cfg.get("move_speed", speed)

    robot = MockMirRobot(
        name=args.name, port=args.port,
        initial_map=initial_map,
        initial_x=initial_x, initial_y=initial_y,
        initial_orientation=initial_ori,
        battery=battery, move_speed=speed,
        fleet_name=fleet_name,
    )
    app = create_app(robot)
    print(f"[{args.name}] starting on {args.host}:{args.port} "
          f"map={initial_map} pos=({initial_x},{initial_y}) batt={battery}%",
          flush=True)
    uvicorn.run(app, host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
