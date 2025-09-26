import os
import csv
from collections import defaultdict
from datetime import datetime
import socket
import sys
import time
import json
from copy import deepcopy

UDP_IP = "localhost"
UDP_PORT = 11301
FILE = "otsaw_renal_eastward.json"
FILE_SWISSLOG = "data/FromMC_only_MC_robot.csv"            # time,x,y,orientation,id,job,current_wp,checkpoints
#FILE_SWISSLOG = "data/ToMC_TestSet_with_Cord.csv"            # time,x,y,orientation,id,job,current_wp,checkpoints
SWISSLOG_WAYPOINTS = "data/Swisslog_Waypoints.csv"  # name,x,y,orientation
USE_CSV = True  # True = replay from CSV; False = synthetic list movement

print("UDP target IP:", UDP_IP)
print("UDP target port:", UDP_PORT)

# ----------------- direction lists (unchanged) -----------------
sw_waypoints_eastward = [
    "start_of_corridor_eastward",
    "MC.B1.OW1.WL51.ToMC_1",
    "MB.B1.WL004.XL11.TG.toL12_7",
    "MC.B1.WPDB51_ToMC_2",
    "MC.B1.OW1.ML.ToMC_3",
    "MC.B1.OW1.DB51.ToMC_6",
    "MC.B1.OW1.ML.ToMC_7",
    "MC.B1.OW1.ML.ToMC_8",
    "MC.B1.OW1.ML.ToMC_9",
    "MC.B1.OW1.ML.ToMC_11",
    "MC.B1.OW1.ML.WPDB52_ToMC_12",
    "MC.B1.OW1.WL51.ToMC_14",
    "MC.B1.OW1.WL51.ToMC_15",
    "MC.B1.OW1.DB52.ToMC_16",
    "MC.B1.OW1.DB52.ToMC_17",
    "MC.B1.OW1.ML.ToMC_18",
    "MC.B1.OW1.ML.ToMC_19",
    "MC.B1.OW1.ML.ToMC_20",
    "MC.B1.OW1.ML.ToMC_22",
    "MC.B1.OW1.ML.ToMC_23",
    "MC.B1.OW1.ML.ToMC_24",
    "MC.B1.OW1.WL52.ToMC_26",
    "MC.B1.OW1.WL52.ToMC_28",
    "MC.B1.OW1.WL53.ToMC_31",
    "MC.B1.OW1.WL53.ToMC_32",
    "MC.B1.ML.ToMC_33",
    "OutOfRenalArea_eastward",
]

sw_waypoints_westward = [
    "start_of_corridor_westward",
    "MC.B1.OW1.WL51.FromMC_44",
    "MC.B1.OW1.ML.FromMC_51",
    "MC.B1.OW1.WL53.FromMC_53",
    "MC.B1.OW1.WL53.FromMC_54",
    "MC.B1.OW1.ML.FromMC_56",
    "MC.B1.OW1.WL52.FromMC_57",
    "MC.B1.OW1.WL52.FromMC_59",
    "MC.B1.OW1.WL52.FromMC_60",
    "MC.B1.OW1.ML.FromMC_61",
    "MC.B1.OW1.ML.FromMC_62",
    "MC.B1.FromMC_63",
    "MC.B1.OW1.ML.FromMC_64",
    "MC.B1.OW1.ML.FromMC_65",
    "MC.B1.OW1.DB52.FromMC_67",
    "MC.B1.OW1.WL51.FromMC_70",
    "MC.B1.OW1.WL51.FromMC_71",
    "MC.B1.OW1.ML.WPFromMC_72",
    "MC.B1.OW1.ML.FromMC_73",
    "MC.B1.OW1.ML.FromMC_74",
    "MC.B1.OW1.ML.FromMC_75",
    "MC.B1.OW1.ML.FromMC_76",
    "MC.B1.OW1.ML.FromMC_77",
    "MC.B1.OW1.DB51.FromMC_80",
    "MC.B1.OW1.ML.FromMC_81",
    "MC.B1.OW1.WL51.FromMC_82",
    "OutOfRenalArea_westward",
]

# ----------------- helpers -----------------

def to_epoch(ts_str: str) -> tuple[int, int]:
    """Parse '13/9/2025 6:36' or '13/9/2025 6:36:12' -> (secs, usecs)."""
    ts_str = ts_str.strip()
    for fmt in ("%d/%m/%Y %H:%M:%S", "%d/%m/%Y %H:%M"):
        try:
            dt = datetime.strptime(ts_str, fmt)
            return int(dt.timestamp()), 0
        except ValueError:
            pass
    now = time.time()
    return int(now), int((now - int(now)) * 1_000_000)

def parse_checkpoint_field(cell: str) -> list[str]:
    """Split checkpoint cell safely. Prefer ';' or '|' in CSV; fallback to commas if quoted."""
    s = cell.strip()
    if not s:
        return []
    for sep in (';', "|"):
        if sep in s:
            return [w.strip() for w in s.split(sep) if w.strip()]
    return [w.strip() for w in s.split(',') if w.strip()]

def load_sw_waypoints_lut(csv_path: str) -> dict:
    """Load name,x,y,orientation -> {name: (x,y,theta)}"""
    if not os.path.exists(csv_path):
        print(f"CSV file {csv_path} does not exist.")
        sys.exit(1)
    lut = {}
    with open(csv_path, newline='', encoding='utf-8') as f:
        r = csv.reader(f)
        next(r, None)  # header
        for row in r:
            if len(row) < 4:
                continue
            name = row[0].strip()
            try:
                x = int(float(row[1]))
                y = int(float(row[2]))
                theta = float(row[3])
            except ValueError:
                continue
            lut[name] = (x, y, theta)
    print(f"Loaded {len(lut)} waypoints from Swisslog Waypoints CSV.")
    return lut

def packets_from_log_csv(csv_path: str, sw_wp_lut: dict):
    """
    Group rows by timestamp so we publish ONE packet per timestamp
    with ALL robots present at that time.

    CSV columns: time, x, y, orientation, id, job, current_wp, checkpoints
    """
    if not os.path.exists(csv_path):
        print(f"CSV file {csv_path} does not exist.")
        return

    # by_ts[(secs, usecs)] = { robot_id: robot_obj }
    by_ts = defaultdict(dict)

    with open(csv_path, newline='', encoding='utf-8') as f:
        r = csv.reader(f)
        header = next(r, None)  # skip header
        for row in r:
            if not row or all(not c.strip() for c in row):
                continue
            row += [''] * (8 - len(row))  # pad
            t_str, xs, ys, os_, id_s, job_s, cur_wp, cps = row[:8]

            # parse fields
            try:
                x = int(float(xs))
                y = int(float(ys))
                theta = float(os_)
                rid = int(id_s)
                job = int(job_s)
            except ValueError:
                continue

            secs, usecs = to_epoch(t_str)
            cur_wp = cur_wp.strip()
            cp_names = parse_checkpoint_field(cps)

            # build checkpoints with pose lookup
            checkpoints = []
            for idx, name in enumerate(cp_names):
                name = name.strip()
                if not name:
                    continue
                if name in sw_wp_lut:
                    cx, cy, co = sw_wp_lut[name]
                    checkpoints.append({
                        "name": name, "x": cx, "y": cy,
                        "orientation": co, "level": 1, "index": idx
                    })
                else:
                    checkpoints.append({
                        "name": name, "x": 0, "y": 0,
                        "orientation": 0.0, "level": 1, "index": idx
                    })

            robot_obj = {
                "id": rid,
                "status": 1,
                "jobId": job,
                "batteryLevel": 100,
                "currentNode": {"name": cur_wp, "x": x, "y": y, "orientation": theta, "level": 1},
                "nextNode": {},
                "targetNode": {},
                "currentPose": {"x": x, "y": y, "orientation": theta, "level": 1},
                "checkpoints": checkpoints,
            }

            # Keep the last row per robot for this timestamp (overwrite if repeated)
            by_ts[(secs, usecs)][rid] = robot_obj

    # Emit one packet per timestamp, with all robots
    for (secs, usecs) in sorted(by_ts.keys()):
        robots = [by_ts[(secs, usecs)][rid] for rid in sorted(by_ts[(secs, usecs)].keys())]
        yield {
            "timestamp": {"secs": secs, "usecs": usecs},
            "robots": robots
        }

# ----------------- sending paths -----------------

def use_list_waypoints(base_data, sock):
    """Your synthetic movement path; left as-is except for arg signature."""
    try:
        packet_count = 0
        while True:
            data = deepcopy(base_data)
            now = time.time()
            data["timestamp"]["secs"] = int(now)
            data["timestamp"]["usecs"] = int((now - int(now)) * 1_000_000)

            for robot in data["robots"]:
                rid = robot["id"]
                cur = robot.get("currentNode", {}).get("name", "Unknown")
                nxt = robot.get("nextNode", {}).get("name", "Unknown")
                print(f"[{packet_count}] Sending updated data... [{rid}] Current Node: {cur}, Next Node: {nxt}")

                if rid == 11 and cur in sw_waypoints_eastward:
                    i = sw_waypoints_eastward.index(cur)
                    if i + 1 < len(sw_waypoints_eastward):
                        robot["currentNode"]["name"] = sw_waypoints_eastward[i + 1]

            sock.sendto(json.dumps(data).encode("utf-8"), (UDP_IP, UDP_PORT))
            packet_count += 1
            base_data = data
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nUDP server shutting down...")
        sys.exit(0)

def use_swisslog_csv(base_data, sock, sw_wp_lut):
    """Replay packets built from the CSV and send them over UDP."""
    try:
        packet_count = 0
        for packet in packets_from_log_csv(FILE_SWISSLOG, sw_wp_lut):
            # merge into base_data shape (so any fields you keep in base json remain)
            data = deepcopy(base_data)
            data["timestamp"] = packet["timestamp"]
            data["robots"] = packet["robots"]

            for r in data["robots"]:
                rid = r["id"]
                cur = r.get("currentNode", {}).get("name", "Unknown")
                nxt = r.get("nextNode", {}).get("name", "Unknown")
                x = r.get("currentPose",{}).get("x", "Unknown")
                y = r.get("currentPose",{}).get("y", "Unknown")
                print(f"[{packet_count}] Sending updated data... [{rid}] Current Node: {cur}, x: {x}, y: {y}")

            sock.sendto(json.dumps(data).encode("utf-8"), (UDP_IP, UDP_PORT))
            packet_count += 1
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nUDP server shutting down...")
        sys.exit(0)

# ----------------- main -----------------

dir_path = os.path.dirname(os.path.realpath(__file__))
json_file_path = os.path.join(dir_path, FILE)

with open(json_file_path, 'r', encoding='utf-8') as f:
    base_data = json.load(f)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

if USE_CSV:
    # Load Swisslog Waypoints LUT for checkpoints / pose enrichment
    sw_wp_lut = load_sw_waypoints_lut(SWISSLOG_WAYPOINTS)
    use_swisslog_csv(base_data, sock, sw_wp_lut)
else:
    use_list_waypoints(base_data, sock)
