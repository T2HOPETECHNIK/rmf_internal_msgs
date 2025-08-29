import os
import socket
import sys
import time 
import json
import random
import re
from copy import deepcopy

UDP_IP = "localhost"
UDP_PORT = 11301
#FILE = "otsaw_format.json"
#FILE = "otsaw_renal_eastward.json"
FILE = "otsaw_renal_eastward.json"

print("UDP target IP: %s" % UDP_IP)
print("UDP target port: %s" % UDP_PORT)

sw_waypoints_eastward = [
    "start_of_corridor_eastward",  # Dummy waypoint to indicate start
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
    "MC.B1.ML.ToMC_33"
    "OutOfRenalArea_eastward"  # Dummy waypoint to indicate exit
]

# Define the waypoints for westward checking,
# first waypoint is the start of the corridor,
# and the last waypoint is the end of the corridor
sw_waypoints_westward = [
    "start_of_corridor_westward",  # Dummy waypoint to indicate start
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
    "MC.B1.OW1.WL51.FromMC_82"
    "OutOfRenalArea_westward"  # Dummy waypoint to indicate exit
]


dir_path = os.path.dirname(os.path.realpath(__file__))
json_file_path = os.path.join(dir_path, FILE)

# Load base JSON
with open(json_file_path, 'r') as file:
    base_data = json.load(file)

# Create socket once
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

try:
    packet_count = 0
    # Listen for incoming datagrams
    while True:
        # Deepcopy the base JSON so each message is independent
        data = deepcopy(base_data)

        # Modify timestamp
        now = time.time()
        data["timestamp"]["secs"] = int(now)
        data["timestamp"]["usecs"] = int((now - int(now)) * 1_000_000)

        currentNode = None
        NextNode = None
        # Example: Slightly move robots or update job IDs
        for robot in data["robots"]:
            
            robot_id = robot["id"]
            currentNode = robot.get("currentNode", {}).get("name", "Unknown")
            NextNode = robot.get("nextNode", {}).get("name", "Unknown")
            
            print(f"[{packet_count}] Sending updated data... [{robot_id}] Current Node: {currentNode}, Next Node: {NextNode}")

            if robot_id == 11:
                # Simulate eastward movement
                if robot.get("currentNode", {}).get("name") in sw_waypoints_eastward:
                    idx = sw_waypoints_eastward.index(robot["currentNode"]["name"])
                    if idx + 1 < len(sw_waypoints_eastward):
                        robot["currentNode"]["name"] = sw_waypoints_eastward[idx + 1]

        # Encode and send
        json_string = json.dumps(data)
        MESSAGE = json_string.encode("utf-8")

        sock.sendto(MESSAGE, (UDP_IP, UDP_PORT))

        packet_count += 1
        base_data = data  # Update base_data for next iteration
        time.sleep(2)

except KeyboardInterrupt:
    print("\nUDP server shutting down...")
    sys.exit(0)