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
FILE = "otsaw_renal_westward.json"

print("UDP target IP: %s" % UDP_IP)
print("UDP target port: %s" % UDP_PORT)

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
            # Increment jobId if active
            if robot["jobId"] > 0:
                robot["jobId"] += random.randint(1, 10)

            # Jitter position slightly
            pose = robot.get("currentNode", {})
            if pose and pose.get("name"):
                match = re.match(r"^(.*_)(\d+)$", pose["name"])
                if match:
                    base = match.group(1)  # e.g., "MC.B1.OW1.WL51.ToMC_"
                    number = int(match.group(2)) + 1  # e.g., 14 → 15
                    pose["name"] = f"{base}{number}"
                currentNode = pose["name"]
                pose["x"] += random.randint(-50, 50)
                pose["y"] += random.randint(-50, 50)
                
            pose2 = robot.get("nextNode", {})
            if pose2 and pose.get("name"):
                match = re.match(r"^(.*_)(\d+)$", pose["name"])
                if match:
                    base = match.group(1)  # e.g., "MC.B1.OW1.WL51.ToMC_"
                    number = int(match.group(2)) + 1  # e.g., 14 → 15
                    pose2["name"] = f"{base}{number}"
                NextNode = pose2["name"]
                pose2["x"] += random.randint(-50, 50)
                pose2["y"] += random.randint(-50, 50)

        # Encode and send
        json_string = json.dumps(data)
        MESSAGE = json_string.encode("utf-8")

        print(f"[{packet_count}] Sending updated data... Current Node: {currentNode}, Next Node: {NextNode}")
        sock.sendto(MESSAGE, (UDP_IP, UDP_PORT))

        packet_count += 1
        base_data = data  # Update base_data for next iteration
        time.sleep(2)

except KeyboardInterrupt:
    print("\nUDP server shutting down...")
    sys.exit(0)