from datetime import datetime
import json
from queue import PriorityQueue
import math
from dotenv import load_dotenv
import os
import time
import paho.mqtt.client as mqtt
import functools

class PuduRmfUtils:
    def __init__(self, env_path, topic_prefix=None):
        load_dotenv(dotenv_path=env_path)

        self.x = 0
        self.y = 0
        self.z = 0
        self.angle = 0
        self.navigation_status = None
        self.navigation_location = None
        self.prev_navigation_location = None
        self.door_status = False # True: Door open, False: Door closed
        self.job_location = []
        self.battery_status = 0

        self.broker_ip = os.environ.get("MQTT_BROKER_IP")
        self.broker_port = int(os.environ.get("MQTT_BROKER_PORT"))
        self.mqtt_uname = os.environ.get("MQTT_UNAME")
        self.mqtt_passwd = os.environ.get("MQTT_PASSWD")
        self.is_connected = False
        self.topic_prefix = (topic_prefix or "/flashbot/robot").rstrip("/")
        # Note: below is how the job is sent up to RMF
        self.prefix_cmd = "ros2 run rmf_demos_tasks dispatch_go_to_place -R flashbot -p "
        # insert initialisation of mqtt
        # Define event callbacks
        def on_connect(client, userdata, flags, rc):
            print("Connected with result code " + str(rc))
            if rc == 0:
                self.is_connected = True
                client.subscribe([
                    (self.t("robotStatus"), 0),
                    (self.t("navigationStatus"), 0),
                    (self.t("addJob"), 0),
                    (self.t("doorStatus"), 0),
                ])
            else:
                print("Failed to connect, return code %d\n", rc)

        def on_disconnect(client, userdata, rc):
            print("Disconnected with result code " + str(rc))

        def handleRobotStatus(client, userdata, msg):
            payload = json.loads(msg.payload.decode())
            self.x = payload["pose"]["x"]
            self.y = payload["pose"]["y"]
            self.angle = payload["pose"]["angle"]
            self.battery_status = int(payload["battery"])
            print(f"Handle robot status {payload}")

        def handleNavigationStatus(client, userdata, msg):
            payload = json.loads(msg.payload.decode())
            self.navigation_location = payload["location"]
            self.navigation_status = payload["navStatus"]
            print(f"Handle navigation status {payload}")

        def handleDoorStatus(client, userdata, msg):
            payload = json.loads(msg.payload.decode())
            print(f"Received door status: {payload}")
            payload.pop("Timestamp")
            self.door_status = map(lambda x, y: payload[x] or payload[y], payload.keys())
            print(f"Checking against states {self.navigation_status} {self.navigation_location} {self.job_location} {self.door_status}")
            if not self.door_status and \
                self.robotArrived() and \
                self.job_location and self.navigation_location == self.job_location[0]:
                print(f"Removing job from recorded job locations {self.job_location[0]}")
                self.job_location.pop(0)

        def handleRobotUiJOb(client, userdata, msg):
            payload = json.loads(msg.payload.decode())
            if len(payload["jobs"]) >= 1:
                print(f"Found job(s) {len(payload['jobs'])}")
                for job in payload["jobs"]:
                    print(f"--- Job triggered from Robot UI, DELIVER TO: {job['location']} ---")
                    if job["job_type"] == "delivery":
                        print("Delivery job for flashbot")
                        self.job_location += [job['location']]
                    if self.robotArrived():
                        print("Robot completed previous navigation and is currently not moving, we send a job to rmf")
                        os.system(self.prefix_cmd + job["location"])
                    else:
                        print("Robot is already moving, please check the RMF mode is enabled!")
            else:
                print("No jobs are found, skipping...")

        # Create an MQTT client instance
        self.client = mqtt.Client()

        # Assign event callbacks
        self.client.on_connect = on_connect
        self.client.on_disconnect = on_disconnect

        # Connect to the broker
        if self.mqtt_passwd and self.mqtt_uname:
            self.client.username_pw_set(self.mqtt_uname, self.mqtt_passwd)
        self.client.message_callback_add(self.t("robotStatus"), handleRobotStatus)
        self.client.message_callback_add(self.t("navigationStatus"), handleNavigationStatus)
        self.client.message_callback_add(self.t("addJob"), handleRobotUiJOb)
        self.client.message_callback_add(self.t("doorStatus"), handleDoorStatus)
        self.client.connect(self.broker_ip, self.broker_port, 60)
        self.client.loop_start()

    def t(self, suffix: str) -> str:
        return f"{self.topic_prefix}/{suffix}"

    def goToLocation(self, location):
        print(f"Go to location {location}")
        self.client.publish(self.t("rmf/goto"), json.dumps({
            "location": location,
        }))

    def robotArrived(self):
        # Mock robots publish Idle at chargers; treat as arrived so the adapter
        # does not spin in MOVING (dashboard stuck on "working").
        return self.navigation_status in ("Arrive", "Success", "Idle")

    def stopGoTo(self):
        if self.job_location and self.navigation_location == self.job_location[0]:
            print("Robot is currently waiting for user to retrieve item, do not call robot to stop...")
            return
        self.client.publish(self.t("stop"), json.dumps({
            "location": "location"
        }))

    def checkConnection(self):
        try:
            retry_counter = 0
            while not self.is_connected and retry_counter < 5:
                time.sleep(1)
                retry_counter += 1
            return self.is_connected
        except:
            print("There is a problem checking information from the robot API server")
            return False

    def getEstimateTime(self, location_pose):
        try:
            def sq_l2_norm(pt1, pt2):
                return math.sqrt((pt1[0] - pt2[0])**2 + (pt1[1] - pt2[1])**2)

            print(f"Getting estimated time {sq_l2_norm([location_pose[0], location_pose[1]], [self.x, self.y]) / 0.7}" )

            return (sq_l2_norm([location_pose[0], location_pose[1]], [self.x, self.y]) / 0.7 ) if location_pose is not None else 10
        except Exception as e:
            print("There is an error with getting estimated time")
            print(e)
            return 10

    def change_map_in_elevator(self, new_map):
        return NotImplementedError

if __name__ == "__main__":
    puduRMFUtil = PuduRmfUtils(
            device_id="1682219496983",
            robot_mac="102c6b906996",
            robot_app_id=1
    )

    print(puduRMFUtil.getEstimateTime("Clinic S3"))
