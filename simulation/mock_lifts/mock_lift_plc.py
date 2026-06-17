#!/usr/bin/env python3
"""
Mock Lift PLC for CGH RMF Simulation.

Simulates the ORIO lift PLC via MQTT. Subscribes to the fleet_manager_topic
and publishes acks + periodic lift_status updates on sm_response_topic.

Usage:
  python3 mock_lift_plc.py --config configs/lifts/mc_lift_lf002.yaml
"""

import argparse
import json
import sys
import time

import paho.mqtt.client as mqtt
import yaml

MODE_NORMAL = 0
MODE_OUT_OF_SERVICE = 1
MODE_FIRE = 2
MODE_EMERGENCY = 3
MODE_AGV = 4
MODE_OFFLINE = 5

DIR_UP = 0
DIR_DOWN = 1
DIR_STOPPED = 2


class MockLiftPLC:
    def __init__(self, config: dict):
        lift_cfg = config["lift"]
        mqtt_cfg = config.get("mqtt", {})

        self.lift_name = lift_cfg["name"]
        self.floors = lift_cfg["floors"]
        self.current_floor = lift_cfg.get("initial_floor", self.floors[0])
        self.travel_time = lift_cfg.get("travel_time_seconds", 10)

        self.mqtt_host = mqtt_cfg.get("host", "localhost")
        self.mqtt_port = mqtt_cfg.get("port", 1883)
        self.mqtt_user = mqtt_cfg.get("username", "orio")
        self.mqtt_pass = mqtt_cfg.get("password", "oriopw")

        topics = mqtt_cfg.get("topics", {})
        self.fleet_manager_topic = topics.get(
            "fleet_manager", f"orio/{self.lift_name}/fleet_manager_topic")
        self.response_topic = topics.get(
            "sm_response", f"orio/{self.lift_name}/sm_response_topic")

        self.current_mode = MODE_NORMAL
        self.destination = None
        self.door_open = False
        self.direction = DIR_STOPPED
        self.requested_time = None
        self.controlling_robot = None
        self.connected = False

        self.prefix = f"[PLC:{self.lift_name}]"

    def floor_index(self, floor_name):
        try:
            return self.floors.index(floor_name)
        except ValueError:
            return None

    def start(self):
        self.client = mqtt.Client(client_id=f"mock_plc_{self.lift_name}")
        self.client.username_pw_set(self.mqtt_user, self.mqtt_pass)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect(self.mqtt_host, self.mqtt_port)
        self.client.subscribe(self.fleet_manager_topic)
        self.client.loop_start()

        deadline = time.time() + 5.0
        while time.time() < deadline and not self.connected:
            time.sleep(0.5)
        if not self.connected:
            print(f"{self.prefix} Failed to connect to MQTT broker")
            sys.exit(1)

        print(f"{self.prefix} Mock PLC ready")
        print(f"  Floors: {self.floors}")
        print(f"  Current: {self.current_floor}")
        print(f"  Travel time: {self.travel_time}s")
        print(f"  Subscribe: {self.fleet_manager_topic}")
        print(f"  Publish:   {self.response_topic}")

        try:
            while self.connected:
                self._update()
                self._publish_state()
                time.sleep(1)
        except KeyboardInterrupt:
            print(f"\n{self.prefix} Shutting down")
        finally:
            self.client.loop_stop()
            self.client.disconnect()

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0 or rc == mqtt.MQTT_ERR_SUCCESS:
            self.connected = True
            print(f"{self.prefix} Connected to MQTT broker")
        else:
            print(f"{self.prefix} MQTT connect failed: rc={rc}")

    def _on_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        if "request" not in payload or "robot" not in payload:
            return

        robot = payload["robot"]
        request = payload["request"]

        if request == "control":
            acquiring = payload.get("data", True)
            self.client.publish(self.response_topic, json.dumps({
                "response": "control", "robot": robot,
                "success": True, "msg": None,
            }))
            if acquiring:
                self.current_mode = MODE_AGV
                self.controlling_robot = robot
                print(f"{self.prefix} Control ACQUIRED by {robot} -> AGV mode")
            else:
                self.current_mode = MODE_NORMAL
                self.controlling_robot = None
                self.destination = None
                self.door_open = False
                self.direction = DIR_STOPPED
                print(f"{self.prefix} Control RELEASED by {robot} -> HUMAN/NORMAL mode")

        elif "destination" in payload:
            self.client.publish(self.response_topic, json.dumps({
                "response": request, "robot": robot,
                "success": True, "msg": None,
            }))
            dest_idx = payload["destination"]
            if isinstance(dest_idx, int) and 0 <= dest_idx < len(self.floors):
                dest_floor = self.floors[dest_idx]
            else:
                dest_floor = str(dest_idx)
            self.destination = dest_floor
            self.requested_time = time.time()

            cur_idx = self.floor_index(self.current_floor)
            dst_idx = self.floor_index(dest_floor)
            if cur_idx is not None and dst_idx is not None:
                if dst_idx > cur_idx: self.direction = DIR_UP
                elif dst_idx < cur_idx: self.direction = DIR_DOWN
                else: self.direction = DIR_STOPPED

            if self.current_floor != dest_floor:
                self.door_open = False
            print(f"{self.prefix} Destination: {self.current_floor} -> {dest_floor}")

    def _update(self):
        if (self.destination is not None
                and self.destination != self.current_floor
                and self.requested_time is not None):
            if time.time() - self.requested_time >= self.travel_time:
                print(f"{self.prefix} Arrived at {self.destination}")
                self.current_floor = self.destination
                self.direction = DIR_STOPPED
                if self.current_mode == MODE_AGV:
                    self.door_open = True

    def _publish_state(self):
        if self.current_mode == MODE_AGV:
            at_dest = (self.destination is None
                       or self.current_floor == self.destination)
            door_val = 1 if at_dest else 0
        else:
            door_val = 0

        dest_idx = self.floor_index(self.destination) if self.destination else None
        self.client.publish(self.response_topic, json.dumps({
            "update": "lift_status",
            "data": {
                "lift_name": self.lift_name,
                "front_door": door_val,
                "rear_door": door_val,
                "current_mode": self.current_mode,
                "current_floor": self.floor_index(self.current_floor),
                "direction": self.direction,
                "destination_floor": dest_idx,
                "available_floors": self.floors,
            },
        }))


def main():
    parser = argparse.ArgumentParser(description="Mock Lift PLC (CGH)")
    parser.add_argument("--config", type=str, required=True)
    args = parser.parse_args()
    with open(args.config) as f:
        config = yaml.safe_load(f)
    MockLiftPLC(config).start()


if __name__ == "__main__":
    main()
