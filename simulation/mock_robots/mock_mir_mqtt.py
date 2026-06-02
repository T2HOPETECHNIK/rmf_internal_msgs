#!/usr/bin/env python3
"""
Mock MiR robot via MQTT (optional; food fleet uses HTTP mock_mir_robot.py).

Publishes MiR-like status JSON on {prefix}/status at a fixed rate.
Accepts mission commands on {prefix}/cmd/mission and stop on {prefix}/cmd/stop.

Food bots ed_food_1/ed_food_2: use start_cgh_sim.sh --fleet ed-food.

Usage:
  python3 mock_mir_mqtt.py --config configs/robots/ed_food_1.yaml
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
import uuid

import paho.mqtt.client as mqtt
import yaml

from mock_mqtt_common import (
    load_yaml,
    merge_mqtt_config,
    make_client,
    topic_join,
    wait_connected,
)

# MiR map names used by cgh_mc_fleet_adapter_mir conversions
MAPS = [
    {"name": "CGH MC Basement 1", "guid": "map_mc_b1_guid"},
    {"name": "CGH MC Level 1", "guid": "map_mc_l1_guid"},
    {"name": "CGH MC Level 2", "guid": "map_mc_l2_guid"},
]
MAPS_BY_NAME = {m["name"]: m["guid"] for m in MAPS}
MAPS_BY_GUID = {m["guid"]: m["name"] for m in MAPS}

STATE_READY = 3
STATE_EXECUTING = 5
STATE_ERROR = 12


class MockMirMqtt:
    def __init__(self, cfg: dict):
        self.name = cfg["name"]
        self.label = cfg.get("label", self.name)
        self.role = cfg.get("role", "food")
        self.robot_type = cfg.get("robot_type", "mir")
        self.fleet = cfg.get("fleet", "mir_food")

        self.mqtt_cfg = cfg.get("mqtt", {})
        self.mqtt_host = self.mqtt_cfg.get("host", "localhost")
        self.mqtt_port = int(self.mqtt_cfg.get("port", 1883))
        self.publish_period = float(
            mqtt_cfg.get("publish_period_seconds", 1.0))
        prefix = mqtt_cfg.get(
            "topic_prefix", f"cgh/sim/{self.role}/{self.name}")
        self.prefix = prefix.rstrip("/")

        initial_map = cfg.get("initial_map", "CGH MC Basement 1")
        ip = cfg.get("initial_position", {})
        self.status = {
            "robot_name": self.name,
            "label": self.label,
            "role": self.role,
            "robot_type": self.robot_type,
            "fleet": self.fleet,
            "mode_id": 7,
            "mission_queue_id": 0,
            "errors": [],
            "distance_to_next_target": 0.0,
            "battery_percentage": float(cfg.get("initial_battery", 95.0)),
            "map_id": MAPS_BY_NAME.get(initial_map, initial_map),
            "mission_text": "Idle",
            "state_id": STATE_READY,
            "state_text": "Ready",
            "position": {
                "x": float(ip.get("x", 5.0)),
                "y": float(ip.get("y", 5.0)),
                "orientation": float(ip.get("orientation", 0.0)),
            },
        }
        self.move_speed = max(0.1, float(cfg.get("move_speed", 0.5)))
        self._connected = [False]
        self._cancel = threading.Event()
        self._mission_thread: threading.Thread | None = None

        self.log_prefix = f"[{self.role}/{self.name}:{self.robot_type}:mqtt]"

    def log(self, msg: str):
        print(f"{self.log_prefix} {msg}", flush=True)

    def t(self, suffix: str) -> str:
        return topic_join(self.prefix, suffix)

    def start(self):
        client_id = f"mock_mir_{self.name}_{os.getpid()}"
        self.client = make_client(client_id, self.mqtt_cfg)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect(self.mqtt_host, self.mqtt_port, 60)
        self.client.loop_start()

        if not wait_connected(self._connected):
            self.log("Failed to connect to MQTT broker")
            sys.exit(1)

        self.log(f"Ready label={self.label!r} fleet={self.fleet}")
        self.log(f"  broker={self.mqtt_host}:{self.mqtt_port}")
        self.log(f"  prefix={self.prefix}")
        self.log(f"  status -> {self.t('status')}")

        try:
            while True:
                self._publish_status()
                time.sleep(self.publish_period)
        except KeyboardInterrupt:
            self.log("Shutting down")
        finally:
            self._cancel.set()
            self.client.loop_stop()
            self.client.disconnect()

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self._connected[0] = True
            client.subscribe([
                (self.t("cmd/mission"), 0),
                (self.t("cmd/stop"), 0),
                (self.t("cmd/cancel"), 0),
            ])
            self.log("Connected to MQTT broker")
        else:
            self.log(f"MQTT connect failed rc={rc}")

    def _on_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
        except (json.JSONDecodeError, UnicodeDecodeError):
            return

        if msg.topic == self.t("cmd/mission"):
            self.log(f"mission: {payload.get('mission_id', payload)}")
            self._start_mission(payload)
        elif msg.topic in (self.t("cmd/stop"), self.t("cmd/cancel")):
            self.log("stop/cancel")
            self._cancel_mission()

    def _start_mission(self, body: dict):
        self._cancel_mission()
        self._cancel.clear()
        self._mission_thread = threading.Thread(
            target=self._run_mission, args=(body,), daemon=True)
        self._mission_thread.start()

    def _cancel_mission(self):
        self._cancel.set()
        if self._mission_thread and self._mission_thread.is_alive():
            self._mission_thread.join(timeout=3.0)
        self._mission_thread = None
        if self.status["state_id"] == STATE_EXECUTING:
            self.status["state_id"] = STATE_READY
            self.status["state_text"] = "Ready"
            self.status["mission_text"] = "Idle"

    def _run_mission(self, body: dict):
        target = self._parse_target(body)
        if target is None:
            self.log("mission has no move target, ignoring")
            return

        qid = body.get("queue_id", 1)
        self.status["mission_queue_id"] = qid
        self.status["state_id"] = STATE_EXECUTING
        self.status["state_text"] = "Executing"
        self.status["mission_text"] = body.get("mission_name", "rmf_move")

        if "map_guid" in target and target["map_guid"]:
            self.status["map_id"] = target["map_guid"]

        self._interp_move(
            target["x"], target["y"], target.get("orientation", 0.0))

        if not self._cancel.is_set():
            self.status["mission_queue_id"] = 0
            self.status["state_id"] = STATE_READY
            self.status["state_text"] = "Ready"
            self.status["mission_text"] = "Idle"
            self.log("mission done")

    def _parse_target(self, body: dict) -> dict | None:
        if "target" in body:
            t = body["target"]
            return {
                "x": float(t["x"]),
                "y": float(t["y"]),
                "orientation": float(t.get("orientation", 0.0)),
                "map_guid": t.get("map_guid"),
            }
        params = body.get("parameters", [])
        t = {}
        for p in params:
            pid = p.get("id", "")
            if pid == "X":
                t["x"] = float(p["value"])
            elif pid == "Y":
                t["y"] = float(p["value"])
            elif pid == "Orientation":
                t["orientation"] = float(p["value"])
        if "x" in t and "y" in t:
            return t
        return None

    def _interp_move(self, tx: float, ty: float, to_: float):
        sx = self.status["position"]["x"]
        sy = self.status["position"]["y"]
        dist = math.hypot(tx - sx, ty - sy)
        if dist < 0.001:
            self.status["position"]["orientation"] = to_
            return

        duration = dist / self.move_speed
        steps = max(2, int(duration * 10))
        for i in range(1, steps + 1):
            if self._cancel.is_set():
                return
            f = i / steps
            self.status["position"]["x"] = sx + (tx - sx) * f
            self.status["position"]["y"] = sy + (ty - sy) * f
            self.status["distance_to_next_target"] = dist * (1 - f)
            self.status["battery_percentage"] = max(
                0.0, self.status["battery_percentage"] - 0.01)
            time.sleep(duration / steps)
        self.status["position"]["orientation"] = to_
        self.status["distance_to_next_target"] = 0.0

    def _publish_status(self):
        self.client.publish(
            self.t("status"),
            json.dumps(self.status),
            qos=0,
        )


def main():
    parser = argparse.ArgumentParser(
        description="Mock MiR (MQTT) for CGH ED food fleet simulation")
    parser.add_argument("--config", type=str, required=True,
                        help="Robot YAML config")
    parser.add_argument("--broker-config", type=str,
                        default="configs/mqtt/broker.yaml")
    args = parser.parse_args()

    script_dir = os.path.dirname(os.path.abspath(__file__))
    sim_dir = os.path.dirname(script_dir)

    cfg_path = args.config
    if not os.path.isabs(cfg_path):
        cfg_path = os.path.join(sim_dir, cfg_path)

    broker_path = args.broker_config
    if not os.path.isabs(broker_path):
        broker_path = os.path.join(sim_dir, broker_path)

    cfg = load_yaml(cfg_path)
    broker_cfg = load_yaml(broker_path) if os.path.isfile(broker_path) else {}
    cfg["mqtt"] = merge_mqtt_config(cfg, broker_cfg)

    MockMirMqtt(cfg).start()


if __name__ == "__main__":
    main()
