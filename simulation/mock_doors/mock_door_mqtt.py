#!/usr/bin/env python3
"""
MQTT door PLC mock for CGH simulation (used when door_adapter mock: False).

Subscribes to cgh/<door>/door_request_topic and publishes state on
cgh/<door>/door_response_topic (same contract as DoorClientAPI).

Usage:
  python3 mock_doors/mock_door_mqtt.py --config configs/doors/mc_doors.yaml
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from pathlib import Path

import paho.mqtt.client as mqtt
import yaml

DEFAULT_CLOSE_DELAY = 1.0


def _topics(door_name: str) -> tuple[str, str]:
    if door_name == "null":
        return "cgh/null/door_request_topic", "cgh/null/door_response_topic"
    return (
        f"cgh/{door_name}/door_request_topic",
        f"cgh/{door_name}/door_response_topic",
    )


class MockDoorsMqtt:
    def __init__(self, config: dict):
        mqtt_cfg = config.get("mqtt", {})
        self.host = mqtt_cfg.get("host", "localhost")
        self.port = int(mqtt_cfg.get("port", 1883))
        self.user = mqtt_cfg.get("username", "orio")
        self.password = mqtt_cfg.get("password", "oriopw")
        self.period = float(config.get("publish_period_seconds", 1.0))
        self.close_delay = float(config.get("close_delay_seconds", DEFAULT_CLOSE_DELAY))
        client_id = config.get("mqtt_client_id") or f"mock_doors_cgh_{os.getpid()}"

        self.doors: dict[str, dict] = {}
        for entry in config.get("doors", []):
            name = entry.get("name") if isinstance(entry, dict) else entry
            if not name:
                continue
            req, resp = _topics(str(name))
            close_delay = self.close_delay
            if isinstance(entry, dict):
                close_delay = float(entry.get("close_delay_seconds", close_delay))
            self.doors[str(name)] = {
                "request_topic": req,
                "response_topic": resp,
                "open": False,
                "close_delay": close_delay,
            }

        self.client = mqtt.Client(client_id)
        if self.user:
            self.client.username_pw_set(self.user, self.password)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message

    def _on_connect(self, _client, _userdata, _flags, rc):
        if rc != 0:
            print(f"[doors] MQTT connect failed rc={rc}", flush=True)
            return
        print("[doors] Connected to MQTT broker", flush=True)
        for door in self.doors.values():
            self.client.subscribe(door["request_topic"])

    def _publish_read(self, door_name: str):
        door = self.doors.get(door_name)
        if not door:
            return
        payload = {
            "id": door_name,
            "response": "read",
            "data": door["open"],
        }
        self.client.publish(door["response_topic"], json.dumps(payload))

    def _on_message(self, _client, _userdata, msg):
        door_name = None
        for name, door in self.doors.items():
            if msg.topic == door["request_topic"]:
                door_name = name
                break
        if door_name is None:
            return
        try:
            payload = json.loads(msg.payload.decode())
        except json.JSONDecodeError:
            return
        req = payload.get("request")
        door = self.doors[door_name]
        if req == "open":
            door["open"] = True
            print(f"[doors] {door_name} -> OPEN", flush=True)
            self._publish_read(door_name)
            delay = float(door.get("close_delay", self.close_delay))

            def _auto_close():
                time.sleep(delay)
                if door.get("open"):
                    door["open"] = False
                    print(f"[doors] {door_name} -> CLOSED", flush=True)
                    self._publish_read(door_name)

            threading.Thread(target=_auto_close, daemon=True).start()
        elif req == "close":
            door["open"] = False
            print(f"[doors] {door_name} -> CLOSED", flush=True)
            self._publish_read(door_name)
        elif req == "read":
            self._publish_read(door_name)

    def run(self):
        self.client.connect(self.host, self.port, keepalive=60)
        self.client.loop_start()
        print(
            f"[doors] Mock ready with {len(self.doors)} doors period={self.period}s",
            flush=True,
        )
        try:
            while True:
                for name in self.doors:
                    self._publish_read(name)
                time.sleep(self.period)
        except KeyboardInterrupt:
            pass
        finally:
            self.client.loop_stop()


def main() -> int:
    parser = argparse.ArgumentParser(description="CGH MQTT door mock")
    parser.add_argument("--config", required=True, help="doors yaml (e.g. mc_doors.yaml)")
    args = parser.parse_args()
    cfg_path = Path(args.config)
    with cfg_path.open() as fh:
        config = yaml.safe_load(fh) or {}
    MockDoorsMqtt(config).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
