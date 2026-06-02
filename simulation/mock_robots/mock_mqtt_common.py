"""Shared MQTT helpers for CGH simulation robot mocks."""

from __future__ import annotations

import os
import time
from typing import Any

import paho.mqtt.client as mqtt
import yaml


def load_yaml(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f) or {}


def merge_mqtt_config(robot_cfg: dict, broker_cfg: dict | None = None) -> dict:
    """Robot mqtt block overrides shared broker.yaml."""
    out = dict(broker_cfg or {})
    out.update(robot_cfg.get("mqtt", {}))
    return out


def make_client(client_id: str, mqtt_cfg: dict) -> mqtt.Client:
    client = mqtt.Client(client_id=client_id)
    user = mqtt_cfg.get("username") or mqtt_cfg.get("user")
    password = mqtt_cfg.get("password") or mqtt_cfg.get("passwd")
    if user:
        client.username_pw_set(user, password or "")
    return client


def wait_connected(connected_flag: list[bool], timeout: float = 5.0) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if connected_flag[0]:
            return True
        time.sleep(0.1)
    return False


def topic_join(prefix: str, suffix: str) -> str:
    prefix = prefix.rstrip("/")
    suffix = suffix.lstrip("/")
    return f"{prefix}/{suffix}"
