#!/usr/bin/env python3
"""
Mock Pudu Flashbot via MQTT for CGH ED portering simulation.

Implements the topic layout used by fleet_adapter_flashbot_full_control / PuduRmfUtils,
under a per-robot topic prefix (default: cgh/sim/<role>/<name>/robot).

  Publishes:  {prefix}/robotStatus, navigationStatus, doorStatus
  Subscribes: {prefix}/rmf/goto, {prefix}/stop

Usage:
  python3 mock_flashbot_mqtt.py --config configs/robots/medi_1.yaml
  python3 mock_flashbot_mqtt.py --name medi_1 --role medication \\
      --topic-prefix cgh/sim/medication/medi_1/robot
"""

from __future__ import annotations

import argparse
import json
import heapq
import math
import os
import sys
import threading
import time

import paho.mqtt.client as mqtt
import yaml

from mock_mqtt_common import (
    load_yaml,
    merge_mqtt_config,
    make_client,
    topic_join,
    wait_connected,
)


class MockFlashbotMqtt:
    def __init__(self, cfg: dict, waypoints: dict):
        self.name = cfg["name"]
        self.label = cfg.get("label", self.name)
        self.role = cfg.get("role", "flashbot")
        self.robot_type = cfg.get("robot_type", "flashbot")
        self.fleet = cfg.get("fleet", f"flashbot_{self.role}")

        self.mqtt_cfg = cfg.get("mqtt", {})
        self.mqtt_host = self.mqtt_cfg.get("host", "localhost")
        self.mqtt_port = int(self.mqtt_cfg.get("port", 1883))
        self.publish_period = float(
            self.mqtt_cfg.get("publish_period_seconds", 1.0))
        prefix = self.mqtt_cfg.get(
            "topic_prefix",
            f"cgh/sim/{self.role}/{self.name}/robot",
        )
        self.prefix = prefix.rstrip("/")

        ip = cfg.get("initial_position", {})
        self.x = float(ip.get("x", 0.0))
        self.y = float(ip.get("y", 0.0))
        self.angle = float(ip.get("orientation", 0.0))
        self.battery = float(cfg.get("initial_battery", 95.0))
        self.move_speed = max(0.1, float(cfg.get("move_speed", 0.7)))

        self.waypoints = dict(waypoints)
        self.waypoints.update(cfg.get("waypoints", {}))
        self.rmf_level = cfg.get("rmf_level", "")

        self.navigation_status = "Idle"
        self.navigation_location = cfg.get("initial_location", "")
        self.charger_location = cfg.get("initial_location", "")
        self.door_open = False
        self._target: dict | None = None
        self._nav_thread: threading.Thread | None = None
        self._stop_nav = threading.Event()
        self._connected = [False]

        self.log_prefix = f"[{self.role}/{self.name}:{self.robot_type}:mqtt]"

        # Optional lane-follow graph model. If available, navigation follows
        # graph lanes (including unnamed intermediate vertices) instead of a
        # single straight line between named waypoints.
        self.graph_vertices_robot = []
        self.graph_adj = {}
        self.name_to_vertex = {}
        self.current_vertex = None
        self._load_graph_model(cfg)

    def log(self, msg: str):
        print(f"{self.log_prefix} {msg}", flush=True)

    def t(self, suffix: str) -> str:
        return topic_join(self.prefix, suffix)

    def start(self):
        client_id = f"mock_flashbot_{self.name}_{os.getpid()}"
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
        self._publish_door(closed=True)

        try:
            while True:
                self._at_charger_idle()
                self._publish_robot_status()
                self._publish_navigation()
                time.sleep(self.publish_period)
        except KeyboardInterrupt:
            self.log("Shutting down")
        finally:
            self._stop_nav.set()
            self.client.loop_stop()
            self.client.disconnect()

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self._connected[0] = True
            client.subscribe([
                (self.t("rmf/goto"), 0),
                (self.t("stop"), 0),
            ])
            self.log("Connected to MQTT broker")
        else:
            self.log(f"MQTT connect failed rc={rc}")

    def _on_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
        except (json.JSONDecodeError, UnicodeDecodeError):
            return

        if msg.topic == self.t("rmf/goto"):
            location = payload.get("location", "")
            self.log(f"goto -> {location!r}")
            self._start_navigation(location)
        elif msg.topic == self.t("stop"):
            self.log("stop command")
            self._stop_navigation()

    def _start_navigation(self, location: str):
        # Ignore duplicate command to the same active target to avoid
        # repeatedly restarting interpolation and causing visible jitter.
        if (
            self.navigation_status == "Navigating"
            and self._target is not None
            and self._target.get("location") == location
        ):
            return

        self._stop_navigation()
        wp = self.waypoints.get(location)
        path_points = self._build_lane_path_to(location)
        if path_points:
            self.navigation_status = "Navigating"
            self.navigation_location = location
            self._target = {
                "path": path_points,
                "location": location,
            }
            self._stop_nav.clear()
            self._nav_thread = threading.Thread(
                target=self._nav_loop, daemon=True)
            self._nav_thread.start()
            return

        # Fallback: direct motion to configured named waypoint.
        if wp is None:
            self.log(f"unknown waypoint {location!r}, holding position")
            self.navigation_status = "Arrive"
            self.navigation_location = location
            return

        self.navigation_status = "Navigating"
        self.navigation_location = location
        self._target = {
            "x": float(wp["x"]),
            "y": float(wp["y"]),
            "location": location,
        }
        self._stop_nav.clear()
        self._nav_thread = threading.Thread(
            target=self._nav_loop, daemon=True)
        self._nav_thread.start()

    def _stop_navigation(self):
        self._stop_nav.set()
        if self._nav_thread and self._nav_thread.is_alive():
            self._nav_thread.join(timeout=2.0)
        self._nav_thread = None
        self._target = None
        if self.navigation_status == "Navigating":
            self.navigation_status = "Idle"

    def _nav_loop(self):
        target = self._target
        if not target:
            return
        path = target.get("path")
        if path:
            for tx, ty in path:
                if self._stop_nav.is_set():
                    return
                self._move_segment(tx, ty)
            if not self._stop_nav.is_set():
                self._finish_nav(target["location"])
            return

        tx, ty = target["x"], target["y"]
        self._move_segment(tx, ty)
        if not self._stop_nav.is_set():
            self._finish_nav(target["location"])

    def _at_charger_idle(self):
        """RMF flashbot adapter reports charging only when IDLE at the charger."""
        if (
            self.charger_location
            and self.navigation_location == self.charger_location
            and self.navigation_status in ("Idle", "Arrive", "Success")
            and self._target is None
            and not (self._nav_thread and self._nav_thread.is_alive())
        ):
            self.navigation_status = "Idle"
            self.battery = min(100.0, self.battery + 0.05)

    def _finish_nav(self, location: str):
        self.navigation_location = location
        # Arrive/Success are required for fleet adapter navigation_completed().
        # Charging is detected via RobotState.IDLE + on_waypoint, not navStatus.
        self.navigation_status = "Arrive"
        self._target = None
        if location in self.name_to_vertex:
            self.current_vertex = self.name_to_vertex[location]
        self._publish_door(closed=False)
        time.sleep(0.5)
        self._publish_door(closed=True)
        self.log(f"arrived at {location!r}")

    def _move_segment(self, tx: float, ty: float):
        sx, sy = self.x, self.y
        dist = math.hypot(tx - sx, ty - sy)
        if dist < 0.05:
            self.x, self.y = tx, ty
            self._publish_robot_status()
            return

        duration = dist / self.move_speed
        steps = max(2, int(duration * 10))
        for i in range(1, steps + 1):
            if self._stop_nav.is_set():
                return
            f = i / steps
            self.x = sx + (tx - sx) * f
            self.y = sy + (ty - sy) * f
            self.battery = max(0.0, self.battery - 0.01)
            self._publish_robot_status()
            time.sleep(duration / steps)

    def _load_graph_model(self, cfg: dict):
        try:
            sim_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
            workspace = os.path.abspath(os.path.join(sim_dir, "..", "..", ".."))

            # Resolve nav graph + fleet config per-machine. Graph number is
            # role-based (medication -> 6, portering -> 7). A cfg-provided path
            # is only honored if it actually exists on this machine; otherwise
            # fall back to the workspace-relative computed path so the robot
            # configs stay portable between the dev and sim PCs.
            graph_by_role = {"medication": "6", "portering": "7"}
            graph_num = graph_by_role.get(self.role, "6")
            computed_nav = os.path.join(
                workspace, "install", "cgh_maps", "share", "cgh_maps",
                "maps", "cgh_deploy", "nav_graphs", f"{graph_num}.yaml",
            )
            computed_fleet = os.path.join(
                sim_dir, "configs", "fleet",
                f"flashbot_{self.role}_sim_config.yaml",
            )

            cfg_nav = cfg.get("nav_graph_path")
            nav_graph = cfg_nav if (cfg_nav and os.path.isfile(cfg_nav)) else computed_nav
            cfg_fleet = cfg.get("fleet_config_path")
            fleet_cfg = (
                cfg_fleet if (cfg_fleet and os.path.isfile(cfg_fleet)) else computed_fleet
            )

            if not self.rmf_level:
                self.log(
                    "graph model disabled: rmf_level not set; "
                    "using straight-line motion (robot may clip walls)"
                )
                return
            if not os.path.isfile(nav_graph):
                self.log(
                    f"graph model disabled: nav graph not found ({nav_graph}); "
                    "using straight-line motion (robot may clip walls)"
                )
                return
            if not os.path.isfile(fleet_cfg):
                self.log(
                    f"graph model disabled: fleet config not found ({fleet_cfg}); "
                    "using straight-line motion (robot may clip walls)"
                )
                return

            nav = load_yaml(nav_graph)
            fleet = load_yaml(fleet_cfg)
            level = nav.get("levels", {}).get(self.rmf_level)
            if not level:
                return
            ref = fleet.get("reference_coordinates", {}).get(self.rmf_level)
            if not ref:
                return

            rmf_pts = ref.get("rmf", [])
            robot_pts = ref.get("robot", [])
            if len(rmf_pts) < 3 or len(robot_pts) != len(rmf_pts):
                return

            # Solve affine transform rmf(x,y) -> robot(x,y):
            # [x y 1] * A = [rx ry]
            m = []
            rx = []
            ry = []
            for (x, y), (u, v) in zip(rmf_pts, robot_pts):
                m.append([float(x), float(y), 1.0])
                rx.append(float(u))
                ry.append(float(v))

            import numpy as np  # local import to keep startup resilient

            a_x, *_ = np.linalg.lstsq(np.array(m), np.array(rx), rcond=None)
            a_y, *_ = np.linalg.lstsq(np.array(m), np.array(ry), rcond=None)

            def rmf_to_robot(px: float, py: float):
                return (
                    float(a_x[0] * px + a_x[1] * py + a_x[2]),
                    float(a_y[0] * px + a_y[1] * py + a_y[2]),
                )

            verts = level.get("vertices", [])
            self.graph_vertices_robot = []
            self.graph_adj = {}
            self.name_to_vertex = {}
            for i, v in enumerate(verts):
                if len(v) < 2:
                    continue
                x_r, y_r = rmf_to_robot(float(v[0]), float(v[1]))
                props = v[2] if len(v) > 2 and isinstance(v[2], dict) else {}
                name = props.get("name")
                self.graph_vertices_robot.append((x_r, y_r, name))
                self.graph_adj[i] = []
                if name:
                    self.name_to_vertex[name] = i

            for lane in level.get("lanes", []):
                if len(lane) < 2:
                    continue
                u = int(lane[0])
                v = int(lane[1])
                if u not in self.graph_adj or v not in self.graph_adj:
                    continue
                props = lane[2] if len(lane) > 2 and isinstance(lane[2], dict) else {}
                bidir = props.get("is_bidirectional", True)
                ux, uy, _ = self.graph_vertices_robot[u]
                vx, vy, _ = self.graph_vertices_robot[v]
                w = math.hypot(vx - ux, vy - uy)
                self.graph_adj[u].append((v, w))
                if bidir:
                    self.graph_adj[v].append((u, w))

            if self.navigation_location in self.name_to_vertex:
                self.current_vertex = self.name_to_vertex[self.navigation_location]

            self.log(
                f"graph model loaded: level={self.rmf_level}, "
                f"vertices={len(self.graph_vertices_robot)}, "
                f"named={len(self.name_to_vertex)}"
            )
        except Exception as e:
            self.log(f"graph model disabled: {e}")
            self.graph_vertices_robot = []
            self.graph_adj = {}
            self.name_to_vertex = {}
            self.current_vertex = None

    def _nearest_vertex(self):
        if not self.graph_vertices_robot:
            return None
        best = None
        best_d = float("inf")
        for i, (vx, vy, _name) in enumerate(self.graph_vertices_robot):
            d = math.hypot(self.x - vx, self.y - vy)
            if d < best_d:
                best_d = d
                best = i
        return best

    def _shortest_path(self, src: int, dst: int):
        if src == dst:
            return [src]
        dist = {src: 0.0}
        prev = {}
        pq = [(0.0, src)]
        seen = set()
        while pq:
            d, u = heapq.heappop(pq)
            if u in seen:
                continue
            seen.add(u)
            if u == dst:
                break
            for v, w in self.graph_adj.get(u, []):
                nd = d + w
                if nd < dist.get(v, float("inf")):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if dst not in dist:
            return []
        path = [dst]
        cur = dst
        while cur != src:
            cur = prev[cur]
            path.append(cur)
        path.reverse()
        return path

    def _build_lane_path_to(self, location: str):
        if not self.graph_vertices_robot or location not in self.name_to_vertex:
            return []
        dst = self.name_to_vertex[location]
        src = self.current_vertex
        if src is None:
            if self.navigation_location in self.name_to_vertex:
                src = self.name_to_vertex[self.navigation_location]
            else:
                src = self._nearest_vertex()
        if src is None:
            return []
        indices = self._shortest_path(src, dst)
        if len(indices) <= 1:
            return []
        points = []
        for i in indices[1:]:
            vx, vy, _name = self.graph_vertices_robot[i]
            points.append((vx, vy))
        return points

    def _publish_robot_status(self):
        payload = {
            "pose": {"x": self.x, "y": self.y, "angle": self.angle},
            "battery": int(self.battery),
        }
        self.client.publish(
            self.t("robotStatus"), json.dumps(payload), qos=0)

    def _publish_navigation(self):
        payload = {
            "location": self.navigation_location or "",
            "navStatus": self.navigation_status,
        }
        self.client.publish(
            self.t("navigationStatus"), json.dumps(payload), qos=0)

    def _publish_door(self, closed: bool):
        self.door_open = not closed
        payload = {
            "Timestamp": time.time(),
            "doorClosed": closed,
            "doorOpen": self.door_open,
        }
        self.client.publish(
            self.t("doorStatus"), json.dumps(payload), qos=0)


def main():
    parser = argparse.ArgumentParser(
        description="Mock Flashbot (Pudu MQTT) for CGH ED simulation")
    parser.add_argument("--config", type=str, help="Robot YAML config")
    parser.add_argument("--name", type=str)
    parser.add_argument("--role", type=str,
                        choices=["medication", "portering"])
    parser.add_argument("--topic-prefix", type=str)
    parser.add_argument("--broker-config", type=str,
                        default="configs/mqtt/broker.yaml")
    parser.add_argument("--waypoints", type=str,
                        default="configs/robots/waypoints.yaml")
    args = parser.parse_args()

    script_dir = os.path.dirname(os.path.abspath(__file__))
    sim_dir = os.path.dirname(script_dir)

    broker_path = args.broker_config
    if not os.path.isabs(broker_path):
        broker_path = os.path.join(sim_dir, broker_path)
    waypoints_path = args.waypoints
    if not os.path.isabs(waypoints_path):
        waypoints_path = os.path.join(sim_dir, waypoints_path)

    broker_cfg = load_yaml(broker_path) if os.path.isfile(broker_path) else {}
    wp_file = load_yaml(waypoints_path) if os.path.isfile(waypoints_path) else {}
    waypoints = wp_file.get("waypoints", {})

    if args.config:
        cfg_path = args.config
        if not os.path.isabs(cfg_path):
            cfg_path = os.path.join(sim_dir, cfg_path)
        cfg = load_yaml(cfg_path)
    else:
        if not args.name or not args.role:
            parser.error("Provide --config or both --name and --role")
        cfg = {
            "name": args.name,
            "role": args.role,
            "robot_type": "flashbot",
            "label": f"CGH {args.role.title()} {args.name}",
            "fleet": f"flashbot_{args.role}",
            "mqtt": {"topic_prefix": args.topic_prefix},
        }

    cfg["mqtt"] = merge_mqtt_config(cfg, broker_cfg)
    if args.topic_prefix:
        cfg["mqtt"]["topic_prefix"] = args.topic_prefix

    mock = MockFlashbotMqtt(cfg, waypoints)
    mock.start()


if __name__ == "__main__":
    main()
