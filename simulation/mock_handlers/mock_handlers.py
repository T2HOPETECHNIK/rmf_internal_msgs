#!/usr/bin/env python3
"""
mock_handlers.py
================
Stand-in ROS 2 node that auto-acknowledges every DispenserRequest and
IngestorRequest emitted by RMF, so plain `delivery` tasks (which require a
pickup_dispenser and dropoff_ingestor at the relevant waypoints) can complete
on a robot that has no real cargo handler.

Behaviour
---------
- Subscribes to /dispenser_requests and replies on /dispenser_results.
- Subscribes to /ingestor_requests  and replies on /ingestor_results.
- Replies twice per request (ACKNOWLEDGED, then SUCCESS) after a small,
  configurable delay, so the dispatcher sees the standard state machine.
- Optionally publishes /dispenser_states + /ingestor_states heartbeats.

Usage
-----
    export ROS_DOMAIN_ID=77
    source /opt/ros/humble/setup.bash
    python3 ~/cgh_ws/mock_handlers.py

Or via start_stack.sh (auto-launched once added).

Tunables (env vars)
-------------------
    MOCK_HANDLER_DELAY_S   delay before SUCCESS is published (default 1.0)
    MOCK_HANDLER_GUIDS     comma-separated list of guids to advertise as
                           "available". Defaults to advertising every guid we
                           ever see, which works for any nav-graph waypoint.
"""

from __future__ import annotations

import os
import threading
import time
from typing import Set

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from rmf_dispenser_msgs.msg import (
    DispenserRequest,
    DispenserResult,
    DispenserState,
)
from rmf_ingestor_msgs.msg import (
    IngestorRequest,
    IngestorResult,
    IngestorState,
)


DELAY_S = float(os.environ.get("MOCK_HANDLER_DELAY_S", "1.0"))
EXTRA_GUIDS = [g.strip() for g in os.environ.get("MOCK_HANDLER_GUIDS", "").split(",") if g.strip()]


def _transient_local_qos() -> QoSProfile:
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class MockHandlerNode(Node):
    def __init__(self) -> None:
        super().__init__("mock_dispenser_ingestor")

        self._seen_dispensers: Set[str] = set(EXTRA_GUIDS)
        self._seen_ingestors: Set[str] = set(EXTRA_GUIDS)
        self._handled_requests: Set[str] = set()
        self._lock = threading.Lock()

        latched = _transient_local_qos()

        self._dispenser_pub = self.create_publisher(DispenserResult, "/dispenser_results", 10)
        self._ingestor_pub = self.create_publisher(IngestorResult, "/ingestor_results", 10)
        self._dispenser_state_pub = self.create_publisher(DispenserState, "/dispenser_states", latched)
        self._ingestor_state_pub = self.create_publisher(IngestorState, "/ingestor_states", latched)

        self.create_subscription(DispenserRequest, "/dispenser_requests", self._on_dispenser_request, 10)
        self.create_subscription(IngestorRequest, "/ingestor_requests", self._on_ingestor_request, 10)

        # Periodic heartbeat so the dispatcher considers handlers "alive".
        self.create_timer(1.0, self._publish_states)

        self.get_logger().info(
            f"MockHandler ready — delay={DELAY_S:.1f}s, prewired guids={sorted(self._seen_dispensers)}"
        )

    # ---- helpers ----------------------------------------------------------
    def _now_msg(self):
        return self.get_clock().now().to_msg()

    def _publish_states(self) -> None:
        with self._lock:
            dispensers = list(self._seen_dispensers)
            ingestors = list(self._seen_ingestors)

        for guid in dispensers:
            msg = DispenserState()
            msg.time = self._now_msg()
            msg.guid = guid
            msg.mode = DispenserState.IDLE
            msg.request_guid_queue = []
            msg.seconds_remaining = 0.0
            self._dispenser_state_pub.publish(msg)

        for guid in ingestors:
            msg = IngestorState()
            msg.time = self._now_msg()
            msg.guid = guid
            msg.mode = IngestorState.IDLE
            msg.request_guid_queue = []
            msg.seconds_remaining = 0.0
            self._ingestor_state_pub.publish(msg)

    # ---- dispenser --------------------------------------------------------
    def _on_dispenser_request(self, msg: DispenserRequest) -> None:
        key = f"D::{msg.target_guid}::{msg.request_guid}"
        with self._lock:
            self._seen_dispensers.add(msg.target_guid)
            if key in self._handled_requests:
                return
            self._handled_requests.add(key)

        self.get_logger().info(
            f"DispenserRequest target={msg.target_guid} request={msg.request_guid} → ACK + SUCCESS"
        )
        self._send_dispenser_result(msg, DispenserResult.ACKNOWLEDGED)
        threading.Timer(
            DELAY_S, self._send_dispenser_result, args=(msg, DispenserResult.SUCCESS)
        ).start()

    def _send_dispenser_result(self, req: DispenserRequest, status: int) -> None:
        result = DispenserResult()
        result.time = self._now_msg()
        result.request_guid = req.request_guid
        result.source_guid = req.target_guid
        result.status = status
        self._dispenser_pub.publish(result)

    # ---- ingestor ---------------------------------------------------------
    def _on_ingestor_request(self, msg: IngestorRequest) -> None:
        key = f"I::{msg.target_guid}::{msg.request_guid}"
        with self._lock:
            self._seen_ingestors.add(msg.target_guid)
            if key in self._handled_requests:
                return
            self._handled_requests.add(key)

        self.get_logger().info(
            f"IngestorRequest target={msg.target_guid} request={msg.request_guid} → ACK + SUCCESS"
        )
        self._send_ingestor_result(msg, IngestorResult.ACKNOWLEDGED)
        threading.Timer(
            DELAY_S, self._send_ingestor_result, args=(msg, IngestorResult.SUCCESS)
        ).start()

    def _send_ingestor_result(self, req: IngestorRequest, status: int) -> None:
        result = IngestorResult()
        result.time = self._now_msg()
        result.request_guid = req.request_guid
        result.source_guid = req.target_guid
        result.status = status
        self._ingestor_pub.publish(result)


def main() -> int:
    rclpy.init()
    node = MockHandlerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
