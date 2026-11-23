"""Fleet link protocol, Python side (mirror of FTwinFleetLink in Plugins/TwinFleet/Source/TwinFleet/Public/TwinFleetLink.h).

Topics under ``amrtwin/v1``. Own design that borrows the VDA 5050 split into order / state / events; not VDA 5050
compliant.

    orders/submit             WMS -> fleet  QoS 1  order
    orders/<order_id>/ack     fleet -> WMS  QoS 1  accepted | rejected (+ reason); a repeated id gets the first ack again
    orders/<order_id>/status  fleet -> WMS  QoS 1  queued | assigned | done | failed
    fleet/state               fleet -> *    QoS 0  robots and queue, 2 Hz of simulated time
    fleet/events              fleet -> *    QoS 1  every fleet event
    alarms                    fleet -> *    QoS 1  warning and alarm events
    fleet/kpi                 fleet -> *    QoS 0  running KPIs, 1 Hz of simulated time

Fleet messages carry the header ``schema_version``, ``seq``, ``sim_time``, ``wall_time``.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any

SCHEMA_VERSION = 1
PREFIX = "amrtwin/v1"

ORDER_TYPES = ("transport", "move")
ORDER_STATUSES = ("queued", "assigned", "done", "failed")
ACK_RESULTS = ("accepted", "rejected")
ROBOT_MODES = ("idle", "moving", "working", "returning", "recovering", "waiting", "slow", "protective_stop")
SEVERITIES = ("info", "warning", "alarm")
EVENT_KINDS = (
    "order_queued",
    "order_assigned",
    "order_done",
    "order_failed",
    "protective_stop",
    "intervention",
    "deadlock",
    "stall",
    "collision",
    "worker_contact",
)

# The order id becomes a topic level.
_ORDER_ID = re.compile(r"^[^/+#]{1,64}$")


def submit_topic(prefix: str = PREFIX) -> str:
    return f"{prefix}/orders/submit"


def subscriptions(prefix: str = PREFIX) -> list[str]:
    """Topic filters a WMS subscribes to."""
    return [
        f"{prefix}/orders/+/ack",
        f"{prefix}/orders/+/status",
        f"{prefix}/fleet/state",
        f"{prefix}/fleet/kpi",
        f"{prefix}/alarms",
    ]


@dataclass(frozen=True)
class Topic:
    """A parsed fleet topic: kind is ack, status, submit, state, events, alarms, kpi (order_id for ack / status)."""

    kind: str
    order_id: str | None = None


def parse_topic(topic: str, prefix: str = PREFIX) -> Topic | None:
    if not topic.startswith(prefix + "/"):
        return None
    rest = topic[len(prefix) + 1 :].split("/")
    if rest == ["orders", "submit"]:
        return Topic("submit")
    if len(rest) == 3 and rest[0] == "orders" and rest[2] in ("ack", "status"):
        return Topic(rest[2], rest[1])
    if rest in (["fleet", "state"], ["fleet", "events"], ["fleet", "kpi"]):
        return Topic(rest[1])
    if rest == ["alarms"]:
        return Topic("alarms")
    return None


def make_order(
    order_id: str,
    to: str,
    *,
    source: str | None = None,
    order_type: str = "transport",
    priority: int = 0,
    robot: str | None = None,
) -> dict[str, Any]:
    """Order message. ``source`` is the pickup node of a transport (JSON key ``from``)."""
    message: dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "order_id": order_id,
        "type": order_type,
        "to": to,
        "priority": priority,
    }
    if source is not None:
        message["from"] = source
    if robot:
        message["robot"] = robot
    errors = validate_order(message)
    if errors:
        raise ValueError("; ".join(errors))
    return message


def validate_order(message: Any) -> list[str]:
    """Problems with an order message (layout-independent checks; the fleet also checks node and robot names)."""
    if not isinstance(message, dict):
        return ["order must be a JSON object"]
    errors: list[str] = []
    order_id = message.get("order_id")
    if not isinstance(order_id, str) or not _ORDER_ID.match(order_id):
        errors.append("order_id must be 1-64 characters without '/', '+' or '#'")
    version = message.get("schema_version", SCHEMA_VERSION)
    if version != SCHEMA_VERSION:
        errors.append(f"schema_version {version!r} is not supported (expected {SCHEMA_VERSION})")
    order_type = message.get("type", "transport")
    if order_type not in ORDER_TYPES:
        errors.append(f"unknown type {order_type!r} ({', '.join(ORDER_TYPES)})")
    required = ("from", "to") if order_type == "transport" else ("to",)
    for key in required:
        if not isinstance(message.get(key), str) or not message.get(key):
            errors.append(f"'{key}' (node id) is required")
    priority = message.get("priority", 0)
    if isinstance(priority, bool) or not isinstance(priority, (int, float)):
        errors.append("'priority' must be a number")
    robot = message.get("robot")
    if robot is not None and not isinstance(robot, str):
        errors.append("'robot' must be a robot name")
    return errors


def _header_errors(message: dict[str, Any]) -> list[str]:
    errors = []
    if message.get("schema_version") != SCHEMA_VERSION:
        errors.append(f"schema_version must be {SCHEMA_VERSION}")
    seq = message.get("seq")
    # UE's JSON writer emits doubles; an integral 12.0 is a valid seq.
    if isinstance(seq, bool) or not isinstance(seq, (int, float)) or seq < 0 or not float(seq).is_integer():
        errors.append("seq must be a non-negative integer")
    if not isinstance(message.get("sim_time"), (int, float)):
        errors.append("sim_time must be a number")
    if not isinstance(message.get("wall_time"), str):
        errors.append("wall_time must be an ISO 8601 string")
    return errors


def validate_fleet_message(kind: str, message: Any) -> list[str]:
    """Problems with a fleet -> WMS message of the given topic kind (ack, status, state, events, alarms, kpi)."""
    if not isinstance(message, dict):
        return ["message must be a JSON object"]
    errors = _header_errors(message)
    if kind == "ack":
        if message.get("result") not in ACK_RESULTS:
            errors.append(f"result must be one of {ACK_RESULTS}")
        if message.get("result") == "rejected" and not message.get("reason"):
            errors.append("a rejection needs a reason")
    elif kind == "status":
        if message.get("status") not in ORDER_STATUSES:
            errors.append(f"status must be one of {ORDER_STATUSES}")
        if message.get("status") in ("done", "failed") and not isinstance(message.get("done_s"), (int, float)):
            errors.append("done / failed status needs done_s")
        if message.get("status") in ("assigned", "done") and not message.get("robot"):
            errors.append("assigned / done status needs the robot")
    elif kind == "state":
        robots = message.get("robots")
        if not isinstance(robots, list):
            errors.append("robots must be a list")
        else:
            for index, robot in enumerate(robots):
                if not isinstance(robot, dict) or robot.get("mode") not in ROBOT_MODES:
                    errors.append(f"robots[{index}].mode must be one of {ROBOT_MODES}")
                    continue
                for key in ("x", "y", "yaw", "speed"):
                    if not isinstance(robot.get(key), (int, float)):
                        errors.append(f"robots[{index}].{key} must be a number")
    elif kind in ("events", "alarms"):
        if message.get("kind") not in EVENT_KINDS:
            errors.append(f"kind must be one of {EVENT_KINDS}")
        if message.get("severity") not in SEVERITIES:
            errors.append(f"severity must be one of {SEVERITIES}")
        if kind == "alarms" and message.get("severity") == "info":
            errors.append("alarms carry warning or alarm severity only")
    elif kind == "kpi":
        for key in ("orders_done", "queued", "throughput_per_hour"):
            if not isinstance(message.get(key), (int, float)):
                errors.append(f"{key} must be a number")
    else:
        errors.append(f"unknown message kind {kind!r}")
    if kind in ("ack", "status") and not isinstance(message.get("order_id"), str):
        errors.append("order_id must be a string")
    return errors
