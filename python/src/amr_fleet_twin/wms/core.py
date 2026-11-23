"""Mock WMS: submits orders to the fleet and tracks them through ack and status messages.

Transport-agnostic: give it a ``publish(topic, payload_bytes, qos)`` callable and feed received messages to
``on_message``. ``MqttTransport`` (mqtt.py) does both over paho; tests use an in-memory bus.

Reliability is in the application protocol, not in MQTT: an order without an ack after ``retry_s`` is sent again
with the same order id (the fleet answers duplicates with the first ack and creates no second order), up to
``max_attempts``.
"""

from __future__ import annotations

import itertools
import json
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, field
from typing import Any, Callable

from . import protocol

Publish = Callable[[str, bytes, int], None]

# Local order states before / besides the fleet statuses.
SENT = "sent"
REJECTED = "rejected"
ACCEPTED = "accepted"
NO_ACK = "no_ack"
FINAL = ("done", "failed", REJECTED, NO_ACK)


@dataclass
class OrderRecord:
    order_id: str
    message: dict[str, Any]
    submitted_wall: float
    attempts: int = 1
    state: str = SENT
    ack_wall: float | None = None
    reason: str | None = None
    robot: str | None = None
    created_s: float | None = None
    assigned_s: float | None = None
    done_s: float | None = None
    finished_wall: float | None = None
    history: list[dict[str, Any]] = field(default_factory=list)

    @property
    def ack_latency_ms(self) -> float | None:
        """Wall time from the first send to the ack (includes retries)."""
        return None if self.ack_wall is None else (self.ack_wall - self.submitted_wall) * 1000.0

    @property
    def is_final(self) -> bool:
        return self.state in FINAL

    def to_json(self) -> dict[str, Any]:
        data = asdict(self)
        data["ack_latency_ms"] = self.ack_latency_ms
        return data


class MockWms:
    def __init__(
        self,
        publish: Publish,
        *,
        prefix: str = protocol.PREFIX,
        retry_s: float = 2.0,
        max_attempts: int = 5,
        id_prefix: str = "wms",
        clock: Callable[[], float] = time.perf_counter,  # monotonic, sub-ms on Windows (time.monotonic ticks at ~15.6 ms)
    ) -> None:
        self._publish = publish
        self.prefix = prefix
        self.retry_s = retry_s
        self.max_attempts = max_attempts
        self.id_prefix = id_prefix
        self._clock = clock
        self._lock = threading.Lock()
        self._ids = itertools.count(1)
        self.orders: dict[str, OrderRecord] = {}
        self.fleet_state: dict[str, Any] | None = None
        self.kpi: dict[str, Any] | None = None
        self.alarms: deque[dict[str, Any]] = deque(maxlen=100)
        # Messages that failed validation, by topic kind (kept for the report; never crash on bad input).
        self.invalid: list[tuple[str, list[str]]] = []
        self.received = 0
        self.unknown_orders = 0

    # ---- sending
    def submit(
        self,
        to: str,
        *,
        source: str | None = None,
        order_type: str = "transport",
        priority: int = 0,
        robot: str | None = None,
        order_id: str | None = None,
    ) -> OrderRecord:
        """Send an order. Raises ValueError (before sending) if the message is invalid."""
        with self._lock:
            if order_id is None:
                order_id = f"{self.id_prefix}-{next(self._ids):06d}"
            if order_id in self.orders:
                raise ValueError(f"order id {order_id!r} was already used")
            message = protocol.make_order(order_id, to, source=source, order_type=order_type, priority=priority, robot=robot)
            record = OrderRecord(order_id=order_id, message=message, submitted_wall=self._clock())
            self.orders[order_id] = record
        self._send(record)
        return record

    def _send(self, record: OrderRecord) -> None:
        payload = json.dumps(record.message, separators=(",", ":")).encode("utf-8")
        self._publish(protocol.submit_topic(self.prefix), payload, 1)

    def tick(self) -> None:
        """Resend orders still waiting for an ack after retry_s; give up after max_attempts."""
        now = self._clock()
        resend: list[OrderRecord] = []
        with self._lock:
            for record in self.orders.values():
                if record.state != SENT or now - record.submitted_wall < self.retry_s * record.attempts:
                    continue
                if record.attempts >= self.max_attempts:
                    record.state = NO_ACK
                    record.finished_wall = now
                    continue
                record.attempts += 1
                resend.append(record)
        for record in resend:
            self._send(record)

    # ---- receiving
    def on_message(self, topic: str, payload: bytes) -> None:
        parsed = protocol.parse_topic(topic, self.prefix)
        if parsed is None or parsed.kind == "submit":
            return
        try:
            message = json.loads(payload.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            self.invalid.append((parsed.kind, [f"not JSON: {error}"]))
            return
        errors = protocol.validate_fleet_message(parsed.kind, message)
        now = self._clock()
        with self._lock:
            self.received += 1
            if errors:
                self.invalid.append((parsed.kind, errors))
                return
            if parsed.kind == "state":
                self.fleet_state = message
            elif parsed.kind == "kpi":
                self.kpi = message
            elif parsed.kind == "alarms":
                self.alarms.append(message)
            elif parsed.kind in ("ack", "status"):
                record = self.orders.get(parsed.order_id or "")
                if record is None:
                    self.unknown_orders += 1  # another WMS's order, or one from before a restart
                    return
                record.history.append({"kind": parsed.kind, "wall": now, **message})
                if parsed.kind == "ack":
                    self._on_ack(record, message, now)
                else:
                    self._on_status(record, message, now)

    def _on_ack(self, record: OrderRecord, message: dict[str, Any], now: float) -> None:
        if record.ack_wall is not None:
            return  # duplicate ack after a retry
        record.ack_wall = now
        if message["result"] == "rejected":
            record.state = REJECTED
            record.reason = message.get("reason")
            record.finished_wall = now
        elif record.state == SENT:
            record.state = ACCEPTED

    def _on_status(self, record: OrderRecord, message: dict[str, Any], now: float) -> None:
        status = message["status"]
        # QoS 1 may redeliver or reorder; never move backwards.
        order = {SENT: 0, ACCEPTED: 1, "queued": 2, "assigned": 3, "done": 4, "failed": 4}
        if order.get(status, 0) < order.get(record.state, 0):
            return
        record.state = status
        record.robot = message.get("robot") or record.robot
        record.created_s = message.get("created_s", record.created_s)
        record.assigned_s = message.get("assigned_s", record.assigned_s)
        record.done_s = message.get("done_s", record.done_s)
        if status in ("done", "failed"):
            record.finished_wall = now
            record.reason = message.get("reason", record.reason)

    # ---- queries
    def get(self, order_id: str) -> OrderRecord | None:
        with self._lock:
            return self.orders.get(order_id)

    def all_final(self) -> bool:
        with self._lock:
            return all(record.is_final for record in self.orders.values())

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            counts: dict[str, int] = {}
            for record in self.orders.values():
                counts[record.state] = counts.get(record.state, 0) + 1
            return {
                "orders": counts,
                "received": self.received,
                "invalid": len(self.invalid),
                "unknown_orders": self.unknown_orders,
                "alarms": len(self.alarms),
                "fleet_sim_time": self.fleet_state.get("sim_time") if self.fleet_state else None,
            }
