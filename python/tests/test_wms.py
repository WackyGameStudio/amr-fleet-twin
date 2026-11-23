"""Mock WMS: protocol validation, order tracking (acks, statuses, retries) and the REST front, without a broker."""

from __future__ import annotations

import json
import threading
import urllib.error
import urllib.request

import pytest

from amr_fleet_twin.wms import protocol
from amr_fleet_twin.wms.core import MockWms
from amr_fleet_twin.wms.server import make_server

P = protocol.PREFIX


def header(seq: int = 0, sim_time: float = 1.0) -> dict:
    # UE writes JSON numbers as doubles
    return {"schema_version": 1, "seq": float(seq), "sim_time": sim_time, "wall_time": "2026-11-23T05:00:00.000Z"}


class Bus:
    """Records what the WMS publishes."""

    def __init__(self) -> None:
        self.sent: list[tuple[str, dict, int]] = []

    def publish(self, topic: str, payload: bytes, qos: int) -> None:
        self.sent.append((topic, json.loads(payload), qos))


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def __call__(self) -> float:
        return self.now


def deliver(wms: MockWms, topic: str, body: dict) -> None:
    wms.on_message(topic, json.dumps(body).encode("utf-8"))


# ---- protocol

def test_topics_round_trip():
    assert protocol.parse_topic(f"{P}/orders/wms-1/ack") == protocol.Topic("ack", "wms-1")
    assert protocol.parse_topic(f"{P}/orders/wms-1/status") == protocol.Topic("status", "wms-1")
    assert protocol.parse_topic(f"{P}/fleet/state") == protocol.Topic("state")
    assert protocol.parse_topic(f"{P}/alarms") == protocol.Topic("alarms")
    assert protocol.parse_topic(protocol.submit_topic()) == protocol.Topic("submit")
    assert protocol.parse_topic("other/v1/fleet/state") is None
    assert protocol.parse_topic(f"{P}/orders/a/b/ack") is None


def test_order_validation_matches_fleet_rules():
    assert protocol.validate_order(protocol.make_order("wms-1", "S1", source="A1_3")) == []
    assert protocol.validate_order({"order_id": "m1", "type": "move", "to": "S1"}) == []
    errors = protocol.validate_order({"order_id": "a/b", "type": "teleport", "priority": "high", "robot": 3})
    assert any("order_id" in e for e in errors)
    assert any("teleport" in e for e in errors)
    assert any("priority" in e for e in errors)
    assert any("robot" in e for e in errors)
    assert any("'from'" in e for e in protocol.validate_order({"order_id": "x", "to": "S1"}))
    with pytest.raises(ValueError):
        protocol.make_order("x" * 65, "S1", source="A1_3")


def test_fleet_message_validation():
    good_state = {**header(), "layout": "w1_base", "queued": 0.0,
                  "robots": [{"name": "AMR-01", "x": 1.0, "y": 2.0, "yaw": 0.0, "speed": 0.5, "mode": "moving"}]}
    assert protocol.validate_fleet_message("state", good_state) == []
    bad_state = {**good_state, "robots": [{"name": "AMR-01", "x": 1.0, "y": 2.0, "yaw": 0.0, "speed": 0.5, "mode": "flying"}]}
    assert protocol.validate_fleet_message("state", bad_state)
    assert protocol.validate_fleet_message("ack", {**header(), "order_id": "x", "result": "rejected"})  # no reason
    assert protocol.validate_fleet_message("status", {**header(), "order_id": "x", "status": "done", "robot": "AMR-01"})  # no done_s
    assert protocol.validate_fleet_message("alarms", {**header(), "kind": "deadlock", "severity": "info"})
    assert protocol.validate_fleet_message("state", {**good_state, "seq": 1.5})


# ---- order tracking

def test_order_lifecycle_and_report_fields():
    bus, clock = Bus(), Clock()
    wms = MockWms(bus.publish, clock=clock)
    record = wms.submit("S1", source="A1_3", priority=2)
    topic, message, qos = bus.sent[0]
    assert topic == f"{P}/orders/submit" and qos == 1
    assert message == {"schema_version": 1, "order_id": "wms-000001", "type": "transport", "to": "S1", "from": "A1_3", "priority": 2}

    clock.now += 0.004
    deliver(wms, f"{P}/orders/wms-000001/ack", {**header(1), "order_id": "wms-000001", "result": "accepted"})
    assert record.state == "accepted"
    assert record.ack_latency_ms == pytest.approx(4.0)
    deliver(wms, f"{P}/orders/wms-000001/status", {**header(2), "order_id": "wms-000001", "status": "queued", "robot": None, "created_s": 10.0})
    deliver(wms, f"{P}/orders/wms-000001/status",
            {**header(3), "order_id": "wms-000001", "status": "assigned", "robot": "AMR-02", "created_s": 10.0, "assigned_s": 10.5})
    # A late redelivery of "queued" must not move the order backwards.
    deliver(wms, f"{P}/orders/wms-000001/status", {**header(2), "order_id": "wms-000001", "status": "queued", "robot": None, "created_s": 10.0})
    assert record.state == "assigned"
    deliver(wms, f"{P}/orders/wms-000001/status",
            {**header(4), "order_id": "wms-000001", "status": "done", "robot": "AMR-02", "created_s": 10.0, "assigned_s": 10.5, "done_s": 52.0})
    assert record.state == "done" and record.is_final
    assert (record.robot, record.assigned_s, record.done_s) == ("AMR-02", 10.5, 52.0)
    assert wms.all_final()
    assert wms.invalid == []
    assert json.dumps(record.to_json())  # serialisable for the REST front


def test_rejection_retry_and_no_ack():
    bus, clock = Bus(), Clock()
    wms = MockWms(bus.publish, clock=clock, retry_s=2.0, max_attempts=3)
    rejected = wms.submit("NOPE", source="A1_3")
    deliver(wms, f"{P}/orders/{rejected.order_id}/ack",
            {**header(), "order_id": rejected.order_id, "result": "rejected", "reason": "unknown node 'NOPE' in 'to'"})
    assert rejected.state == "rejected" and "NOPE" in rejected.reason

    silent = wms.submit("S1", source="A1_3")
    sends = lambda: sum(1 for topic, message, _ in bus.sent if message["order_id"] == silent.order_id)  # noqa: E731
    clock.now += 1.9
    wms.tick()
    assert sends() == 1
    clock.now += 0.2
    wms.tick()
    assert sends() == 2 and silent.attempts == 2  # same order id again: the fleet deduplicates
    clock.now += 2.0
    wms.tick()
    assert sends() == 3
    clock.now += 2.0
    wms.tick()
    assert silent.state == "no_ack" and sends() == 3

    # The first ack wins; a second one (answer to the retry) changes nothing.
    late = wms.submit("S2", source="A0_1")
    clock.now += 2.5
    wms.tick()
    deliver(wms, f"{P}/orders/{late.order_id}/ack", {**header(), "order_id": late.order_id, "result": "accepted"})
    first_ack = late.ack_wall
    clock.now += 1.0
    deliver(wms, f"{P}/orders/{late.order_id}/ack", {**header(), "order_id": late.order_id, "result": "accepted"})
    assert late.ack_wall == first_ack and late.state == "accepted"


def test_bad_input_is_recorded_not_raised():
    wms = MockWms(Bus().publish, clock=Clock())
    wms.on_message(f"{P}/fleet/state", b"{not json")
    deliver(wms, f"{P}/fleet/kpi", {**header(), "orders_done": 1.0})  # missing fields
    deliver(wms, f"{P}/orders/someone-else/ack", {**header(), "order_id": "someone-else", "result": "accepted"})
    assert len(wms.invalid) == 2
    assert wms.unknown_orders == 1
    with pytest.raises(ValueError):
        wms.submit("S1")  # transport without a source


# ---- REST

@pytest.fixture()
def rest():
    bus = Bus()
    wms = MockWms(bus.publish, clock=Clock())
    server = make_server(wms, ("127.0.0.1", 0))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    yield base, wms, bus
    server.shutdown()
    server.server_close()


def call(method: str, url: str, body: dict | None = None) -> tuple[int, object]:
    data = None if body is None else json.dumps(body).encode("utf-8")
    request = urllib.request.Request(url, data=data, method=method, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read())
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read())


def test_rest_orders(rest):
    base, wms, bus = rest
    status, body = call("POST", f"{base}/orders", {"from": "A1_3", "to": "S1", "priority": 1})
    assert status == 202 and body["order_id"] == "wms-000001" and body["state"] == "sent"
    assert bus.sent[-1][1]["priority"] == 1
    status, body = call("POST", f"{base}/orders", {"type": "move", "to": "P0", "order_id": "move-1"})
    assert status == 202 and body["order_id"] == "move-1"
    status, body = call("POST", f"{base}/orders", {"type": "move", "to": "P0", "order_id": "move-1"})
    assert status == 409
    status, body = call("POST", f"{base}/orders", {"to": "S1"})
    assert status == 400 and any("'from'" in e for e in body["errors"])
    assert len(wms.orders) == 2  # bad requests use no ids

    deliver(wms, f"{P}/orders/wms-000001/ack", {**header(), "order_id": "wms-000001", "result": "accepted"})
    status, body = call("GET", f"{base}/orders/wms-000001")
    assert status == 200 and body["state"] == "accepted" and body["history"][0]["kind"] == "ack"
    status, body = call("GET", f"{base}/orders?limit=1")
    assert status == 200 and [o["order_id"] for o in body] == ["move-1"]
    assert call("GET", f"{base}/orders/nope")[0] == 404
    status, body = call("GET", f"{base}/health")
    assert status == 200 and body["orders"] == {"accepted": 1, "sent": 1}
