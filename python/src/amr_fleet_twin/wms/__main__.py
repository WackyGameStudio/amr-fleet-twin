"""Mock WMS command line.

    uv run python -m amr_fleet_twin.wms broker [--mqtt 127.0.0.1:1883]
    uv run python -m amr_fleet_twin.wms serve [--mqtt 127.0.0.1:1883] [--http 127.0.0.1:8080] [--broker]
    uv run python -m amr_fleet_twin.wms demo  [--mqtt 127.0.0.1:1883] [--orders 12] [--interval 1.5] [--out report.json]

``serve`` runs the REST front (see server.py). ``demo`` sends random pickup -> station transports from the layout
(plus one order with an unknown node, which must be rejected, and one deliberate resend of an accepted order id,
which must not create a second order), waits until every order is finished and prints / writes a report.
The fleet side is the UE twin with the twin_common.relay gateway connected to the same broker.
"""

from __future__ import annotations

import argparse
import json
import random
import statistics
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from ..paths import LAYOUTS_DIR, repo_relative
from . import protocol
from .core import MockWms
from .mqtt import DevBroker, MqttTransport, split_address
from .server import make_server


def _percentile(values: list[float], q: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, round(q * (len(ordered) - 1))))
    return ordered[index]


def _connect(args: argparse.Namespace) -> tuple[MockWms, MqttTransport, DevBroker | None]:
    broker = None
    if args.broker:
        broker = DevBroker(args.mqtt)
        broker.start()
        print(f"dev broker (amqtt) on {args.mqtt}", flush=True)
    holder: dict[str, MockWms] = {}
    transport = MqttTransport(args.mqtt, lambda topic, payload: holder["wms"].on_message(topic, payload), prefix=args.prefix)
    wms = MockWms(transport.publish, prefix=args.prefix, retry_s=args.retry, max_attempts=args.attempts)
    holder["wms"] = wms
    transport.start()
    return wms, transport, broker


def _ticker(wms: MockWms, stop: threading.Event) -> None:
    while not stop.wait(0.2):
        wms.tick()


def cmd_broker(args: argparse.Namespace) -> int:
    broker = DevBroker(args.mqtt)
    broker.start()
    print(f"dev broker (amqtt) on {args.mqtt}, Ctrl+C to stop", flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        broker.stop()
    return 0


def cmd_serve(args: argparse.Namespace) -> int:
    wms, transport, broker = _connect(args)
    stop = threading.Event()
    threading.Thread(target=_ticker, args=(wms, stop), daemon=True).start()
    server = make_server(wms, split_address(args.http, 8080), transport.connected.is_set)
    print(f"mock WMS: REST on http://{args.http}, MQTT {args.mqtt}, prefix {args.prefix}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        transport.stop()
        if broker:
            broker.stop()
    return 0


def _layout_nodes(layout_arg: str) -> tuple[str, list[str], list[str]]:
    path = Path(layout_arg)
    if not path.suffix:
        path = LAYOUTS_DIR / f"{layout_arg}.json"
    layout = json.loads(path.read_text(encoding="utf-8"))
    pickups = [node["id"] for node in layout["nodes"] if node.get("kind") == "pickup"]
    stations = [station["node"] for station in layout.get("stations", [])]
    if not pickups or not stations:
        raise SystemExit(f"{path}: layout needs pickup nodes and stations")
    return layout["id"], pickups, stations


def cmd_demo(args: argparse.Namespace) -> int:
    layout_id, pickups, stations = _layout_nodes(args.layout)
    rng = random.Random(args.seed)
    wms, transport, broker = _connect(args)
    stop = threading.Event()
    threading.Thread(target=_ticker, args=(wms, stop), daemon=True).start()
    started = time.monotonic()
    try:
        # The fleet publishes its state at 2 Hz of sim time: wait for it so orders are not sent into the void.
        deadline = time.monotonic() + args.wait_fleet
        while wms.fleet_state is None and time.monotonic() < deadline:
            time.sleep(0.1)
        if wms.fleet_state is None:
            print(f"no fleet state on {args.prefix}/fleet/state within {args.wait_fleet:.0f} s: is the twin running with the relay gateway?",
                  file=sys.stderr)
            return 2
        print(f"fleet online: layout {wms.fleet_state.get('layout')}, {len(wms.fleet_state.get('robots', []))} robots, "
              f"sim time {wms.fleet_state.get('sim_time')} s", flush=True)

        valid: list[str] = []
        for index in range(args.orders):
            record = wms.submit(rng.choice(stations), source=rng.choice(pickups))
            valid.append(record.order_id)
            if index == 0:
                first = record
            time.sleep(args.interval)
        bad = wms.submit("NO_SUCH_NODE", source=pickups[0])
        # Deliberate resend of an accepted order id (what a WMS retry after a lost ack looks like on the wire).
        transport.publish(protocol.submit_topic(args.prefix), json.dumps(first.message).encode("utf-8"), 1)

        deadline = time.monotonic() + args.timeout
        while not wms.all_final() and time.monotonic() < deadline:
            time.sleep(0.2)
        time.sleep(1.5)  # let the last KPI / duplicate ack arrive
    finally:
        stop.set()
        transport.stop()
        if broker:
            broker.stop()

    records = [wms.orders[order_id] for order_id in valid]
    acks = [r.ack_latency_ms for r in records if r.ack_latency_ms is not None]
    cycles = [r.done_s - r.assigned_s for r in records if r.done_s is not None and r.assigned_s is not None and r.state == "done"]
    queues = [r.assigned_s - r.created_s for r in records if r.assigned_s is not None and r.created_s is not None]
    states: dict[str, int] = {}
    for record in records:
        states[record.state] = states.get(record.state, 0) + 1
    duplicate_acks = sum(1 for entry in first.history if entry["kind"] == "ack") - 1
    report: dict[str, Any] = {
        "format": "amrtwin-wms-demo",
        "format_version": 1,
        "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "layout": layout_id,
        "mqtt": args.mqtt,
        "orders_sent": len(records),
        "states": states,
        "all_done": states.get("done", 0) == len(records),
        "rejected_check": {"order_id": bad.order_id, "state": bad.state, "reason": bad.reason},
        "duplicate_check": {"order_id": first.order_id, "acks_received": duplicate_acks + 1,
                            "status_messages": sum(1 for entry in first.history if entry["kind"] == "status")},
        "retries": sum(r.attempts - 1 for r in records),
        "ack_latency_ms": {"p50": _percentile(acks, 0.5), "p95": _percentile(acks, 0.95), "max": max(acks) if acks else None, "n": len(acks)},
        "sim_cycle_s": {"mean": statistics.fmean(cycles) if cycles else None, "max": max(cycles) if cycles else None},
        "sim_queue_s": {"mean": statistics.fmean(queues) if queues else None},
        "fleet_kpi": wms.kpi,
        "alarms": len(wms.alarms),
        "invalid_messages": wms.invalid[:20],
        "wall_s": round(time.monotonic() - started, 1),
        "orders": [record.to_json() for record in records] + [bad.to_json()],
    }
    print(json.dumps({k: v for k, v in report.items() if k not in ("orders", "invalid_messages")}, indent=2, ensure_ascii=False))
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")
        print(f"report: {repo_relative(out)}")
    ok = report["all_done"] and bad.state == "rejected" and not wms.invalid
    return 0 if ok else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m amr_fleet_twin.wms", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mqtt", default="127.0.0.1:1883", help="MQTT broker host:port")
    parser.add_argument("--prefix", default=protocol.PREFIX, help="topic prefix")
    parser.add_argument("--broker", action="store_true", help="start an in-process amqtt broker on --mqtt")
    parser.add_argument("--retry", type=float, default=2.0, help="resend an order without ack after this many seconds")
    parser.add_argument("--attempts", type=int, default=5, help="sends per order before giving up")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("broker", help="development MQTT broker only (amqtt)")
    serve = sub.add_parser("serve", help="REST front")
    serve.add_argument("--http", default="127.0.0.1:8080", help="REST listen host:port")
    demo = sub.add_parser("demo", help="send random orders and report")
    demo.add_argument("--layout", default="w1_base", help="layout id or path (pickup and station nodes)")
    demo.add_argument("--orders", type=int, default=12, help="number of valid orders (>= 1)")
    demo.add_argument("--interval", type=float, default=1.5, help="seconds between orders")
    demo.add_argument("--seed", type=int, default=1)
    demo.add_argument("--wait-fleet", type=float, default=60.0, help="seconds to wait for the first fleet state")
    demo.add_argument("--timeout", type=float, default=900.0, help="seconds to wait for all orders to finish")
    demo.add_argument("--out", default=None, help="write the JSON report here")
    args = parser.parse_args(argv)
    if args.command == "demo" and args.orders < 1:
        parser.error("--orders must be >= 1")
    return {"broker": cmd_broker, "serve": cmd_serve, "demo": cmd_demo}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
