"""REST front of the mock WMS (standard library HTTP server, local use).

    GET  /health          {"ok": true, "mqtt": connected}
    POST /orders          {"type"?: "transport"|"move", "from"?, "to", "priority"?, "robot"?, "order_id"?} -> 202 order
    GET  /orders          orders, newest first (?limit=N, default 100)
    GET  /orders/<id>     one order with its ack / status history
    GET  /fleet           last fleet state and KPI message
    GET  /alarms          recent alarm messages, newest first
"""

from __future__ import annotations

import json
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse

from . import protocol
from .core import MockWms

MAX_BODY = 64 * 1024


def make_server(wms: MockWms, address: tuple[str, int], is_connected: Callable[[], bool] = lambda: True) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        server_version = "amrtwin-mock-wms/1"

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002 - signature of the base class
            pass  # quiet; the CLI prints its own summary

        def _reply(self, status: HTTPStatus, body: Any) -> None:
            data = json.dumps(body, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:  # noqa: N802 - http.server naming
            url = urlparse(self.path)
            parts = [part for part in url.path.split("/") if part]
            if parts == ["health"]:
                self._reply(HTTPStatus.OK, {"ok": True, "mqtt": is_connected(), **wms.snapshot()})
            elif parts == ["orders"]:
                limit = int(parse_qs(url.query).get("limit", ["100"])[0])
                records = list(reversed(list(wms.orders.values())))[: max(limit, 0)]  # insertion order = submission order
                self._reply(HTTPStatus.OK, [record.to_json() for record in records])
            elif len(parts) == 2 and parts[0] == "orders":
                record = wms.get(parts[1])
                if record is None:
                    self._reply(HTTPStatus.NOT_FOUND, {"error": f"unknown order {parts[1]!r}"})
                else:
                    self._reply(HTTPStatus.OK, record.to_json())
            elif parts == ["fleet"]:
                self._reply(HTTPStatus.OK, {"state": wms.fleet_state, "kpi": wms.kpi})
            elif parts == ["alarms"]:
                self._reply(HTTPStatus.OK, list(reversed(wms.alarms)))
            else:
                self._reply(HTTPStatus.NOT_FOUND, {"error": "not found"})

        def do_POST(self) -> None:  # noqa: N802 - http.server naming
            if urlparse(self.path).path.rstrip("/") != "/orders":
                self._reply(HTTPStatus.NOT_FOUND, {"error": "not found"})
                return
            length = int(self.headers.get("Content-Length") or 0)
            if length <= 0 or length > MAX_BODY:
                self._reply(HTTPStatus.BAD_REQUEST, {"errors": [f"body must be 1..{MAX_BODY} bytes of JSON"]})
                return
            try:
                body = json.loads(self.rfile.read(length).decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as error:
                self._reply(HTTPStatus.BAD_REQUEST, {"errors": [f"not JSON: {error}"]})
                return
            if not isinstance(body, dict):
                self._reply(HTTPStatus.BAD_REQUEST, {"errors": ["body must be a JSON object"]})
                return
            # Validate with a placeholder id first so a bad request never consumes an order id.
            errors = protocol.validate_order({**body, "order_id": body.get("order_id") or "probe"})
            if errors:
                self._reply(HTTPStatus.BAD_REQUEST, {"errors": errors})
                return
            try:
                record = wms.submit(
                    body["to"],
                    source=body.get("from"),
                    order_type=body.get("type", "transport"),
                    priority=int(body.get("priority", 0)),
                    robot=body.get("robot"),
                    order_id=body.get("order_id"),
                )
            except ValueError as error:
                self._reply(HTTPStatus.CONFLICT, {"errors": [str(error)]})
                return
            self._reply(HTTPStatus.ACCEPTED, record.to_json())

    return ThreadingHTTPServer(address, Handler)
