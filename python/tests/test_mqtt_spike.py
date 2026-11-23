"""The spike helper's broker, echo and retained seed work end to end (pure Python, random local port)."""

import asyncio
import socket
import sys
import threading
from pathlib import Path

import paho.mqtt.client as mqtt
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import mqtt_spike  # noqa: E402


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def spike_port():
    port = free_port()
    loop = asyncio.new_event_loop()
    stop = asyncio.Event()

    async def serve():
        broker = mqtt_spike.Broker(mqtt_spike.broker_config("127.0.0.1", port))
        await broker.start()
        echo = await asyncio.to_thread(mqtt_spike.start_echo, "127.0.0.1", port)
        started.set()
        await stop.wait()
        echo.loop_stop()
        echo.disconnect()
        await broker.shutdown()

    started = threading.Event()
    thread = threading.Thread(target=loop.run_until_complete, args=(serve(),), daemon=True)
    thread.start()
    assert started.wait(10), "broker did not start"
    yield port
    loop.call_soon_threadsafe(stop.set)
    thread.join(10)


def test_echo_and_retained(spike_port):
    received: dict[str, bytes] = {}
    got_all = threading.Event()
    payload = "7|AMR-07 도착".encode()

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="test-client")

    def on_message(_c, _u, message):
        received[message.topic] = message.payload
        if {"amrtwin/spike/pong", "amrtwin/spike/retained"} <= received.keys():
            got_all.set()

    def on_connect(c, _u, _f, _rc, _p):
        c.subscribe([("amrtwin/spike/pong", 1), ("amrtwin/spike/retained", 1)])

    def on_subscribe(c, _u, _mid, _codes, _p):
        c.publish("amrtwin/spike/ping", payload, qos=1)

    client.on_message = on_message
    client.on_connect = on_connect
    client.on_subscribe = on_subscribe
    client.connect("127.0.0.1", spike_port)
    client.loop_start()
    try:
        assert got_all.wait(10), f"received only {sorted(received)}"
    finally:
        client.loop_stop()
        client.disconnect()

    assert received["amrtwin/spike/pong"] == payload
    assert received["amrtwin/spike/retained"] == mqtt_spike.RETAINED_SEED
