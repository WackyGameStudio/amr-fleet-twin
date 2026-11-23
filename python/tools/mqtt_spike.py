"""Local MQTT spike helper: development broker + echo client + retained seed message.

Pairs with the UE probe commandlet (-run=TwinMqttProbe -Echo):
- echoes amrtwin/spike/ping -> amrtwin/spike/pong (QoS 1)
- publishes amrtwin/spike/retained with retain=1 so the probe can check retained delivery

Usage (from python/):
    uv run python tools/mqtt_spike.py                     # amqtt broker on 127.0.0.1:1883 + echo
    uv run python tools/mqtt_spike.py --no-broker         # echo only, against another broker (e.g. Mosquitto)
    uv run python tools/mqtt_spike.py --duration 120      # stop after 120 s (default: until Ctrl+C)
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import logging
import threading

import paho.mqtt.client as mqtt
from amqtt.broker import Broker

PREFIX = "amrtwin/spike/"
RETAINED_SEED = b"retained-seed"


def broker_config(host: str, port: int) -> dict:
    return {
        "listeners": {"default": {"type": "tcp", "bind": f"{host}:{port}"}},
        "plugins": {"amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True}},
    }


def start_echo(host: str, port: int, timeout: float = 5.0) -> mqtt.Client:
    """Connect the echo client (paho network thread). Returns once subscribed and the retained seed is published."""
    subscribed = threading.Event()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="amrtwin-spike-echo")

    # Callbacks run on paho's network thread: never block there (waiting for an ack would deadlock it).
    def on_connect(c: mqtt.Client, _userdata, _flags, reason_code, _properties) -> None:
        if not reason_code.is_failure:
            c.subscribe(PREFIX + "ping", qos=1)

    def on_subscribe(_c, _userdata, _mid, _reason_codes, _properties) -> None:
        subscribed.set()

    def on_message(c: mqtt.Client, _userdata, message: mqtt.MQTTMessage) -> None:
        c.publish(PREFIX + "pong", message.payload, qos=1)

    client.on_connect = on_connect
    client.on_subscribe = on_subscribe
    client.on_message = on_message
    client.connect(host, port)
    client.loop_start()
    if not subscribed.wait(timeout):
        client.loop_stop()
        raise TimeoutError(f"echo client could not connect/subscribe to {host}:{port}")
    client.publish(PREFIX + "retained", RETAINED_SEED, qos=1, retain=True).wait_for_publish(timeout)
    return client


async def run(host: str, port: int, with_broker: bool, duration: float | None) -> None:
    broker = Broker(broker_config(host, port)) if with_broker else None
    if broker:
        await broker.start()
    echo = await asyncio.to_thread(start_echo, host, port)
    print(f"READY broker={'amqtt' if broker else 'external'} {host}:{port}", flush=True)
    try:
        if duration is None:
            await asyncio.Event().wait()
        else:
            await asyncio.sleep(duration)
    finally:
        echo.loop_stop()
        echo.disconnect()
        if broker:
            await broker.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--no-broker", action="store_true", help="use an already running broker")
    parser.add_argument("--duration", type=float, default=None, help="seconds to run (default: forever)")
    args = parser.parse_args()
    logging.basicConfig(level=logging.WARNING)
    with contextlib.suppress(KeyboardInterrupt):
        asyncio.run(run(args.host, args.port, not args.no_broker, args.duration))


if __name__ == "__main__":
    main()
