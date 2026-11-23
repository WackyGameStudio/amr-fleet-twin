"""paho-mqtt transport for MockWms, and an optional in-process development broker (amqtt)."""

from __future__ import annotations

import asyncio
import contextlib
import threading
from typing import Callable

import paho.mqtt.client as mqtt

from . import protocol


def split_address(address: str, default_port: int) -> tuple[str, int]:
    host, _, port = address.rpartition(":")
    return (host, int(port)) if host else (address, default_port)


class MqttTransport:
    """Connects to a broker, subscribes to the WMS topics and hands every message to ``on_message``."""

    def __init__(self, address: str, on_message: Callable[[str, bytes], None], *, prefix: str = protocol.PREFIX,
                 client_id: str = "amrtwin-mock-wms") -> None:
        self.host, self.port = split_address(address, 1883)
        self.prefix = prefix
        self._on_message = on_message
        self.connected = threading.Event()
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self.client.on_connect = self._handle_connect
        self.client.on_disconnect = self._handle_disconnect
        self.client.on_message = self._handle_message
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)

    # Callbacks run on paho's network thread: never block there.
    def _handle_connect(self, client: mqtt.Client, _userdata, _flags, reason_code, _properties) -> None:
        if reason_code.is_failure:
            return
        for topic in protocol.subscriptions(self.prefix):
            client.subscribe(topic, qos=1)
        self.connected.set()

    def _handle_disconnect(self, _client, _userdata, _flags, _reason_code, _properties) -> None:
        self.connected.clear()

    def _handle_message(self, _client, _userdata, message: mqtt.MQTTMessage) -> None:
        self._on_message(message.topic, message.payload)

    def start(self, timeout: float = 10.0) -> None:
        self.client.connect(self.host, self.port)
        self.client.loop_start()
        if not self.connected.wait(timeout):
            self.client.loop_stop()
            raise TimeoutError(f"could not connect to the MQTT broker at {self.host}:{self.port}")

    def publish(self, topic: str, payload: bytes, qos: int) -> None:
        self.client.publish(topic, payload, qos=qos)

    def stop(self) -> None:
        self.client.disconnect()
        self.client.loop_stop()


class DevBroker:
    """amqtt broker on its own event-loop thread (local development; use Mosquitto for anything that matters)."""

    def __init__(self, address: str = "127.0.0.1:1883") -> None:
        self.host, self.port = split_address(address, 1883)
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._broker = None
        self._ready = threading.Event()
        self._error: BaseException | None = None

    def start(self, timeout: float = 10.0) -> None:
        from amqtt.broker import Broker  # optional dependency group "broker"

        config = {
            "listeners": {"default": {"type": "tcp", "bind": f"{self.host}:{self.port}"}},
            "plugins": {"amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True}},
        }

        def run() -> None:
            self._loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self._loop)
            try:
                self._broker = Broker(config, loop=self._loop)
                self._loop.run_until_complete(self._broker.start())
            except BaseException as error:  # noqa: BLE001 - reported to the starting thread
                self._error = error
                self._ready.set()
                return
            self._ready.set()
            self._loop.run_forever()

        self._thread = threading.Thread(target=run, name="amqtt-broker", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            raise TimeoutError("broker did not start")
        if self._error is not None:
            raise RuntimeError(f"broker failed to start: {self._error}") from self._error

    def stop(self) -> None:
        if self._loop is None or self._broker is None:
            return
        with contextlib.suppress(Exception):
            asyncio.run_coroutine_threadsafe(self._broker.shutdown(), self._loop).result(timeout=5)
        self._loop.call_soon_threadsafe(self._loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=5)
