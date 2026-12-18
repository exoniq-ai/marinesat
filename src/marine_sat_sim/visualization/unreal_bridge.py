"""Localhost MarineSat → Unreal state bridge. Visualization only.

Python remains the scientific authority. Unreal receives RenderSceneState.
Transport is TCP JSON lines on 127.0.0.1. No cloud. No authentication.
"""
from __future__ import annotations
import json
import socket
import threading
import time
from pathlib import Path
from typing import Any, Callable
from marine_sat_sim.application.render_scene_state import (
    BRIDGE_HOST, BRIDGE_PORT, SCHEMA_VERSION, from_simulation_row,
    to_bridge_message, validate_bridge_message)


class BridgeError(RuntimeError):
    pass


def encode_message(message: dict[str, Any]) -> bytes:
    validate_bridge_message(message)
    return (json.dumps(message, separators=(',', ':')) + '\n').encode('utf-8')


def decode_message(line: bytes | str) -> dict[str, Any]:
    if isinstance(line, bytes):
        text = line.decode('utf-8')
    else:
        text = line
    text = text.strip()
    if not text:
        raise ValueError('empty bridge line')
    try:
        payload = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ValueError(f'malformed JSON: {exc}') from exc
    return validate_bridge_message(payload)


class UnrealStateListener:
    """Test/Unreal-side receiver. Does not interpret physics."""

    def __init__(self, host: str = BRIDGE_HOST, port: int = BRIDGE_PORT):
        self.host = host
        self.port = int(port)
        self.received: list[dict[str, Any]] = []
        self.errors: list[str] = []
        self.connected = 0
        self.disconnected = 0
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.on_message: Callable[[dict[str, Any]], None] | None = None

    def start(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.listen(1)
        self._sock.settimeout(0.2)
        self._stop.clear()
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()
        return self

    def _serve(self):
        while not self._stop.is_set():
            try:
                conn, _addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self.connected += 1
            with conn:
                conn.settimeout(0.2)
                buffer = b''
                while not self._stop.is_set():
                    try:
                        chunk = conn.recv(65536)
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    if not chunk:
                        break
                    buffer += chunk
                    while b'\n' in buffer:
                        line, buffer = buffer.split(b'\n', 1)
                        try:
                            message = decode_message(line)
                        except Exception as exc:
                            self.errors.append(str(exc))
                            continue
                        self.received.append(message)
                        if self.on_message:
                            self.on_message(message)
            self.disconnected += 1

    def wait_count(self, count: int, timeout_s: float = 2.0):
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline and len(self.received) < count:
            time.sleep(0.01)
        return list(self.received)

    def close(self):
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._sock = None


class UnrealStateBridge:
    """MarineSat-side sender. Science continues if Unreal is disconnected."""

    def __init__(self, host: str = BRIDGE_HOST, port: int = BRIDGE_PORT):
        self.host = host
        self.port = int(port)
        self.sequence = 0
        self.sent = 0
        self.dropped = 0
        self.last_error = None
        self._sock: socket.socket | None = None

    def connect(self, timeout_s: float = 0.5):
        self.close()
        sock = socket.create_connection((self.host, self.port), timeout=timeout_s)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock = sock
        self.last_error = None
        return self

    @property
    def connected(self) -> bool:
        return self._sock is not None

    def send_state(self, state: dict[str, Any], **meta: Any) -> dict[str, Any]:
        message = to_bridge_message(state, sequence=self.sequence, **meta)
        self.sequence += 1
        payload = encode_message(message)
        if self._sock is None:
            self.dropped += 1
            self.last_error = 'disconnected'
            return message
        try:
            self._sock.sendall(payload)
            self.sent += 1
            self.last_error = None
        except OSError as exc:
            self.dropped += 1
            self.last_error = str(exc)
            self.close()
        return message

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None


def write_reference_replay(rows, path: Path, **overrides: Any) -> dict[str, Any]:
    """Deterministic JSONL replay. Label: MARINESAT_REFERENCE_REPLAY. Not validation."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    messages = []
    with path.open('w', encoding='utf-8', newline='\n') as fh:
        for i, row in enumerate(rows):
            state = from_simulation_row(dict(row), **overrides)
            message = to_bridge_message(state, sequence=i, replay='MARINESAT_REFERENCE_REPLAY')
            fh.write(json.dumps(message, separators=(',', ':')) + '\n')
            messages.append(message)
    return dict(path=str(path), count=len(messages), schema_version=SCHEMA_VERSION,
                label='MARINESAT_REFERENCE_REPLAY')


def replay_to_bridge(rows, bridge: UnrealStateBridge, **overrides: Any) -> dict[str, Any]:
    sent = []
    for i, row in enumerate(rows):
        state = from_simulation_row(dict(row), **overrides)
        sent.append(bridge.send_state(state, replay='MARINESAT_REFERENCE_REPLAY'))
    return dict(attempted=len(rows), sent=bridge.sent, dropped=bridge.dropped,
                connected=bridge.connected, last_error=bridge.last_error)
