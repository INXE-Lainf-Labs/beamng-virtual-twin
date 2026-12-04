"""Conexões WebSocket: envio serializado, registro por sessão e autenticação."""

from __future__ import annotations

import asyncio
import contextlib
import logging
import secrets
from dataclasses import dataclass, field
from typing import Any

from fastapi import WebSocket
from starlette.websockets import WebSocketState

from app.config import Settings
from app.core.clock import Clock
from app.core.session import SessionManager
from app.models.telemetry import SESSION_ID_PATTERN
from app.storage.repository import Repository, to_json

log = logging.getLogger(__name__)

# Códigos de fechamento (RFC 6455 e faixa de aplicação 4000–4999).
CLOSE_POLICY_VIOLATION = 1008
CLOSE_TOO_LARGE = 1009
CLOSE_TRY_AGAIN = 1013
CLOSE_REPLACED = 4001
CLOSE_SERVER_SHUTDOWN = 1001


class ConnectionHandle:
    """Envolve um WebSocket garantindo que apenas uma corrotina envie por vez."""

    def __init__(self, ws: WebSocket, role: str, session_id: str) -> None:
        self.ws = ws
        self.role = role
        self.session_id = session_id
        self._send_lock = asyncio.Lock()
        self.closed = False
        self.sent = 0

    async def send_json(self, data: dict[str, Any]) -> bool:
        if self.closed:
            return False
        async with self._send_lock:
            if self.ws.application_state != WebSocketState.CONNECTED:
                self.closed = True
                return False
            try:
                await self.ws.send_text(to_json(data))
                self.sent += 1
                return True
            except Exception:  # noqa: BLE001 - conexão caiu durante o envio
                self.closed = True
                return False

    async def close(self, code: int, reason: str = "") -> None:
        if self.closed:
            return
        self.closed = True
        with contextlib.suppress(Exception):  # já fechada pelo outro lado
            await self.ws.close(code=code, reason=reason[:120])


@dataclass(slots=True)
class AppState:
    settings: Settings
    clock: Clock
    repo: Repository
    manager: SessionManager
    connections: dict[tuple[str, str], ConnectionHandle] = field(default_factory=dict)
    control_tasks: dict[str, asyncio.Task[None]] = field(default_factory=dict)

    async def register(self, handle: ConnectionHandle) -> bool:
        """Registra a conexão; uma conexão anterior do mesmo papel é substituída."""
        key = (handle.session_id, handle.role)
        old = self.connections.get(key)
        self.connections[key] = handle
        if old is not None and old is not handle:
            log.info("conexão %s da sessão %s substituída por nova conexão", handle.role, handle.session_id)
            await old.close(CLOSE_REPLACED, "substituída por nova conexão")
            return True
        return False

    def is_current(self, handle: ConnectionHandle) -> bool:
        return self.connections.get((handle.session_id, handle.role)) is handle

    def unregister(self, handle: ConnectionHandle) -> bool:
        key = (handle.session_id, handle.role)
        if self.connections.get(key) is handle:
            del self.connections[key]
            return True
        return False


def token_from_headers(authorization: str | None, query_token: str | None) -> str | None:
    if authorization and authorization.lower().startswith("bearer "):
        return authorization[7:].strip()
    return query_token


def is_authorized(settings: Settings, provided: str | None) -> bool:
    if settings.auth_token is None:
        return True
    if not provided:
        return False
    return secrets.compare_digest(provided.encode(), settings.auth_token.get_secret_value().encode())


def valid_session_id(session_id: str) -> bool:
    return bool(SESSION_ID_PATTERN.match(session_id))
