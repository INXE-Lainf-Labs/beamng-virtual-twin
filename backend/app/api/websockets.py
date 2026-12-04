"""Endpoints WebSocket ``/ws/vehicle/{session_id}`` e ``/ws/simulator/{session_id}``."""

from __future__ import annotations

import asyncio
import logging
from typing import Any

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from app.api.connection import (
    CLOSE_POLICY_VIOLATION,
    CLOSE_TOO_LARGE,
    CLOSE_TRY_AGAIN,
    AppState,
    ConnectionHandle,
    is_authorized,
    token_from_headers,
    valid_session_id,
)
from app.control.commands import is_command_valid
from app.core.session import HandleResult, Session, SessionLimitError
from app.ingestion.parser import MessageError, decode_json_object
from app.models.simulator import ErrorMessage

log = logging.getLogger(__name__)
router = APIRouter()

# Pacotes inválidos tolerados em sequência antes de encerrar a conexão.
MAX_CONSECUTIVE_DECODE_ERRORS = 50


def _state(ws: WebSocket) -> AppState:
    return ws.app.state.bvt


async def _open(ws: WebSocket, session_id: str, role: str) -> tuple[AppState, Session, ConnectionHandle] | None:
    st = _state(ws)
    token = token_from_headers(ws.headers.get("authorization"), ws.query_params.get("token"))
    if not is_authorized(st.settings, token):
        await ws.close(code=CLOSE_POLICY_VIOLATION, reason="não autorizado")
        return None
    if not valid_session_id(session_id):
        await ws.close(code=CLOSE_POLICY_VIOLATION, reason="session_id inválido")
        return None
    try:
        session = st.manager.get_or_create(session_id)
    except SessionLimitError as exc:
        await ws.close(code=CLOSE_TRY_AGAIN, reason=str(exc))
        return None
    # Marca atividade antes de qualquer ``await`` para que a manutenção não
    # encerre uma sessão ociosa que está sendo retomada neste momento.
    session.touch()
    await ws.accept()
    handle = ConnectionHandle(ws, role, session_id)
    await st.register(handle)
    return st, session, handle


async def _receive(ws: WebSocket, max_bytes: int) -> dict[str, Any]:
    msg = await ws.receive()
    if msg["type"] == "websocket.disconnect":
        raise WebSocketDisconnect(msg.get("code", 1000))
    payload = msg.get("text")
    if payload is None:
        payload = msg.get("bytes") or b""
    return decode_json_object(payload, max_bytes)


async def _send_result(handle: ConnectionHandle, result: HandleResult, send_errors: bool) -> None:
    for reply in result.replies:
        await handle.send_json(reply)
    if send_errors and result.error is not None:
        await handle.send_json(result.error.model_dump())


async def _message_loop(ws: WebSocket, st: AppState, session: Session, handle: ConnectionHandle) -> str:
    role = handle.role
    send_errors = role == "simulator" or st.settings.vehicle_send_feedback
    consecutive_errors = 0
    while True:
        try:
            data = await _receive(ws, st.settings.max_message_bytes)
        except MessageError as exc:
            consecutive_errors += 1
            session.metrics.incr(f"{role}_undecodable_messages")
            session.event(role, "undecodable_message", {"code": exc.code, "detail": exc.detail}, logging.WARNING)
            if exc.code == "message_too_large":
                await handle.close(CLOSE_TOO_LARGE, "mensagem excede o limite")
                return "message_too_large"
            if send_errors:
                await handle.send_json(ErrorMessage(session_id=session.id, server_time=st.clock.now_ms(),
                                                    code=exc.code, detail=exc.detail).model_dump())
            if consecutive_errors >= MAX_CONSECUTIVE_DECODE_ERRORS:
                await handle.close(CLOSE_POLICY_VIOLATION, "excesso de mensagens inválidas")
                return "too_many_invalid_messages"
            continue
        consecutive_errors = 0
        if role == "vehicle":
            result = session.handle_vehicle_message(data)
        else:
            result = session.handle_simulator_message(data)
        await _send_result(handle, result, send_errors)


@router.websocket("/ws/vehicle/{session_id}")
async def vehicle_ws(ws: WebSocket, session_id: str) -> None:
    opened = await _open(ws, session_id, "vehicle")
    if opened is None:
        return
    st, session, handle = opened
    ack = session.on_connect("vehicle")
    if st.settings.vehicle_send_feedback:
        await handle.send_json(ack.model_dump())
    reason = "client_disconnected"
    try:
        reason = await _message_loop(ws, st, session, handle)
    except WebSocketDisconnect as exc:
        reason = f"client_disconnected:{exc.code}"
    except Exception:  # noqa: BLE001
        log.exception("erro inesperado na conexão do veículo (sessão %s)", session_id)
        reason = "internal_error"
        await handle.close(1011, "erro interno")
    finally:
        if st.unregister(handle):
            session.on_disconnect("vehicle", reason)


async def control_loop(st: AppState, session: Session, handle: ConnectionHandle) -> None:
    """Laço periódico de controle (fase 7) enquanto o simulador estiver conectado."""
    period = st.settings.control_period_s
    sync_every = st.settings.sim_time_sync_interval_s
    loop = asyncio.get_running_loop()
    next_tick = loop.time()
    next_sync = loop.time()
    while not handle.closed:
        try:
            if sync_every > 0 and loop.time() >= next_sync:
                await handle.send_json(session.make_time_sync_request())
                next_sync = loop.time() + sync_every
            decision = session.control_tick()
            if decision is not None and decision.command is not None:
                now = st.clock.now_ms()
                if is_command_valid(decision.command, now):
                    if await handle.send_json(decision.command.model_dump()):
                        session.record_command_sent(decision, now)
                else:
                    session.metrics.incr("commands_expired_before_send")
        except Exception:  # noqa: BLE001 - o laço de controle não pode morrer silenciosamente
            log.exception("erro no ciclo de controle (sessão %s)", session.id)
            session.metrics.incr("control_loop_errors")
        next_tick += period
        delay = next_tick - loop.time()
        if delay < -period:  # atrasou mais de um período: realinha sem "rajada" de ciclos
            session.metrics.incr("control_overruns")
            next_tick = loop.time()
            delay = 0.0
        await asyncio.sleep(max(0.0, delay))


@router.websocket("/ws/simulator/{session_id}")
async def simulator_ws(ws: WebSocket, session_id: str) -> None:
    opened = await _open(ws, session_id, "simulator")
    if opened is None:
        return
    st, session, handle = opened
    ack = session.on_connect("simulator")
    await handle.send_json(ack.model_dump())
    old_task = st.control_tasks.pop(session_id, None)
    if old_task is not None:
        old_task.cancel()
    task = asyncio.create_task(control_loop(st, session, handle), name=f"control-{session_id}")
    st.control_tasks[session_id] = task
    reason = "client_disconnected"
    try:
        reason = await _message_loop(ws, st, session, handle)
    except WebSocketDisconnect as exc:
        reason = f"client_disconnected:{exc.code}"
    except Exception:  # noqa: BLE001
        log.exception("erro inesperado na conexão do simulador (sessão %s)", session_id)
        reason = "internal_error"
        await handle.close(1011, "erro interno")
    finally:
        handle.closed = True
        task.cancel()
        if st.control_tasks.get(session_id) is task:
            del st.control_tasks[session_id]
        if st.unregister(handle):
            session.on_disconnect("simulator", reason)
