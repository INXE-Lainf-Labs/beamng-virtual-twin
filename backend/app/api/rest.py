"""API REST de diagnóstico e calibração (complementar aos WebSockets)."""

from __future__ import annotations

import math

import numpy as np
from fastapi import APIRouter, Depends, HTTPException, Query, Request
from pydantic import BaseModel, ConfigDict, Field, model_validator

from app import __version__
from app.api.connection import AppState, is_authorized, token_from_headers
from app.core.session import Session
from app.processing.imu import ImuCalibration, rotation_from_rpy


def _state(request: Request) -> AppState:
    return request.app.state.bvt


def require_auth(request: Request) -> None:
    st = _state(request)
    token = token_from_headers(request.headers.get("authorization"), request.query_params.get("token"))
    if not is_authorized(st.settings, token):
        raise HTTPException(status_code=401, detail="não autorizado")


router = APIRouter(prefix="/api", dependencies=[Depends(require_auth)])
health_router = APIRouter()


@health_router.get("/health")
def health(request: Request) -> dict[str, object]:
    st = _state(request)
    return {"status": "ok", "version": __version__, "sessions": len(st.manager.sessions),
            "storage": st.repo.stats(), "server_time": st.clock.now_ms()}


def _session(request: Request, session_id: str) -> Session:
    sess = _state(request).manager.get(session_id)
    if sess is None:
        raise HTTPException(status_code=404, detail="sessão não encontrada")
    return sess


@router.get("/sessions")
def list_sessions(request: Request) -> list[dict[str, object]]:
    return [
        {"session_id": s.id, "vehicle_id": s.vehicle_id, "vehicle_connected": s.vehicle_connected,
         "simulator_connected": s.simulator_connected, "last_activity_ms": s.last_activity_ms}
        for s in _state(request).manager.sessions.values()
    ]


@router.get("/sessions/{session_id}")
def session_status(request: Request, session_id: str) -> dict[str, object]:
    return _session(request, session_id).status()


@router.get("/sessions/{session_id}/metrics")
def session_metrics(request: Request, session_id: str) -> dict[str, object]:
    return _session(request, session_id).metrics_report()


@router.get("/sessions/{session_id}/trajectory")
def session_trajectory(request: Request, session_id: str, limit: int = Query(500, ge=1, le=20_000)) -> dict[str, object]:
    sess = _session(request, session_id)
    pts = sess.pipeline.trajectory.tail(limit)
    return {"session_id": session_id, "frame": "ENU", "count": len(pts), "points": [p.as_dict() for p in pts]}


class CalibrationRequest(BaseModel):
    """Calibração da IMU: rotação aparelho→veículo e offsets (referencial do aparelho)."""

    model_config = ConfigDict(allow_inf_nan=False, extra="forbid")

    rotation: list[list[float]] | None = None
    roll_deg: float | None = None
    pitch_deg: float | None = None
    yaw_deg: float | None = None
    gyro_bias: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0], min_length=3, max_length=3)
    accel_bias: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0], min_length=3, max_length=3)

    @model_validator(mode="after")
    def _one_rotation(self) -> "CalibrationRequest":
        has_rpy = any(v is not None for v in (self.roll_deg, self.pitch_deg, self.yaw_deg))
        if self.rotation is not None and has_rpy:
            raise ValueError("informe 'rotation' ou roll/pitch/yaw, não ambos")
        return self


@router.put("/sessions/{session_id}/calibration")
def set_calibration(request: Request, session_id: str, body: CalibrationRequest) -> dict[str, object]:
    sess = _session(request, session_id)
    if body.rotation is not None:
        rot = np.asarray(body.rotation, dtype=float)
        if rot.shape != (3, 3):
            raise HTTPException(status_code=422, detail="rotation deve ser 3x3")
    else:
        rot = rotation_from_rpy(*(math.radians(v or 0.0) for v in (body.roll_deg, body.pitch_deg, body.yaw_deg)))
    try:
        cal = ImuCalibration(rot, np.asarray(body.gyro_bias), np.asarray(body.accel_bias), source="api",
                             leveled=True)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    sess.set_calibration(cal)
    return cal.as_dict()


@router.get("/config")
def public_config(request: Request) -> dict[str, object]:
    return _state(request).settings.public_dict()
