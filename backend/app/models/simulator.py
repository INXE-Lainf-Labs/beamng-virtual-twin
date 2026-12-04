"""Contratos de mensagens entre backend e cliente BeamNGpy (proposta §9).

``ControlCommand`` e ``VirtualTelemetry`` seguem exatamente os exemplos de
§9.1 e §9.2. As mensagens ``connection_ack``, ``status``, ``error``,
``time_sync_request`` e ``time_sync_response`` atendem aos requisitos de
"confirmação de conexão", "sincronização e status" (§9 e §9.4), cujo formato
não foi definido na proposta: são **propostas do backend, pendentes de
confirmação da equipe**. Todas são opcionais para o cliente: ele pode
ignorá-las sem prejuízo do fluxo principal (comandos/telemetria).
"""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, StrictInt

_CFG = ConfigDict(allow_inf_nan=False, extra="ignore")


class ControlValues(BaseModel):
    """Controles no formato esperado por ``Vehicle.control()`` do BeamNGpy.

    ``steering`` ∈ [-1, 1]; ``throttle`` e ``brake`` ∈ [0, 1].
    """

    model_config = _CFG

    steering: float = Field(ge=-1.0, le=1.0)
    throttle: float = Field(ge=0.0, le=1.0)
    brake: float = Field(ge=0.0, le=1.0)


class ControlCommand(BaseModel):
    model_config = _CFG

    type: Literal["control_command"] = "control_command"
    session_id: str
    sequence: StrictInt = Field(ge=0)
    reference_timestamp: StrictInt
    valid_until: StrictInt
    simulation_dt: float = Field(gt=0)
    control: ControlValues


class Position3(BaseModel):
    model_config = _CFG
    x: float
    y: float
    z: float = 0.0


class Orientation3(BaseModel):
    model_config = _CFG
    yaw: float
    pitch: float = 0.0
    roll: float = 0.0


class Velocity3(BaseModel):
    model_config = _CFG
    x: float
    y: float
    z: float = 0.0


class Acceleration2(BaseModel):
    model_config = _CFG
    longitudinal: float
    lateral: float


class VirtualVehicleState(BaseModel):
    model_config = _CFG
    position: Position3
    orientation: Orientation3
    velocity: Velocity3
    acceleration: Acceleration2 | None = None
    yaw_rate: float | None = None


class AppliedControls(BaseModel):
    model_config = _CFG
    steering: float = Field(ge=-1.0, le=1.0)
    throttle: float = Field(ge=0.0, le=1.0)
    brake: float = Field(ge=0.0, le=1.0)


class VirtualTelemetry(BaseModel):
    model_config = _CFG

    type: Literal["virtual_telemetry"]
    session_id: str
    sequence: StrictInt = Field(ge=0)
    simulation_time: float = Field(ge=0.0)
    wall_time: StrictInt = Field(gt=0)
    vehicle_state: VirtualVehicleState
    controls_applied: AppliedControls | None = None


# ----------------------------------------------------- mensagens propostas


class ConnectionAck(BaseModel):
    type: Literal["connection_ack"] = "connection_ack"
    session_id: str
    role: Literal["vehicle", "simulator"]
    server_time: int
    resumed: bool
    protocol_version: str = "2.0"


class StatusMessage(BaseModel):
    type: Literal["status"] = "status"
    session_id: str
    server_time: int
    state: str
    details: dict[str, object] = Field(default_factory=dict)


class ErrorMessage(BaseModel):
    type: Literal["error"] = "error"
    session_id: str | None = None
    server_time: int
    code: str
    detail: str


class TimeSyncRequest(BaseModel):
    """Pedido de sincronização de relógio (estilo NTP).

    Pode ser enviado pelo servidor ou pelo cliente. Quem recebe responde com
    ``time_sync_response`` contendo ``t0`` (eco), ``t1`` (recepção) e ``t2``
    (envio), todos em ms no próprio relógio.
    """

    model_config = _CFG
    type: Literal["time_sync_request"] = "time_sync_request"
    session_id: str | None = None
    t0: StrictInt


class TimeSyncResponse(BaseModel):
    model_config = _CFG
    type: Literal["time_sync_response"] = "time_sync_response"
    session_id: str | None = None
    t0: StrictInt
    t1: StrictInt
    t2: StrictInt
