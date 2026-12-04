"""Decodificação e validação das mensagens recebidas pelos WebSockets."""

from __future__ import annotations

import json
import statistics
from dataclasses import dataclass, field
from typing import Any

from pydantic import BaseModel, ValidationError

from app.models.telemetry import GpsReading, ImuReading, ObdReading, TelemetryEnvelope


class MessageError(ValueError):
    """Erro de validação de uma mensagem inteira (pacote rejeitado)."""

    def __init__(self, code: str, detail: str) -> None:
        super().__init__(f"{code}: {detail}")
        self.code = code
        self.detail = detail


def _reject_constant(name: str) -> Any:
    raise ValueError(f"valor não finito não permitido: {name}")


def decode_json_object(text: str | bytes, max_bytes: int) -> dict[str, Any]:
    """Decodifica JSON garantindo tamanho máximo, objeto na raiz e ausência de NaN/Infinity."""
    size = len(text.encode("utf-8")) if isinstance(text, str) else len(text)
    if size > max_bytes:
        raise MessageError("message_too_large", f"{size} bytes > limite de {max_bytes}")
    try:
        data = json.loads(text, parse_constant=_reject_constant)
    except (ValueError, UnicodeDecodeError) as exc:
        raise MessageError("invalid_json", str(exc)[:200]) from exc
    if not isinstance(data, dict):
        raise MessageError("invalid_json", "a raiz da mensagem deve ser um objeto JSON")
    return data


def format_validation_error(exc: ValidationError) -> str:
    parts = []
    for err in exc.errors()[:5]:
        loc = ".".join(str(p) for p in err.get("loc", ()))
        parts.append(f"{loc}: {err.get('msg')}")
    return "; ".join(parts)


@dataclass(slots=True)
class ParsedVehiclePacket:
    session_id: str
    vehicle_id: str
    sequence: int
    raw: dict[str, Any]
    gps: GpsReading | None = None
    imu: ImuReading | None = None
    obd: ObdReading | None = None
    sensor_errors: dict[str, str] = field(default_factory=dict)

    @property
    def sensors_present(self) -> list[str]:
        return [n for n in ("gps", "imu", "obd") if getattr(self, n) is not None]


_SENSOR_MODELS: dict[str, type[BaseModel]] = {"gps": GpsReading, "imu": ImuReading, "obd": ObdReading}


def parse_vehicle_packet(
    data: dict[str, Any],
    expected_session_id: str,
    min_valid_timestamp_ms: int,
    max_intra_packet_spread_ms: int,
) -> ParsedVehiclePacket:
    """Valida o envelope e, separadamente, cada bloco de sensor.

    Envelope inválido ⇒ ``MessageError`` (pacote rejeitado). Bloco de sensor
    inválido ⇒ o bloco é descartado e o erro é registrado em
    ``sensor_errors``; os demais sensores do pacote continuam válidos.
    """
    try:
        env = TelemetryEnvelope.model_validate(data)
    except ValidationError as exc:
        raise MessageError("invalid_packet", format_validation_error(exc)) from exc
    if env.session_id != expected_session_id:
        raise MessageError("session_mismatch", f"session_id '{env.session_id}' difere da sessão da conexão")

    packet = ParsedVehiclePacket(env.session_id, env.vehicle_id, env.sequence, data)
    for name, model in _SENSOR_MODELS.items():
        block = getattr(env, name)
        if block is None:
            continue
        try:
            reading = model.model_validate(block)
        except ValidationError as exc:
            packet.sensor_errors[name] = format_validation_error(exc)
            continue
        if reading.timestamp < min_valid_timestamp_ms:  # type: ignore[attr-defined]
            packet.sensor_errors[name] = "timestamp anterior ao mínimo válido"
            continue
        setattr(packet, name, reading)

    present = {n: getattr(packet, n).timestamp for n in packet.sensors_present}
    if len(present) >= 2:
        median = statistics.median(present.values())
        for name, ts in present.items():
            if abs(ts - median) > max_intra_packet_spread_ms:
                packet.sensor_errors[name] = (
                    f"timestamp inconsistente com os demais sensores do pacote (|Δ|={abs(ts - median):.0f} ms)"
                )
                setattr(packet, name, None)
    return packet
