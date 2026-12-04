"""Monitoramento da disponibilidade e da taxa de cada sensor."""

from __future__ import annotations

from dataclasses import dataclass, field

from app.models.state import SensorKind


@dataclass(slots=True)
class SensorStats:
    timeout_ms: int
    received: int = 0
    accepted: int = 0
    invalid: int = 0
    duplicates: int = 0
    late: int = 0
    last_timestamp_ms: int | None = None
    last_received_server_ms: int | None = None
    mean_interval_ms: float | None = None
    last_error: str | None = None

    def status(self, now_server_ms: int) -> str:
        if self.last_received_server_ms is None:
            return "never_seen"
        age = now_server_ms - self.last_received_server_ms
        return "ok" if age <= self.timeout_ms else "stale"


@dataclass(slots=True)
class SensorHealthMonitor:
    gps_timeout_ms: int
    imu_timeout_ms: int
    obd_timeout_ms: int
    sensors: dict[SensorKind, SensorStats] = field(init=False)

    def __post_init__(self) -> None:
        self.sensors = {
            SensorKind.GPS: SensorStats(self.gps_timeout_ms),
            SensorKind.IMU: SensorStats(self.imu_timeout_ms),
            SensorKind.OBD: SensorStats(self.obd_timeout_ms),
        }

    def record_reading(self, kind: SensorKind, timestamp_ms: int, server_ms: int) -> None:
        s = self.sensors[kind]
        s.received += 1
        if s.last_timestamp_ms is not None and timestamp_ms > s.last_timestamp_ms:
            interval = float(timestamp_ms - s.last_timestamp_ms)
            s.mean_interval_ms = interval if s.mean_interval_ms is None else 0.9 * s.mean_interval_ms + 0.1 * interval
        if s.last_timestamp_ms is None or timestamp_ms > s.last_timestamp_ms:
            s.last_timestamp_ms = timestamp_ms
        s.last_received_server_ms = server_ms

    def record_accepted(self, kind: SensorKind) -> None:
        self.sensors[kind].accepted += 1

    def record_invalid(self, kind: SensorKind, error: str) -> None:
        s = self.sensors[kind]
        s.invalid += 1
        s.last_error = error[:300]

    def record_duplicate(self, kind: SensorKind) -> None:
        self.sensors[kind].duplicates += 1

    def record_late(self, kind: SensorKind) -> None:
        self.sensors[kind].late += 1

    def is_available(self, kind: SensorKind, now_server_ms: int) -> bool:
        return self.sensors[kind].status(now_server_ms) == "ok"

    def snapshot(self, now_server_ms: int) -> dict[str, dict[str, object]]:
        out: dict[str, dict[str, object]] = {}
        for kind, s in self.sensors.items():
            rate = 1000.0 / s.mean_interval_ms if s.mean_interval_ms else None
            out[kind.value] = {
                "status": s.status(now_server_ms),
                "received": s.received,
                "accepted": s.accepted,
                "invalid": s.invalid,
                "duplicates": s.duplicates,
                "late": s.late,
                "rate_hz": round(rate, 2) if rate else None,
                "last_timestamp_ms": s.last_timestamp_ms,
                "last_error": s.last_error,
            }
        return out
