"""Indicadores de desempenho da sessão (proposta §11.2)."""

from __future__ import annotations

import math
from collections import deque


class RunningStat:
    """Estatísticas incrementais com memória limitada (percentis sobre as últimas N amostras)."""

    def __init__(self, window: int = 2000) -> None:
        self.count = 0
        self._sum = 0.0
        self._sum_sq = 0.0
        self.max_abs = 0.0
        self.last: float | None = None
        self._recent: deque[float] = deque(maxlen=window)

    def add(self, value: float | None) -> None:
        if value is None or not math.isfinite(value):
            return
        self.count += 1
        self._sum += value
        self._sum_sq += value * value
        self.max_abs = max(self.max_abs, abs(value))
        self.last = value
        self._recent.append(value)

    @property
    def mean(self) -> float | None:
        return self._sum / self.count if self.count else None

    @property
    def rms(self) -> float | None:
        return math.sqrt(self._sum_sq / self.count) if self.count else None

    def percentile(self, q: float) -> float | None:
        if not self._recent:
            return None
        data = sorted(abs(v) for v in self._recent)
        k = (len(data) - 1) * q
        lo, hi = math.floor(k), math.ceil(k)
        return data[lo] + (data[hi] - data[lo]) * (k - lo)

    def snapshot(self) -> dict[str, float | int | None]:
        def r(v: float | None) -> float | None:
            return None if v is None else round(v, 6)

        return {
            "count": self.count,
            "mean": r(self.mean),
            "rms": r(self.rms),
            "max_abs": r(self.max_abs) if self.count else None,
            "p95_abs": r(self.percentile(0.95)),
            "last": r(self.last),
        }


INDICATORS = (
    "position_error_m",
    "heading_error_rad",
    "speed_error_mps",
    "longitudinal_accel_error_mps2",
    "lateral_accel_error_mps2",
    "yaw_rate_error_rad_s",
    "vehicle_apparent_delay_ms",
    "vehicle_relative_latency_ms",
    "vehicle_latency_ms",
    "simulator_apparent_delay_ms",
    "simulator_latency_ms",
    "reference_age_ms",
    "backend_processing_ms",
    "control_cycle_ms",
    "simulation_step_s",
    "real_time_factor",
)


class SessionMetrics:
    def __init__(self) -> None:
        self.stats = {name: RunningStat() for name in INDICATORS}
        self.counters: dict[str, int] = {}

    def add(self, name: str, value: float | None) -> None:
        self.stats[name].add(value)

    def incr(self, name: str, amount: int = 1) -> None:
        self.counters[name] = self.counters.get(name, 0) + amount

    def snapshot(self) -> dict[str, object]:
        return {"indicators": {k: v.snapshot() for k, v in self.stats.items()}, "counters": dict(self.counters)}
