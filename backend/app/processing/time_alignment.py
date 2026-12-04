"""Sincronização temporal: interpolação e controle de idade (proposta §5.3).

Cada sinal é mantido em uma série temporal limitada, ordenada pelo timestamp
de **aquisição** (não pelo horário de chegada). ``value_at`` devolve:

* valor **interpolado** linearmente, se ``t`` estiver entre duas amostras cujo
  intervalo não excede ``max_gap_s`` (evita interpolar através de falhas);
* valor **retido** (última amostra), se ``t`` for posterior à última amostra e
  a idade for ≤ ``max_age_s``;
* ``None`` (dado ausente) caso contrário.
"""

from __future__ import annotations

import bisect
from collections import deque
from dataclasses import dataclass
from enum import StrEnum


class SampleQuality(StrEnum):
    EXACT = "exact"
    INTERPOLATED = "interpolated"
    HELD = "held"
    MISSING = "missing"


@dataclass(frozen=True, slots=True)
class AlignedValue:
    value: float | None
    quality: SampleQuality
    age_s: float | None


class TimeSeries:
    def __init__(self, max_len: int = 512) -> None:
        self._t: deque[float] = deque(maxlen=max_len)
        self._v: deque[float] = deque(maxlen=max_len)

    def __len__(self) -> int:
        return len(self._t)

    @property
    def last_t(self) -> float | None:
        return self._t[-1] if self._t else None

    def add(self, t: float, value: float) -> bool:
        """Adiciona uma amostra; amostras fora de ordem são inseridas na posição correta."""
        if self._t and t <= self._t[-1]:
            if t == self._t[-1]:
                return False
            ts = list(self._t)
            i = bisect.bisect_left(ts, t)
            if i < len(ts) and ts[i] == t:
                return False
            vs = list(self._v)
            ts.insert(i, t)
            vs.insert(i, value)
            self._t.clear()
            self._v.clear()
            self._t.extend(ts[-self._t.maxlen :] if self._t.maxlen else ts)
            self._v.extend(vs[-self._v.maxlen :] if self._v.maxlen else vs)
            return True
        self._t.append(t)
        self._v.append(value)
        return True

    def value_at(self, t: float, max_gap_s: float, max_age_s: float) -> AlignedValue:
        if not self._t:
            return AlignedValue(None, SampleQuality.MISSING, None)
        ts = self._t
        if t >= ts[-1]:
            age = t - ts[-1]
            if age == 0.0:
                return AlignedValue(self._v[-1], SampleQuality.EXACT, 0.0)
            if age <= max_age_s:
                return AlignedValue(self._v[-1], SampleQuality.HELD, age)
            return AlignedValue(None, SampleQuality.MISSING, age)
        if t < ts[0]:
            return AlignedValue(None, SampleQuality.MISSING, None)
        i = bisect.bisect_right(ts, t)  # ts[i-1] <= t < ts[i]
        t0, t1 = ts[i - 1], ts[i]
        v0, v1 = self._v[i - 1], self._v[i]
        if t == t0:
            return AlignedValue(v0, SampleQuality.EXACT, 0.0)
        if t1 - t0 > max_gap_s:
            age = t - t0
            if age <= max_age_s:
                return AlignedValue(v0, SampleQuality.HELD, age)
            return AlignedValue(None, SampleQuality.MISSING, age)
        w = (t - t0) / (t1 - t0)
        return AlignedValue(v0 + w * (v1 - v0), SampleQuality.INTERPOLATED, min(t - t0, t1 - t))


class SensorAligner:
    """Alinha as séries de GPS, IMU e OBD em um mesmo instante de referência."""

    SIGNALS = ("gps_east", "gps_north", "gps_speed", "imu_ax", "imu_ay", "imu_wz", "obd_speed")

    def __init__(self, max_gap_s: dict[str, float], max_age_s: dict[str, float], max_len: int = 512) -> None:
        self.series = {name: TimeSeries(max_len) for name in self.SIGNALS}
        self.max_gap_s = max_gap_s
        self.max_age_s = max_age_s

    def add(self, name: str, t: float, value: float | None) -> None:
        if value is not None:
            self.series[name].add(t, value)

    def align(self, t_ref: float) -> dict[str, AlignedValue]:
        out = {}
        for name, series in self.series.items():
            group = name.split("_", 1)[0]
            out[name] = series.value_at(t_ref, self.max_gap_s[group], self.max_age_s[group])
        return out
