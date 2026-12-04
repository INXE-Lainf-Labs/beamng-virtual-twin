"""Relógio injetável (permite testes determinísticos)."""

from __future__ import annotations

import time
from typing import Protocol


class Clock(Protocol):
    def now_ms(self) -> int:  # pragma: no cover - protocolo
        """Horário de parede do servidor em ms desde a época Unix."""

    def monotonic(self) -> float:  # pragma: no cover - protocolo
        """Relógio monotônico em segundos (para medir durações)."""


class SystemClock:
    def now_ms(self) -> int:
        return time.time_ns() // 1_000_000

    def monotonic(self) -> float:
        return time.perf_counter()


class ManualClock:
    """Relógio controlado manualmente, usado nos testes."""

    def __init__(self, start_ms: int = 1_794_950_000_000) -> None:
        self._now_ms = start_ms

    def now_ms(self) -> int:
        return self._now_ms

    def monotonic(self) -> float:
        return self._now_ms / 1000.0

    def advance(self, ms: int) -> None:
        if ms < 0:
            raise ValueError("o relógio manual não anda para trás")
        self._now_ms += ms

    def set(self, now_ms: int) -> None:
        self._now_ms = now_ms
