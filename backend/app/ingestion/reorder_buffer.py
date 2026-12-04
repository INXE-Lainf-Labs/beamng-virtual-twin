"""Buffer de reordenação temporal das leituras de sensores.

As leituras de GPS, IMU e OBD chegam com frequências diferentes e podem sair
de ordem (pacotes atrasados, reenvio). O buffer guarda cada leitura por uma
janela ``window_s`` (no relógio de aquisição) e a libera em ordem crescente de
timestamp. Uma leitura cujo timestamp é anterior ao último instante já
liberado é classificada como **atrasada** e não volta ao estimador (que não
"retrocede" no tempo), mas continua registrada na persistência.

Leituras repetidas (mesmo sensor e mesmo timestamp, como acontece quando o app
reenvia o último GPS em vários pacotes) são descartadas como duplicadas.
"""

from __future__ import annotations

import heapq
import itertools
from collections import deque
from enum import StrEnum

from app.models.state import Measurement, SensorKind


class BufferResult(StrEnum):
    ACCEPTED = "accepted"
    DUPLICATE = "duplicate"
    LATE = "late"
    OVERFLOW = "overflow"


class ReorderBuffer:
    def __init__(self, window_s: float, max_items: int = 2000, dedup_window: int = 512) -> None:
        if window_s < 0:
            raise ValueError("window_s deve ser >= 0")
        self.window_s = window_s
        self.max_items = max_items
        self._heap: list[tuple[float, int, Measurement]] = []
        self._counter = itertools.count()
        self._newest_t: float | None = None
        self.released_until: float | None = None
        self._recent: dict[SensorKind, deque[int]] = {k: deque(maxlen=dedup_window) for k in SensorKind}
        self._recent_set: dict[SensorKind, set[int]] = {k: set() for k in SensorKind}
        self.late = 0
        self.duplicates = 0
        self.overflow = 0

    def __len__(self) -> int:
        return len(self._heap)

    def _is_duplicate(self, m: Measurement) -> bool:
        return m.t_ms in self._recent_set[m.kind]

    def _remember(self, m: Measurement) -> None:
        dq, st = self._recent[m.kind], self._recent_set[m.kind]
        if len(dq) == dq.maxlen:
            st.discard(dq[0])
        dq.append(m.t_ms)
        st.add(m.t_ms)

    def push(self, m: Measurement) -> BufferResult:
        if self._is_duplicate(m):
            self.duplicates += 1
            return BufferResult.DUPLICATE
        if self.released_until is not None and m.t < self.released_until:
            self.late += 1
            self._remember(m)
            return BufferResult.LATE
        if len(self._heap) >= self.max_items:
            self.overflow += 1
            return BufferResult.OVERFLOW
        self._remember(m)
        heapq.heappush(self._heap, (m.t, next(self._counter), m))
        if self._newest_t is None or m.t > self._newest_t:
            self._newest_t = m.t
        return BufferResult.ACCEPTED

    def pop_ready(self) -> list[Measurement]:
        """Libera, em ordem, as leituras mais antigas que ``newest − window``."""
        if self._newest_t is None:
            return []
        return self._pop_until(self._newest_t - self.window_s)

    def flush(self) -> list[Measurement]:
        """Libera todas as leituras (ex.: na desconexão)."""
        return self._pop_until(float("inf"))

    def _pop_until(self, horizon: float) -> list[Measurement]:
        out: list[Measurement] = []
        while self._heap and self._heap[0][0] <= horizon:
            t, _, m = heapq.heappop(self._heap)
            out.append(m)
            self.released_until = t if self.released_until is None else max(self.released_until, t)
        return out

    def reset(self) -> None:
        self._heap.clear()
        self._newest_t = None
        self.released_until = None
        for k in SensorKind:
            self._recent[k].clear()
            self._recent_set[k].clear()
