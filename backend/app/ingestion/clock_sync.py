"""Estimativa de offset de relógio e de latência entre dispositivos.

A diferença ``d = t_recepção_servidor − t_envio_remoto`` mistura o offset entre
os relógios e a latência de rede. Sem sincronização explícita **não** é
possível separá-los; por isso o estimador expõe duas grandezas distintas:

* ``apparent_delay_ms``: ``d`` bruto. Só é latência real se os relógios
  estiverem sincronizados (ex.: NTP em ambos os dispositivos).
* ``relative_latency_ms``: ``d − min(d)`` em uma janela deslizante; é uma cota
  inferior da latência adicional (jitter), independente do offset.

Se uma troca ``time_sync_request``/``time_sync_response`` (estilo NTP) for
realizada, o offset é estimado de forma explícita e ``latency_ms`` passa a
ser ``d − offset`` (``synchronized=True``).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class LatencySample:
    apparent_delay_ms: float
    relative_latency_ms: float
    latency_ms: float | None
    synchronized: bool


class ClockOffsetEstimator:
    def __init__(self, window: int = 200) -> None:
        self._delays: deque[float] = deque(maxlen=window)
        self._sync_offset_ms: float | None = None  # local − remoto
        self._best_rtt_ms: float | None = None
        self.sync_samples = 0

    @property
    def synchronized(self) -> bool:
        return self._sync_offset_ms is not None

    @property
    def offset_ms(self) -> float | None:
        """Melhor estimativa de (relógio local − relógio remoto), em ms."""
        if self._sync_offset_ms is not None:
            return self._sync_offset_ms
        if self._delays:
            return min(self._delays)
        return None

    def observe(self, remote_ms: float, local_ms: float) -> LatencySample:
        d = float(local_ms - remote_ms)
        self._delays.append(d)
        floor = min(self._delays)
        latency = d - self._sync_offset_ms if self._sync_offset_ms is not None else None
        return LatencySample(d, d - floor, latency, self.synchronized)

    def add_ntp_sample(self, t0: float, t1: float, t2: float, t3: float) -> tuple[float, float]:
        """Registra uma troca NTP iniciada localmente.

        t0/t3: envio/recepção locais; t1/t2: recepção/envio remotos.
        Retorna ``(offset_local_menos_remoto_ms, rtt_ms)``.
        """
        rtt = (t3 - t0) - (t2 - t1)
        if rtt < 0:
            raise ValueError("RTT negativo: timestamps inconsistentes")
        offset = -(((t1 - t0) + (t2 - t3)) / 2.0)
        self.sync_samples += 1
        # Amostras com menor RTT são mais confiáveis (menos assimetria).
        if self._best_rtt_ms is None or rtt <= self._best_rtt_ms * 1.5:
            if self._sync_offset_ms is None:
                self._sync_offset_ms = offset
            else:
                self._sync_offset_ms += 0.2 * (offset - self._sync_offset_ms)
            if self._best_rtt_ms is None or rtt < self._best_rtt_ms:
                self._best_rtt_ms = rtt
        return offset, rtt

    def remote_to_local(self, remote_ms: float) -> float | None:
        off = self.offset_ms
        return None if off is None else remote_ms + off

    def local_to_remote(self, local_ms: float) -> float | None:
        off = self.offset_ms
        return None if off is None else local_ms - off

    def reset(self) -> None:
        self._delays.clear()
