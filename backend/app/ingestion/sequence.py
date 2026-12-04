"""Controle de sequência: duplicados, perdidos, fora de ordem e reinícios."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import StrEnum


class SequenceStatus(StrEnum):
    FIRST = "first"
    IN_ORDER = "in_order"
    GAP = "gap"
    DUPLICATE = "duplicate"
    OUT_OF_ORDER = "out_of_order"
    TOO_OLD = "too_old"
    RESET = "reset"


@dataclass(frozen=True, slots=True)
class SequenceResult:
    status: SequenceStatus
    missing: int = 0

    @property
    def accepted(self) -> bool:
        """Se o pacote deve seguir para o processamento."""
        return self.status not in (SequenceStatus.DUPLICATE,)


class SequenceTracker:
    """Rastreia números sequenciais de uma fonte (app ou simulador).

    * Pacotes com sequência já vista são duplicados (descartados).
    * Lacunas aumentam o contador de perdidos; se o pacote "perdido" chegar
      depois, ele é contado como fora de ordem e deixa de ser perdido.
    * Uma queda grande da sequência (``reset_threshold``), ou uma queda logo
      após uma reconexão, é interpretada como reinício do contador do emissor
      (ex.: o app foi reiniciado), iniciando uma nova "época".
    * ``fresh`` (opcional) informa se os dados do pacote são mais novos que os
      últimos já recebidos (timestamps de aquisição). Uma sequência repetida
      com dados novos indica contador reiniciado (não duplicata); uma sequência
      antiga com dados antigos após reconexão indica reenvio do buffer local
      do app (recuperação de perdidos), e não reinício.
    * Memória limitada: apenas as últimas ``window`` sequências são lembradas.
    """

    def __init__(self, window: int = 4096, reset_threshold: int = 1000) -> None:
        if window < 16:
            raise ValueError("window muito pequena")
        self.window = window
        self.reset_threshold = reset_threshold
        self.highest: int | None = None
        self._seen: set[int] = set()
        self._order: deque[int] = deque()
        self._missing: set[int] = set()
        self.received = 0
        self.duplicates = 0
        self.lost = 0
        self.out_of_order = 0
        self.too_old = 0
        self.resets = 0
        self._just_reconnected = False

    def mark_reconnection(self) -> None:
        self._just_reconnected = True

    def _remember(self, seq: int) -> None:
        self._seen.add(seq)
        self._order.append(seq)
        while len(self._order) > self.window:
            self._seen.discard(self._order.popleft())
        if self.highest is not None:
            floor = self.highest - self.window
            if len(self._missing) > self.window:
                self._missing = {m for m in self._missing if m > floor}

    def _start_epoch(self, seq: int) -> None:
        self.highest = seq
        self._seen.clear()
        self._order.clear()
        self._missing.clear()
        self._remember(seq)

    def register(self, seq: int, fresh: bool | None = None) -> SequenceResult:
        if seq < 0:
            raise ValueError("sequência negativa")
        reconnected, self._just_reconnected = self._just_reconnected, False
        self.received += 1
        if self.highest is None:
            self._start_epoch(seq)
            return SequenceResult(SequenceStatus.FIRST)
        if seq in self._seen:
            if fresh:
                self.resets += 1
                self._start_epoch(seq)
                return SequenceResult(SequenceStatus.RESET)
            self.duplicates += 1
            self.received -= 1
            return SequenceResult(SequenceStatus.DUPLICATE)
        if seq > self.highest:
            missing = seq - self.highest - 1
            if missing:
                self.lost += missing
                if missing <= self.window:
                    self._missing.update(range(self.highest + 1, seq))
            self.highest = seq
            self._remember(seq)
            return SequenceResult(SequenceStatus.GAP if missing else SequenceStatus.IN_ORDER, missing)
        # seq < highest
        if self.highest - seq > self.reset_threshold or (reconnected and fresh is not False):
            self.resets += 1
            self._start_epoch(seq)
            return SequenceResult(SequenceStatus.RESET)
        if seq in self._missing:
            self._missing.discard(seq)
            self.lost -= 1
            self.out_of_order += 1
            self._remember(seq)
            return SequenceResult(SequenceStatus.OUT_OF_ORDER)
        self.too_old += 1
        self._remember(seq)
        return SequenceResult(SequenceStatus.TOO_OLD)

    def snapshot(self) -> dict[str, int | None]:
        expected = self.received + self.lost
        return {
            "highest_sequence": self.highest,
            "received": self.received,
            "duplicates": self.duplicates,
            "lost": self.lost,
            "out_of_order": self.out_of_order,
            "too_old": self.too_old,
            "resets": self.resets,
            "loss_ratio_ppm": int(1e6 * self.lost / expected) if expected else 0,
        }
