"""Camada de persistência desacoplada e não bloqueante.

O processamento em tempo real chama apenas ``record(tabela, linha)``, que
enfileira a linha (``put_nowait``) e retorna imediatamente. Uma *thread*
dedicada grava em lotes. Se a fila encher, a linha é descartada e contada em
``dropped`` (preferimos perder registro a atrasar o controle), com aviso no log.

Escolha do SQLite (biblioteca padrão): não exige servidor nem dependência
extra, suporta acesso concorrente de leitura (WAL), é um único arquivo fácil
de copiar para análise (pandas, DB Browser) e é suficiente para a taxa atual
(dezenas a centenas de linhas/s por sessão). A interface ``Repository`` permite
trocar por PostgreSQL/TimescaleDB ou Parquet sem alterar o restante do código.
"""

from __future__ import annotations

import json
import logging
import math
import os
import queue
import sqlite3
import threading
import time
from abc import ABC, abstractmethod
from collections import defaultdict
from pathlib import Path
from typing import Any

from app.storage.schema import INDEXED, TABLES

log = logging.getLogger(__name__)


def to_json(data: Any) -> str:
    return json.dumps(data, separators=(",", ":"), ensure_ascii=False, default=str, allow_nan=False)


def _sanitize(row: dict[str, Any]) -> dict[str, Any]:
    """Converte bool → int e valores não finitos → NULL."""
    out: dict[str, Any] = {}
    for k, v in row.items():
        if isinstance(v, bool):
            out[k] = int(v)
        elif isinstance(v, float) and not math.isfinite(v):
            out[k] = None
        else:
            out[k] = v
    return out


class Repository(ABC):
    def __init__(self) -> None:
        self.written = 0
        self.dropped = 0

    def start(self) -> None:
        """Inicializa recursos (opcional)."""

    def stop(self) -> None:
        """Grava pendências e libera recursos (opcional)."""

    @abstractmethod
    def record(self, table: str, row: dict[str, Any]) -> None: ...

    def fetch(self, table: str, session_id: str | None = None, limit: int = 10_000) -> list[dict[str, Any]]:
        return []

    @staticmethod
    def _check(table: str, row: dict[str, Any]) -> None:
        cols = TABLES.get(table)
        if cols is None:
            raise KeyError(f"tabela desconhecida: {table}")
        unknown = set(row) - set(cols)
        if unknown:
            raise KeyError(f"colunas desconhecidas em {table}: {sorted(unknown)}")

    def stats(self) -> dict[str, int]:
        return {"written": self.written, "dropped": self.dropped}


class NullRepository(Repository):
    def record(self, table: str, row: dict[str, Any]) -> None:
        self._check(table, row)


class MemoryRepository(Repository):
    """Armazenamento em memória (testes). Limitado a ``max_rows`` por tabela."""

    def __init__(self, max_rows: int = 500_000) -> None:
        super().__init__()
        self.max_rows = max_rows
        self.tables: dict[str, list[dict[str, Any]]] = defaultdict(list)
        self._lock = threading.Lock()

    def record(self, table: str, row: dict[str, Any]) -> None:
        self._check(table, row)
        with self._lock:
            rows = self.tables[table]
            if len(rows) >= self.max_rows:
                self.dropped += 1
                return
            rows.append(_sanitize(row))
            self.written += 1

    def fetch(self, table: str, session_id: str | None = None, limit: int = 10_000) -> list[dict[str, Any]]:
        with self._lock:
            rows = [r for r in self.tables.get(table, []) if session_id is None or r.get("session_id") == session_id]
        return rows[:limit]


class SqliteRepository(Repository):
    _STOP = object()

    def __init__(self, path: str, queue_size: int = 200_000, batch_size: int = 500, flush_interval_s: float = 0.25):
        super().__init__()
        self.path = Path(path)
        self.batch_size = batch_size
        self.flush_interval_s = flush_interval_s
        self._queue: queue.Queue[Any] = queue.Queue(maxsize=queue_size)
        self._thread: threading.Thread | None = None
        self._last_drop_log = 0.0
        self.errors = 0
        self._flushed = threading.Event()

    # ---------------------------------------------------------------- ciclo
    def start(self) -> None:
        if self._thread is not None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        conn = self._connect()
        try:
            self._create_schema(conn)
        finally:
            conn.close()
        try:
            os.chmod(self.path, 0o600)  # dados coletados: acesso restrito ao usuário do serviço
        except OSError:  # pragma: no cover - sistemas sem chmod
            log.warning("não foi possível restringir as permissões de %s", self.path)
        self._thread = threading.Thread(target=self._run, name="sqlite-writer", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._thread is None:
            return
        self._queue.put(self._STOP)
        self._thread.join(timeout=30)
        self._thread = None

    def flush(self, timeout: float = 10.0) -> bool:
        """Bloqueia até a fila atual ser gravada (para testes e encerramento)."""
        if self._thread is None:
            return True
        self._flushed.clear()
        try:
            self._queue.put(("__flush__", None), timeout=timeout)
        except queue.Full:
            return False
        return self._flushed.wait(timeout)

    # ---------------------------------------------------------------- escrita
    def record(self, table: str, row: dict[str, Any]) -> None:
        self._check(table, row)
        try:
            self._queue.put_nowait((table, _sanitize(row)))
        except queue.Full:
            self.dropped += 1
            now = time.monotonic()
            if now - self._last_drop_log > 5.0:
                self._last_drop_log = now
                log.warning("fila de persistência cheia: %d registros descartados até agora", self.dropped)

    def _connect(self) -> sqlite3.Connection:
        conn = sqlite3.connect(self.path, timeout=30, check_same_thread=False)
        conn.execute("PRAGMA journal_mode=WAL")
        conn.execute("PRAGMA synchronous=NORMAL")
        return conn

    @staticmethod
    def _create_schema(conn: sqlite3.Connection) -> None:
        for table, cols in TABLES.items():
            col_sql = ", ".join(f"{c} {t}" for c, t in cols.items())
            conn.execute(f"CREATE TABLE IF NOT EXISTS {table} (id INTEGER PRIMARY KEY AUTOINCREMENT, {col_sql})")
        for table, idx_cols in INDEXED.items():
            name = f"ix_{table}_{'_'.join(idx_cols)}"
            conn.execute(f"CREATE INDEX IF NOT EXISTS {name} ON {table} ({', '.join(idx_cols)})")
        conn.commit()

    def _run(self) -> None:
        conn = self._connect()
        pending: dict[str, list[dict[str, Any]]] = defaultdict(list)
        count = 0
        stop = False
        while not stop:
            deadline = time.monotonic() + self.flush_interval_s
            flush_requested = False
            while count < self.batch_size:
                timeout = deadline - time.monotonic()
                if timeout <= 0:
                    break
                try:
                    item = self._queue.get(timeout=timeout)
                except queue.Empty:
                    break
                if item is self._STOP:
                    stop = True
                    break
                table, row = item
                if table == "__flush__":
                    flush_requested = True
                    break
                pending[table].append(row)
                count += 1
            if stop:
                # drena o que restou na fila antes de encerrar
                while True:
                    try:
                        item = self._queue.get_nowait()
                    except queue.Empty:
                        break
                    if item is not self._STOP and item[0] != "__flush__":
                        pending[item[0]].append(item[1])
            if pending:
                self._write(conn, pending)
                pending = defaultdict(list)
                count = 0
            if flush_requested:
                self._flushed.set()
        conn.close()
        self._flushed.set()

    def _write(self, conn: sqlite3.Connection, pending: dict[str, list[dict[str, Any]]]) -> None:
        try:
            with conn:
                for table, rows in pending.items():
                    by_cols: dict[tuple[str, ...], list[tuple[Any, ...]]] = defaultdict(list)
                    for r in rows:
                        cols = tuple(r.keys())
                        by_cols[cols].append(tuple(r[c] for c in cols))
                    for cols, values in by_cols.items():
                        sql = f"INSERT INTO {table} ({', '.join(cols)}) VALUES ({', '.join('?' * len(cols))})"
                        conn.executemany(sql, values)
                        self.written += len(values)
        except sqlite3.Error:
            self.errors += 1
            log.exception("falha ao gravar lote no SQLite (%d tabelas)", len(pending))

    # ---------------------------------------------------------------- leitura
    def fetch(self, table: str, session_id: str | None = None, limit: int = 10_000) -> list[dict[str, Any]]:
        if table not in TABLES:
            raise KeyError(table)
        conn = sqlite3.connect(self.path, timeout=30)
        conn.row_factory = sqlite3.Row
        try:
            if session_id is None:
                cur = conn.execute(f"SELECT * FROM {table} ORDER BY id LIMIT ?", (limit,))
            else:
                cur = conn.execute(
                    f"SELECT * FROM {table} WHERE session_id = ? ORDER BY id LIMIT ?", (session_id, limit)
                )
            return [dict(r) for r in cur.fetchall()]
        finally:
            conn.close()

    def stats(self) -> dict[str, int]:
        return {**super().stats(), "queued": self._queue.qsize(), "errors": self.errors}


def build_repository(settings: Any) -> Repository:
    if settings.storage_backend == "sqlite":
        return SqliteRepository(
            settings.sqlite_path,
            settings.storage_queue_size,
            settings.storage_batch_size,
            settings.storage_flush_interval_s,
        )
    if settings.storage_backend == "memory":
        return MemoryRepository()
    return NullRepository()
