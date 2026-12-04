from __future__ import annotations

import sys
from pathlib import Path

import pytest

BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from app.config import Settings  # noqa: E402
from app.core.clock import ManualClock  # noqa: E402
from app.storage.repository import MemoryRepository  # noqa: E402

DATA_DIR = Path(__file__).resolve().parent / "data"


def make_settings(**overrides: object) -> Settings:
    """Configuração isolada do ambiente (ignora .env e variáveis BVT_* do sistema)."""
    base: dict[str, object] = {"storage_backend": "memory", "log_level": "WARNING"}
    base.update(overrides)
    return Settings(_env_file=None, **base)  # type: ignore[arg-type]


@pytest.fixture(autouse=True)
def _isolate_env(monkeypatch: pytest.MonkeyPatch) -> None:
    import os

    for key in list(os.environ):
        if key.startswith("BVT_"):
            monkeypatch.delenv(key, raising=False)


@pytest.fixture
def settings() -> Settings:
    return make_settings()


@pytest.fixture
def clock() -> ManualClock:
    return ManualClock()


@pytest.fixture
def repo() -> MemoryRepository:
    return MemoryRepository()
