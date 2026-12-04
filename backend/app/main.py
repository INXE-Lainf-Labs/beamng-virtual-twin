"""Aplicação FastAPI do backend BeamNG Virtual Twin."""

from __future__ import annotations

import asyncio
import contextlib
import logging
from collections.abc import AsyncIterator

from fastapi import FastAPI

from app import __version__
from app.api.connection import CLOSE_SERVER_SHUTDOWN, AppState
from app.api.rest import health_router
from app.api.rest import router as rest_router
from app.api.websockets import router as ws_router
from app.config import Settings, get_settings
from app.core.clock import Clock, SystemClock
from app.core.logging_config import configure_logging
from app.core.session import SessionManager
from app.storage.repository import Repository, build_repository

log = logging.getLogger(__name__)


async def _reaper(st: AppState) -> None:
    """Encerra sessões ociosas e registra periodicamente os indicadores."""
    while True:
        await asyncio.sleep(st.settings.session_reaper_interval_s)
        try:
            for sess in st.manager.sessions.values():
                if sess.vehicle_connected or sess.simulator_connected:
                    sess.snapshot_metrics()
            st.manager.reap_idle()
        except Exception:  # noqa: BLE001
            log.exception("erro na manutenção de sessões")


def create_app(settings: Settings | None = None, clock: Clock | None = None, repo: Repository | None = None) -> FastAPI:
    settings = settings or get_settings()
    configure_logging(settings.log_level)
    if settings.sim_alignment == "fixed" and settings.fixed_enu_origin is None:
        log.warning(
            "BVT_SIM_ALIGNMENT=fixed sem BVT_ENU_ORIGIN_*: a origem ENU muda a cada sessão (1º fix GPS), "
            "então BVT_SIM_ORIGIN_X/Y só valem se o veículo real sempre partir do mesmo ponto"
        )
    clock = clock or SystemClock()
    repo = repo or build_repository(settings)
    state = AppState(settings, clock, repo, SessionManager(settings, clock, repo))

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        repo.start()
        reaper = asyncio.create_task(_reaper(state), name="session-reaper")
        log.info("backend iniciado (versão %s, persistência=%s)", __version__, settings.storage_backend)
        try:
            yield
        finally:
            reaper.cancel()
            for task in list(state.control_tasks.values()):
                task.cancel()
            for handle in list(state.connections.values()):
                await handle.close(CLOSE_SERVER_SHUTDOWN, "servidor encerrando")
            state.manager.close_all()
            repo.stop()
            log.info("backend encerrado")

    app = FastAPI(title="BeamNG Virtual Twin — Backend", version=__version__, lifespan=lifespan)
    app.state.bvt = state
    app.include_router(health_router)
    app.include_router(rest_router)
    app.include_router(ws_router)
    return app

