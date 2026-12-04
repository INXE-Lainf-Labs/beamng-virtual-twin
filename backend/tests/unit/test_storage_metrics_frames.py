"""Fase 8 (persistência e indicadores), referencial do simulador e configuração."""

from __future__ import annotations

import math
import os
import stat
import threading

import pytest
from pydantic import ValidationError

from app.config import Settings
from app.models.simulator import VirtualTelemetry
from app.monitoring.metrics import RunningStat, SessionMetrics
from app.simulator.frames import SimFrameMapping
from app.simulator.virtual_tracker import SimTimeStatus, SimTimeTracker, to_virtual_state
from app.storage.repository import MemoryRepository, NullRepository, SqliteRepository, build_repository
from tests.conftest import DATA_DIR, make_settings


class TestSqliteRepository:
    def test_writes_in_background_and_reads_back(self, tmp_path) -> None:  # type: ignore[no-untyped-def]
        repo = SqliteRepository(str(tmp_path / "db" / "t.sqlite3"), batch_size=50, flush_interval_s=0.05)
        repo.start()
        for i in range(1000):
            repo.record("events", {"session_id": "s", "server_ms": i, "source": "test", "kind": "k",
                                   "detail_json": None})
        repo.record("estimated_states", {"session_id": "s", "t_ms": 1, "estimator": "ekf", "x": float("nan"),
                                         "position_valid": True})
        assert repo.flush()
        rows = repo.fetch("events", "s")
        assert len(rows) == 1000 and rows[-1]["server_ms"] == 999
        st = repo.fetch("estimated_states")[0]
        assert st["x"] is None and st["position_valid"] == 1  # NaN vira NULL; bool vira int
        repo.stop()
        mode = stat.S_IMODE(os.stat(tmp_path / "db" / "t.sqlite3").st_mode)
        assert mode == 0o600

    def test_record_is_non_blocking_and_counts_drops(self, tmp_path) -> None:  # type: ignore[no-untyped-def]
        repo = SqliteRepository(str(tmp_path / "t.sqlite3"), queue_size=100)  # não iniciado: fila não drena
        for i in range(150):
            repo.record("events", {"session_id": "s", "server_ms": i, "source": "x", "kind": "k"})
        assert repo.dropped == 50

    def test_rejects_unknown_tables_and_columns(self, tmp_path) -> None:  # type: ignore[no-untyped-def]
        repo = SqliteRepository(str(tmp_path / "t.sqlite3"))
        with pytest.raises(KeyError):
            repo.record("drop table x", {})
        with pytest.raises(KeyError):
            repo.record("events", {"session_id": "s", "server_ms": 1, "source": "a", "kind": "b", "evil; --": 1})

    def test_stop_drains_queue(self, tmp_path) -> None:  # type: ignore[no-untyped-def]
        path = str(tmp_path / "t.sqlite3")
        repo = SqliteRepository(path, batch_size=10_000, flush_interval_s=5.0)
        repo.start()
        for i in range(300):
            repo.record("events", {"session_id": "s", "server_ms": i, "source": "x", "kind": "k"})
        repo.stop()
        assert len(SqliteRepository(path).fetch("events")) == 300

    def test_concurrent_producers(self, tmp_path) -> None:  # type: ignore[no-untyped-def]
        repo = SqliteRepository(str(tmp_path / "t.sqlite3"), flush_interval_s=0.02)
        repo.start()

        def produce(sid: str) -> None:
            for i in range(500):
                repo.record("events", {"session_id": sid, "server_ms": i, "source": "x", "kind": "k"})

        threads = [threading.Thread(target=produce, args=(f"s{k}",)) for k in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        repo.flush()
        assert all(len(repo.fetch("events", f"s{k}")) == 500 for k in range(4))
        repo.stop()

    def test_factory(self) -> None:
        assert isinstance(build_repository(make_settings(storage_backend="memory")), MemoryRepository)
        assert isinstance(build_repository(make_settings(storage_backend="none")), NullRepository)
        assert isinstance(build_repository(make_settings(storage_backend="sqlite")), SqliteRepository)

    def test_memory_repository_is_bounded(self) -> None:
        repo = MemoryRepository(max_rows=3)
        for i in range(5):
            repo.record("events", {"session_id": "s", "server_ms": i, "source": "x", "kind": "k"})
        assert len(repo.fetch("events")) == 3 and repo.dropped == 2


class TestMetrics:
    def test_running_stat(self) -> None:
        s = RunningStat()
        for v in (3.0, -4.0, None, float("nan"), 0.0):
            s.add(v)
        assert s.count == 3
        assert s.mean == pytest.approx(-1 / 3)
        assert s.rms == pytest.approx(math.sqrt(25 / 3))
        assert s.max_abs == 4.0
        assert s.percentile(0.5) == pytest.approx(3.0)

    def test_session_metrics_snapshot(self) -> None:
        m = SessionMetrics()
        m.add("position_error_m", 1.5)
        m.incr("x")
        m.incr("x", 2)
        snap = m.snapshot()
        assert snap["indicators"]["position_error_m"]["count"] == 1 and snap["counters"]["x"] == 3


class TestSimFrames:
    def test_identity(self) -> None:
        f = SimFrameMapping()
        assert f.sim_to_enu(3.0, 4.0) == (3.0, 4.0) and f.yaw_sim_to_enu(0.5) == 0.5

    @pytest.mark.parametrize("theta", [0.0, 0.7, -2.0, math.pi])
    def test_round_trip_and_yaw(self, theta: float) -> None:
        f = SimFrameMapping(theta, 100.0, -50.0)
        e, n = f.sim_to_enu(*f.enu_to_sim(12.0, -7.0))
        assert (e, n) == pytest.approx((12.0, -7.0))
        assert f.yaw_sim_to_enu(theta + 0.3) == pytest.approx(0.3)
        vx, vy = f.vec_sim_to_enu(math.cos(theta), math.sin(theta))
        assert (vx, vy) == pytest.approx((1.0, 0.0), abs=1e-12)

    def test_first_fix_alignment(self) -> None:
        f = SimFrameMapping(0.5, mode="first_fix")
        assert not f.aligned
        f.align_first_fix(500.0, 200.0, 10.0, 20.0)
        assert f.aligned
        assert f.sim_to_enu(500.0, 200.0) == pytest.approx((10.0, 20.0))

    def test_virtual_state_conversion(self) -> None:
        msg = VirtualTelemetry.model_validate_json((DATA_DIR / "valid/virtual_telemetry_proposal_example.json").read_text())
        vs = to_virtual_state(msg, SimFrameMapping(), 1)
        expected_v = 14.7 * math.cos(1.23) + 1.5 * math.sin(1.23)  # projeção no rumo
        assert vs.v == pytest.approx(expected_v)
        assert (vs.ax, vs.ay, vs.r) == (0.42, 1.15, 0.17)


class TestSimTimeTracker:
    def test_statuses(self) -> None:
        t = SimTimeTracker(reset_threshold_s=1.0)
        assert t.observe(0.0, 1000).status is SimTimeStatus.FIRST
        r = t.observe(0.02, 1010)
        assert r.status is SimTimeStatus.OK and r.step_s == pytest.approx(0.02)
        assert r.real_time_factor == pytest.approx(2.0)  # 20 ms simulados em 10 ms reais
        assert t.observe(0.02, 1020).status is SimTimeStatus.REPEATED
        assert t.observe(0.01, 1030).status is SimTimeStatus.NON_MONOTONIC
        assert t.observe(30.0, 1040).status is SimTimeStatus.OK
        assert t.observe(0.0, 1050).status is SimTimeStatus.RESET


class TestConfig:
    def test_defaults_are_valid(self) -> None:
        s = make_settings()
        assert s.control_period_s == pytest.approx(0.05)
        assert s.obd_speed_unit == "km/h" and s.steering_sign == -1

    def test_env_variables(self, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setenv("BVT_WHEELBASE_M", "2.95")
        monkeypatch.setenv("BVT_OBD_SPEED_UNIT", "m/s")
        monkeypatch.setenv("BVT_AUTH_TOKEN", "")
        s = Settings(_env_file=None)
        assert s.wheelbase_m == 2.95 and s.obd_speed_unit == "m/s" and s.auth_token is None

    @pytest.mark.parametrize(
        "bad",
        [
            {"lookahead_min_m": 10, "lookahead_max_m": 5},
            {"tls_certfile": "x.pem"},
            {"wheelbase_m": 0},
            {"obd_speed_unit": "mph"},
            {"steering_sign": 2},
            {"max_steer_angle_rad": 2.0},
        ],
    )
    def test_invalid(self, bad: dict) -> None:
        with pytest.raises(ValidationError):
            make_settings(**bad)


def test_env_example_matches_settings_and_defaults() -> None:
    """Regressão: .env.example deve cobrir todos os campos e carregar (BVT_STEERING_SIGN=-1 como texto)."""
    from tests.conftest import BACKEND_DIR

    path = BACKEND_DIR / ".env.example"
    keys = {
        line.split("=", 1)[0][4:].lower()
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.startswith("#")
    }
    assert keys == set(Settings.model_fields)
    loaded = Settings(_env_file=str(path))
    defaults = Settings(_env_file=None)
    assert loaded.model_dump() == defaults.model_dump()
