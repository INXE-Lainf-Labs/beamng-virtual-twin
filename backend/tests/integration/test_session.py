"""Sessão: validação, sequência, tempo simulado, validade dos comandos, persistência e isolamento."""

from __future__ import annotations

import json
import math

import pytest

from app.core.clock import ManualClock
from app.core.session import Session, SessionLimitError, SessionManager
from app.processing.imu import ImuCalibration
from app.storage.repository import MemoryRepository
from tests.conftest import DATA_DIR, make_settings
from tests.support import synthetic as syn
from tests.support.fake_simulator import KinematicVehicle


def new_session(**overrides: object) -> tuple[Session, ManualClock, MemoryRepository]:
    clock = ManualClock(syn.T0_MS)
    repo = MemoryRepository()
    return Session("session_001", make_settings(**overrides), clock, repo), clock, repo


def feed(sess: Session, clock: ManualClock, packets: list[dict], latency_ms: int = 30) -> None:
    for p in packets:
        clock.set(p["imu"]["timestamp"] + latency_ms)
        sess.handle_vehicle_message(p)


def telemetry(seq: int, sim_time: float, wall: int, x: float = 0.0, y: float = 0.0, yaw: float = 0.0) -> dict:
    car = KinematicVehicle(x=x, y=y, yaw=yaw)
    car.sim_time = sim_time
    return car.telemetry("session_001", seq, wall)


class TestVehicleIngestion:
    def test_valid_packet_is_stored_raw_and_processed_separately(self) -> None:
        sess, clock, repo = new_session()
        feed(sess, clock, syn.generate_packets(syn.straight(duration=2.0)).packets)
        sess.on_disconnect("vehicle")
        for table in ("raw_packets", "raw_gps", "raw_imu", "raw_obd", "processed_measurements",
                      "estimated_states", "trajectory_points", "aligned_samples", "latency_samples"):
            assert repo.fetch(table), table
        raw = repo.fetch("raw_packets")[0]
        assert json.loads(raw["payload_json"])["sequence"] == 0  # JSON original preservado
        assert raw["accepted"] == 1

    def test_invalid_packet_is_logged_and_session_continues(self) -> None:
        sess, clock, repo = new_session()
        bad = json.loads((DATA_DIR / "invalid/negative_sequence.json").read_text())
        res = sess.handle_vehicle_message(bad)
        assert not res.accepted and res.error is not None and res.error.code == "invalid_packet"
        assert repo.fetch("raw_packets")[0]["accepted"] == 0
        assert any(e["kind"] == "invalid_packet" for e in repo.fetch("events"))
        good = json.loads((DATA_DIR / "valid/vehicle_packet_proposal_example.json").read_text())
        assert sess.handle_vehicle_message(good).accepted

    def test_vehicle_id_must_be_consistent(self) -> None:
        sess, _, _ = new_session()
        good = json.loads((DATA_DIR / "valid/vehicle_packet_proposal_example.json").read_text())
        sess.handle_vehicle_message(good)
        other = dict(good, vehicle_id="vehicle_999", sequence=1251)
        res = sess.handle_vehicle_message(other)
        assert not res.accepted and res.status == "vehicle_mismatch"

    def test_lost_duplicate_and_out_of_order_packets(self) -> None:
        sess, clock, _ = new_session()
        pkts = syn.generate_packets(syn.straight(duration=1.0)).packets
        order = [0, 1, 2, 5, 6, 5, 3, 7]  # perde 3,4 ; duplica 5 ; 3 chega atrasado
        feed(sess, clock, [pkts[i] for i in order])
        snap = sess.vehicle_seq.snapshot()
        assert snap["lost"] == 1 and snap["duplicates"] == 1 and snap["out_of_order"] == 1
        c = sess.metrics.counters
        assert c["vehicle_lost_packets"] == 2 and c["vehicle_duplicate_packets"] == 1

    def test_invalid_sensor_reading_counted_without_dropping_packet(self) -> None:
        sess, _, repo = new_session()
        pkt = json.loads((DATA_DIR / "invalid_sensor/gps_latitude_out_of_range.json").read_text())
        res = sess.handle_vehicle_message(pkt)
        assert res.accepted
        assert sess.metrics.counters["gps_invalid_readings"] == 1
        raw_gps = repo.fetch("raw_gps")[0]
        assert raw_gps["valid"] == 0 and raw_gps["latitude"] == 123.0
        assert repo.fetch("raw_obd")[0]["valid"] == 1

    def test_reconnection_with_restarted_app_counter(self) -> None:
        sess, clock, _ = new_session()
        pkts = syn.generate_packets(syn.straight(duration=2.0)).packets
        assert not sess.on_connect("vehicle").resumed
        feed(sess, clock, pkts[:50])
        sess.on_disconnect("vehicle")
        ack = sess.on_connect("vehicle")
        assert ack.resumed
        restarted = [dict(p, sequence=i) for i, p in enumerate(pkts[50:80])]
        feed(sess, clock, restarted)
        assert sess.vehicle_seq.resets == 1
        assert sess.vehicle_seq.duplicates == 0
        assert sess.metrics.counters.get("vehicle_duplicate_packets", 0) == 0

    def test_disconnect_flushes_reorder_buffer(self) -> None:
        sess, clock, _ = new_session(reorder_window_ms=1000)
        feed(sess, clock, syn.generate_packets(syn.straight(duration=0.5)).packets)
        assert len(sess.pipeline.buffer) > 0
        sess.on_disconnect("vehicle")
        assert len(sess.pipeline.buffer) == 0

    def test_feedback_messages_when_enabled(self) -> None:
        sess, _, _ = new_session(vehicle_send_feedback=True)
        good = json.loads((DATA_DIR / "valid/vehicle_packet_proposal_example.json").read_text())
        res = sess.handle_vehicle_message(good)
        assert res.replies and res.replies[0]["type"] == "status"

    def test_api_calibration(self) -> None:
        sess, _, repo = new_session()
        sess.set_calibration(ImuCalibration(gyro_bias=[0, 0, 0.02], source="api"))
        assert sess.pipeline.transformer.calibration.gyro_bias[2] == 0.02
        assert any(e["kind"] == "imu_calibration_set" for e in repo.fetch("events"))


class TestSimulatorMessages:
    def test_proposal_example_virtual_telemetry_is_accepted(self) -> None:
        sess, clock, repo = new_session()
        sess.on_connect("simulator")
        data = json.loads((DATA_DIR / "valid/virtual_telemetry_proposal_example.json").read_text())
        res = sess.handle_simulator_message(data)
        assert res.accepted
        vs = sess.latest_virtual
        assert vs is not None and vs.x == 125.2 and vs.y == 82.0 and vs.r == 0.17
        assert repo.fetch("raw_virtual_telemetry") and repo.fetch("virtual_states")

    @pytest.mark.parametrize(
        "mutate",
        [
            lambda d: d.pop("vehicle_state"),
            lambda d: d.update(session_id="outra"),
            lambda d: d["controls_applied"].update(throttle=3.0),
            lambda d: d.update(simulation_time=-1.0),
            lambda d: d.update(wall_time="agora"),
        ],
    )
    def test_invalid_virtual_telemetry(self, mutate) -> None:  # type: ignore[no-untyped-def]
        sess, _, repo = new_session()
        data = json.loads((DATA_DIR / "valid/virtual_telemetry_proposal_example.json").read_text())
        mutate(data)
        res = sess.handle_simulator_message(data)
        assert not res.accepted and res.error is not None
        assert repo.fetch("raw_virtual_telemetry")[0]["accepted"] == 0

    def test_simulation_time_monotonicity_and_reset(self) -> None:
        sess, clock, _ = new_session()
        sess.on_connect("simulator")
        w = syn.T0_MS
        assert sess.handle_simulator_message(telemetry(0, 1.00, w)).accepted
        assert sess.handle_simulator_message(telemetry(1, 1.01, w + 10)).accepted
        res = sess.handle_simulator_message(telemetry(2, 1.005, w + 20))
        assert not res.accepted and res.status == "non_monotonic"
        assert not sess.handle_simulator_message(telemetry(3, 1.01, w + 30)).accepted  # repetido
        assert sess.handle_simulator_message(telemetry(4, 0.0, w + 40)).status == "reset"
        assert sess.sim_time.non_monotonic == 1 and sess.sim_time.resets == 1
        assert sess.metrics.stats["simulation_step_s"].last == pytest.approx(0.01)
        assert sess.metrics.stats["real_time_factor"].last == pytest.approx(1.0)

    def test_server_initiated_time_sync(self) -> None:
        sess, clock, _ = new_session()
        req = sess.make_time_sync_request()
        sim_offset = -2000  # relógio do cliente atrasado 2 s
        t1 = req["t0"] + 5 + sim_offset
        clock.advance(10)
        res = sess.handle_simulator_message({"type": "time_sync_response", "t0": req["t0"], "t1": t1, "t2": t1 + 0})
        assert res.accepted and sess.sim_clock.synchronized
        assert sess.sim_clock.offset_ms == pytest.approx(2000, abs=1)
        # resposta sem pedido correspondente é rejeitada
        assert not sess.handle_simulator_message({"type": "time_sync_response", "t0": 1, "t1": 2, "t2": 3}).accepted

    def test_client_initiated_time_sync_is_answered(self) -> None:
        sess, clock, _ = new_session()
        res = sess.handle_simulator_message({"type": "time_sync_request", "t0": 123})
        assert res.replies[0]["type"] == "time_sync_response" and res.replies[0]["t0"] == 123
        assert res.replies[0]["t1"] == clock.now_ms()

    def test_unsupported_type(self) -> None:
        sess, _, _ = new_session()
        res = sess.handle_simulator_message({"type": "teleport", "x": 1})
        assert not res.accepted and res.error.code == "unsupported_message"


class TestControlTick:
    def _ready(self, **kw: object) -> tuple[Session, ManualClock]:
        sess, clock, _ = new_session(**kw)
        feed(sess, clock, syn.generate_packets(syn.straight(duration=3.0, speed=10.0, psi0=0.0)).packets)
        sess.on_connect("simulator")
        sess.handle_simulator_message(telemetry(0, 1.0, clock.now_ms(), x=25.0, y=0.0))
        return sess, clock

    def test_no_command_without_simulator(self) -> None:
        sess, _, _ = new_session()
        assert sess.control_tick() is None

    def test_normal_tracking_command(self) -> None:
        sess, clock = self._ready()
        d = sess.control_tick()
        assert d.mode == "track" and d.command is not None
        assert d.command.reference_timestamp > syn.T0_MS
        assert d.command.valid_until == clock.now_ms() + 100
        assert d.command.control.throttle > 0  # virtual parado, referência a 10 m/s

    def test_stale_reference_produces_safe_command(self) -> None:
        sess, clock = self._ready()
        clock.advance(1500)  # nenhum pacote do app por 1,5 s (> max_reference_age 1 s)
        sess.handle_simulator_message(telemetry(1, 2.5, clock.now_ms(), x=25.0))
        d = sess.control_tick()
        assert d.mode == "safe"
        assert d.command.control.throttle == 0 and d.command.control.brake == pytest.approx(0.5)

    def test_missing_virtual_telemetry_produces_no_command(self) -> None:
        sess, clock = self._ready()
        clock.advance(600)  # > max_virtual_age (500 ms)
        d = sess.control_tick()
        assert d.mode == "no_virtual" and d.command is None

    def test_prediction_is_limited_to_horizon(self) -> None:
        sess, clock = self._ready(max_prediction_horizon_ms=200)
        clock.advance(800)
        sess.handle_simulator_message(telemetry(1, 2.0, clock.now_ms(), x=25.0))
        d = sess.control_tick()
        assert d.mode == "track"
        assert d.debug["horizon_ms"] == 200
        assert d.reference_age_ms > 800

    def test_expired_commands_detected(self) -> None:
        from app.control.commands import is_command_valid

        sess, clock = self._ready()
        cmd = sess.control_tick().command
        assert is_command_valid(cmd, clock.now_ms())
        clock.advance(101)
        assert not is_command_valid(cmd, clock.now_ms())


class TestSessionManager:
    def test_limit_isolation_and_reaping(self) -> None:
        clock = ManualClock(syn.T0_MS)
        repo = MemoryRepository()
        mgr = SessionManager(make_settings(max_sessions=2, session_idle_timeout_s=10), clock, repo)
        a = mgr.get_or_create("a")
        b = mgr.get_or_create("b")
        assert mgr.get_or_create("a") is a
        with pytest.raises(SessionLimitError):
            mgr.get_or_create("c")
        assert a.pipeline is not b.pipeline and a.metrics is not b.metrics
        a.on_connect("vehicle")
        clock.advance(11_000)
        assert mgr.reap_idle() == ["b"]
        assert mgr.get("a") is a
        mgr.close_all()
        assert not mgr.sessions
        assert any(r["event"] == "closed" for r in repo.fetch("sessions"))
        assert repo.fetch("metrics_snapshots")


class TestRobustness:
    def test_device_clock_jumping_backwards_recovers(self) -> None:
        sess, clock, repo = new_session()
        pkts = syn.generate_packets(syn.straight(duration=6.0, speed=10.0)).packets
        feed(sess, clock, pkts[:150])
        # relógio do aparelho volta 60 s (ajuste NTP); servidor continua avançando
        jumped = syn.shift_packets(pkts[150:], syn.T0_MS - 60_000 + 3_000)
        for p in jumped:
            clock.advance(20)
            sess.handle_vehicle_message(p)
        assert sess.metrics.counters["vehicle_clock_discontinuities"] == 1
        assert any(e["kind"] == "clock_discontinuity" for e in repo.fetch("events"))
        st = sess.pipeline.estimator.state()
        assert st is not None and st.v == pytest.approx(10.0, abs=0.2)
        assert sess.reference_age_ms(clock.now_ms(), st) < 200  # referência volta a ser "fresca"

    def test_overflowing_float_literal_is_rejected_per_sensor(self) -> None:
        sess, _, repo = new_session()
        raw = (DATA_DIR / "valid/vehicle_packet_proposal_example.json").read_text()
        data = json.loads(raw.replace('"speed": 15.0', '"speed": 1e400'))  # vira inf no json do Python
        res = sess.handle_vehicle_message(data)
        assert res.accepted and "obd" in sess.pipeline.health.snapshot(0) and \
            sess.metrics.counters["obd_invalid_readings"] == 1
        assert repo.fetch("raw_obd")[0]["speed"] is None  # valor não finito não é persistido

    def test_non_finite_state_never_generates_tracking_command(self) -> None:
        import math as _m

        from app.models.state import EstimatedState, VirtualState
        from app.simulator.synchronizer import Synchronizer
        from app.trajectory.trajectory import ReferenceTrajectory

        sync = Synchronizer(make_settings(), "s")
        ref = EstimatedState(1.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, position_valid=True, heading_valid=True)
        bad = VirtualState(0.0, 0, 0, 0, _m.nan, 0.0, 0.0, 0.0, 0, 0, None, None, None, 0, 0, 0)
        d = sync.step(1000, ref, 10.0, lambda t: ref, ReferenceTrajectory(2.7, 0.6, 1.0), bad, 10.0, 1.0, 0.0)
        assert d.mode == "safe" and d.command.control.throttle == 0.0


class TestGeoreferencedOrigin:
    def test_fixed_enu_origin_is_shared_by_all_sessions(self) -> None:
        o = syn.ORIGIN
        lat, lon, _ = o.from_enu(-30.0, 12.0, 0.0)  # origem fixa em (−30, +12) do referencial do gerador
        settings = make_settings(enu_origin_latitude=lat, enu_origin_longitude=lon, enu_origin_altitude=o.altitude)
        states = []
        for sid in ("a", "b"):
            clock = ManualClock(syn.T0_MS)
            sess = Session(sid, settings, clock, MemoryRepository())
            pkts = syn.generate_packets(syn.straight(duration=2.0, speed=5.0), session_id=sid).packets
            feed(sess, clock, pkts if sid == "a" else pkts[50:])  # sessões começam em pontos diferentes
            st = sess.pipeline.estimator.state()
            states.append(st)
            assert sess.status()["enu_origin"]["fixed"] is True
        # mesma origem → mesmo referencial: posição final idêntica nas duas sessões
        assert states[0].x == pytest.approx(states[1].x, abs=0.05)
        assert states[0].y == pytest.approx(states[1].y, abs=0.05)
        # e deslocada em relação à origem do gerador sintético: (+30, −12) somados
        travelled = 5.0 * (states[0].t - syn.T0_MS / 1000.0)  # verdade no instante do estado
        assert states[0].x == pytest.approx(30.0 + travelled * math.cos(0.5), abs=0.1)
        assert states[0].y == pytest.approx(-12.0 + travelled * math.sin(0.5), abs=0.1)

    def test_origin_must_be_complete(self) -> None:
        from pydantic import ValidationError

        with pytest.raises(ValidationError):
            make_settings(enu_origin_latitude=-22.5)
