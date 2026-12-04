"""Desempenho e estabilidade (memória limitada em sessões longas).

Os limites são folgados para não depender da máquina; os valores medidos são
impressos (``pytest -s``) e registrados no relatório.
"""

from __future__ import annotations

import statistics
import time

import pytest

from app.core.clock import ManualClock
from app.core.session import Session
from app.ingestion.parser import parse_vehicle_packet
from app.processing.pipeline import VehiclePipeline
from app.storage.repository import NullRepository
from tests.conftest import make_settings
from tests.support import synthetic as syn
from tests.support.fake_simulator import KinematicVehicle

pytestmark = pytest.mark.performance


@pytest.mark.parametrize("estimator", ["complementary", "ekf"])
def test_pipeline_throughput(estimator: str) -> None:
    s = make_settings(estimator_type=estimator)
    p = VehiclePipeline(s)
    stream = syn.generate_packets(syn.full_session())
    parsed = [parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, 10_000) for pkt in stream.packets]
    times = []
    for pk in parsed:
        t0 = time.perf_counter()
        p.ingest(pk, 0)
        times.append((time.perf_counter() - t0) * 1000)
    mean, p95 = statistics.mean(times), sorted(times)[int(0.95 * len(times))]
    print(f"\n[{estimator}] {len(times)} pacotes: média {mean:.3f} ms, p95 {p95:.3f} ms, "
          f"vazão ≈ {1000 / mean:.0f} pacotes/s")
    assert mean < 5.0 and p95 < 10.0


def test_session_end_to_end_processing_cost() -> None:
    clock = ManualClock(syn.T0_MS)
    sess = Session("perf", make_settings(), clock, NullRepository())
    stream = syn.generate_packets(syn.full_session(), session_id="perf")
    t0 = time.perf_counter()
    for pkt in stream.packets:
        clock.set(pkt["imu"]["timestamp"] + 20)
        sess.handle_vehicle_message(pkt)
    per_packet = (time.perf_counter() - t0) * 1000 / len(stream.packets)
    print(f"\n[sessão] {per_packet:.3f} ms por pacote (validação + sequência + pipeline + registro)")
    assert per_packet < 5.0


def test_control_tick_cost_with_long_trajectory() -> None:
    clock = ManualClock(syn.T0_MS)
    s = make_settings(trajectory_max_points=20_000, trajectory_min_spacing_m=0.0, trajectory_min_interval_s=0.0)
    sess = Session("perf", s, clock, NullRepository())
    stream = syn.generate_packets(syn.s_curve(duration=300.0), session_id="perf")
    for pkt in stream.packets:
        clock.set(pkt["imu"]["timestamp"] + 20)
        sess.handle_vehicle_message(pkt)
    assert len(sess.pipeline.trajectory) >= 14_000
    sess.on_connect("simulator")
    st = sess.pipeline.estimator.state()
    car = KinematicVehicle(x=st.x - 5, y=st.y, yaw=st.psi, v=st.v)
    times = []
    for k in range(200):
        sess.handle_simulator_message(car.telemetry("perf", k, clock.now_ms()))
        t0 = time.perf_counter()
        d = sess.control_tick()
        times.append((time.perf_counter() - t0) * 1000)
        assert d is not None and d.command is not None
    mean, worst = statistics.mean(times), max(times)
    print(f"\n[controle] trajetória com {len(sess.pipeline.trajectory)} pontos: média {mean:.3f} ms, "
          f"pior {worst:.3f} ms (período de controle 50 ms)")
    assert mean < 10.0


def test_long_session_memory_is_bounded() -> None:
    """10 minutos simulados a 50 Hz: todas as estruturas permanecem limitadas."""
    clock = ManualClock(syn.T0_MS)
    s = make_settings(trajectory_max_points=5_000)
    sess = Session("long", s, clock, NullRepository())
    stream = syn.generate_packets(syn.s_curve(duration=600.0), session_id="long")
    for pkt in stream.packets:
        clock.set(pkt["imu"]["timestamp"] + 20)
        sess.handle_vehicle_message(pkt)
    p = sess.pipeline
    assert len(p.trajectory) <= 5_000
    assert len(p.buffer) < 50
    assert all(len(ser) <= 512 for ser in p.aligner.series.values())
    assert len(sess.vehicle_seq._seen) <= sess.vehicle_seq.window
    assert len(sess.metrics.stats["backend_processing_ms"]._recent) <= 2000
    st = p.estimator.state()
    truth = stream.truth_by_ms[st.t_ms]
    assert abs(st.x - truth.x) < 1.0 and abs(st.y - truth.y) < 1.0  # sem deriva após 10 min
