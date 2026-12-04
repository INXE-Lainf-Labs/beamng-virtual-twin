"""Fases 2–3 integradas: pipeline completo com dados sintéticos de verdade conhecida.

Cobre os cenários da proposta §11.3 (parado, reta, curvas abertas/fechadas,
aceleração, frenagem, sessão completa) para o filtro complementar (validado
primeiro) e para o EKF.
"""

from __future__ import annotations

import math

import pytest

from app.core.mathutils import angle_diff
from app.ingestion.parser import parse_vehicle_packet
from app.processing.pipeline import VehiclePipeline
from tests.conftest import make_settings
from tests.support import synthetic as syn


def run(sc: syn.Scenario, estimator: str, noise: syn.NoiseModel | None = None, **gen: object) -> dict:
    s = make_settings(estimator_type=estimator)
    p = VehiclePipeline(s)
    stream = syn.generate_packets(sc, noise=noise, **gen)  # type: ignore[arg-type]
    errs = []
    kappa_pairs = []
    for pkt in stream.packets:
        parsed = parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, s.max_intra_packet_spread_ms)
        res = p.ingest(parsed, 0)
        st = res.state
        if st is not None and st.position_valid:
            tr = stream.truth_by_ms[st.t_ms]
            errs.append({
                "t": st.t_ms,
                "pos": math.hypot(st.x - tr.x, st.y - tr.y),
                "v": abs(st.v - tr.v),
                "psi": abs(angle_diff(st.psi, tr.psi)) if st.heading_valid else None,
                "r": abs(st.r - tr.r),
            })
        for pt in res.trajectory_points:
            if pt.kappa is not None and pt.kappa_gps is not None:
                kappa_pairs.append((pt.kappa, pt.kappa_gps))
    p.flush()
    half = errs[len(errs) // 2:]
    return {
        "pipeline": p,
        "max_pos": max(e["pos"] for e in half),
        "max_v": max(e["v"] for e in half),
        "max_psi": max((e["psi"] for e in half if e["psi"] is not None), default=0.0),
        "max_r": max(e["r"] for e in half),
        "kappa_pairs": kappa_pairs,
        "stream": stream,
    }


ESTIMATORS = ["complementary", "ekf"]


@pytest.mark.parametrize("est", ESTIMATORS)
class TestNoiselessScenarios:
    def test_stationary(self, est: str) -> None:
        r = run(syn.stationary(), est)
        assert r["max_pos"] < 0.01 and r["max_v"] < 0.01
        # veículo parado: autocalibração estática da IMU executada
        assert r["pipeline"].transformer.calibration.source == "auto_static"

    def test_straight(self, est: str) -> None:
        r = run(syn.straight(), est)
        assert r["max_pos"] < 0.05 and r["max_v"] < 0.01 and r["max_psi"] < 0.005

    @pytest.mark.parametrize("radius", [100.0, 50.0, 15.0])  # aberta → fechada
    def test_curves(self, est: str, radius: float) -> None:
        r = run(syn.circle(duration=20.0, speed=8.0, radius=radius), est)
        assert r["max_pos"] < 0.3
        assert r["max_psi"] < 0.03
        assert r["max_r"] < 0.02
        # curvatura κ = r/v comparada com a curvatura da trajetória GPS
        k_imu = [a for a, _ in r["kappa_pairs"][-50:]]
        k_gps = [b for _, b in r["kappa_pairs"][-50:]]
        assert sum(k_imu) / len(k_imu) == pytest.approx(1 / radius, rel=0.05)
        assert sum(k_gps) / len(k_gps) == pytest.approx(1 / radius, rel=0.05)

    def test_acceleration(self, est: str) -> None:
        r = run(syn.accelerate(), est)
        assert r["max_v"] < 0.25 and r["max_pos"] < 0.2

    def test_braking(self, est: str) -> None:
        r = run(syn.brake(), est)
        assert r["max_v"] < 0.35 and r["max_pos"] < 0.2

    def test_orientation_change_s_curve(self, est: str) -> None:
        r = run(syn.s_curve(), est)
        assert r["max_psi"] < 0.03 and r["max_pos"] < 0.5

    def test_full_session(self, est: str) -> None:
        r = run(syn.full_session(), est)
        assert r["max_pos"] < 0.5 and r["max_v"] < 0.3
        assert len(r["pipeline"].trajectory) > 1000


@pytest.mark.parametrize("est", ESTIMATORS)
def test_noisy_full_session_is_better_than_raw_gps(est: str) -> None:
    noise = syn.NoiseModel(gps_pos_sigma=2.0, gps_speed_sigma=0.3, gps_heading_sigma_deg=3.0, accel_sigma=0.3,
                           gyro_sigma=0.01, obd_speed_sigma_kmh=1.0)
    r = run(syn.full_session(), est, noise)
    assert r["max_pos"] < 3.5  # GPS bruto: σ = 2 m por eixo (3σ radial ≈ 7 m)
    assert r["max_v"] < 0.5


def test_ekf_outperforms_complementary_with_noise() -> None:
    noise = syn.NoiseModel(gps_pos_sigma=2.0, gps_speed_sigma=0.3, gps_heading_sigma_deg=3.0, accel_sigma=0.3,
                           gyro_sigma=0.01, obd_speed_sigma_kmh=1.0)
    comp = run(syn.circle(), "complementary", noise)
    ekf = run(syn.circle(), "ekf", noise)
    assert ekf["max_pos"] <= comp["max_pos"]
    assert ekf["max_psi"] <= comp["max_psi"]
    # Troca documentada: o estado de viés do acelerômetro (robustez em rampas) deixa o pior
    # caso de velocidade do EKF em pista plana um pouco acima do complementar.
    assert ekf["max_v"] < 0.3


def test_gyro_bias_is_estimated_while_stopped_and_removed() -> None:
    sc = syn.full_session()  # começa parado por 3 s
    r = run(sc, "ekf", syn.NoiseModel(gyro_bias_z=0.03))
    cal = r["pipeline"].transformer.calibration
    assert cal.gyro_bias[2] == pytest.approx(0.03, abs=1e-3)
    assert r["max_psi"] < 0.05


@pytest.mark.parametrize("unit", ["km/h", "m/s"])
def test_obd_speed_unit_is_configurable(unit: str) -> None:
    s = make_settings(obd_speed_unit=unit, estimator_type="ekf")
    p = VehiclePipeline(s)
    stream = syn.generate_packets(syn.straight(duration=5.0, speed=20.0), obd_unit=unit, include=("obd", "imu"))
    for pkt in stream.packets:
        p.ingest(parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, 10_000), 0)
    assert p.estimator.state().v == pytest.approx(20.0, abs=0.1)


def test_repeated_slow_sensor_readings_are_deduplicated() -> None:
    s = make_settings()
    p = VehiclePipeline(s)
    stream = syn.generate_packets(syn.straight(duration=4.0), repeat_slow_sensors=True)
    for pkt in stream.packets:
        p.ingest(parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, 10_000), 0)
    snap = p.health.snapshot(0)
    assert snap["gps"]["duplicates"] > 100 and snap["obd"]["duplicates"] > 100
    assert snap["gps"]["accepted"] == 21  # 5 Hz × 4 s + 1


@pytest.mark.parametrize("missing", [("gps",), ("obd",), ("imu",), ("gps", "obd")])
def test_missing_sensors_do_not_stop_estimation(missing: tuple[str, ...]) -> None:
    include = tuple(k for k in ("gps", "imu", "obd") if k not in missing)
    s = make_settings()
    p = VehiclePipeline(s)
    stream = syn.generate_packets(syn.straight(duration=5.0, speed=10.0), include=include)
    for pkt in stream.packets:
        parsed = parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, 10_000)
        p.ingest(parsed, 0)
    st = p.estimator.state()
    assert st is not None
    if "gps" in missing:
        assert not st.position_valid  # sem GPS a posição absoluta não é observável
    else:
        assert st.position_valid
    if "obd" not in missing or "gps" not in missing:
        assert st.v == pytest.approx(10.0, abs=0.3)


def test_out_of_order_packets_are_reordered_within_window() -> None:
    s = make_settings(reorder_window_ms=200)
    p = VehiclePipeline(s)
    stream = syn.generate_packets(syn.straight(duration=3.0))
    pkts = stream.packets[:]
    for i in range(0, len(pkts) - 3, 4):  # troca pares adjacentes (atraso de 20 ms)
        pkts[i], pkts[i + 1] = pkts[i + 1], pkts[i]
    for pkt in pkts:
        p.ingest(parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, 10_000), 0)
    p.flush()
    assert p.buffer.late == 0
    assert p.estimator.out_of_order == 0


def test_messages_later_than_window_are_classified_late() -> None:
    s = make_settings(reorder_window_ms=50)
    p = VehiclePipeline(s)
    stream = syn.generate_packets(syn.straight(duration=3.0))
    delayed = stream.packets[10]
    rest = stream.packets[:10] + stream.packets[11:60]
    for pkt in rest:
        p.ingest(parse_vehicle_packet(pkt, "session_001", s.min_valid_timestamp_ms, 10_000), 0)
    res = p.ingest(parse_vehicle_packet(delayed, "session_001", s.min_valid_timestamp_ms, 10_000), 0)
    assert any(reason == "late" for _, _, reason in res.rejected)
    assert p.health.snapshot(0)["imu"]["late"] >= 1
