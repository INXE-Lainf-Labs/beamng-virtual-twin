"""Fases 4, 6 e 7 — sincronização real ↔ virtual em malha fechada (sem rede).

O veículo virtual é um modelo cinemático **de teste** (``tests/support``); os
resultados validam a lógica de controle e sincronização do backend, não a
física do BeamNG.tech.
"""

from __future__ import annotations

from collections import Counter

import pytest

from tests.conftest import make_settings
from tests.support import synthetic as syn
from tests.support.closed_loop import run_closed_loop, summarize


def test_full_session_tracking() -> None:
    r = run_closed_loop(make_settings(), syn.full_session())
    s = summarize(r.errors)
    assert s["n"] > 500
    assert s["pos_mean"] < 2.0 and s["pos_max"] < 4.0
    assert s["lat_max"] < 2.5
    assert s["ev_mean"] < 0.5
    modes = Counter(c["mode"] for c in r.commands)
    assert modes["track"] > 500 and modes["hold"] > 0
    assert r.policy.expired == 0
    # Indicadores registrados na sessão
    ind = r.session.metrics_report()["indicators"]
    for key in ("position_error_m", "speed_error_mps", "heading_error_rad", "yaw_rate_error_rad_s",
                "lateral_accel_error_mps2", "longitudinal_accel_error_mps2", "simulation_step_s",
                "control_cycle_ms", "backend_processing_ms"):
        assert ind[key]["count"] > 0, key


@pytest.mark.parametrize("radius", [60.0, 30.0, 15.0])
def test_curves_from_rest(radius: float) -> None:
    speed = 10.0 if radius >= 30 else 6.0
    r = run_closed_loop(make_settings(), syn.curve_from_rest(speed=speed, radius=radius))
    s = summarize(r.errors, skip_s=12.0)
    assert s["lat_max"] < 2.0
    assert s["pos_mean"] < 3.0
    assert s["epsi_max"] < 0.35


def test_stationary_vehicle_is_held() -> None:
    r = run_closed_loop(make_settings(), syn.stationary())
    assert all(c["control"]["throttle"] == 0.0 for c in r.commands)
    assert r.vehicle.v == 0.0
    assert Counter(c["mode"] for c in r.commands)["hold"] > 100
    # rumo não observável parado: erro de orientação não é calculado
    assert all(e["epsi"] is None for e in r.errors)


def test_commands_respect_limits_and_never_throttle_and_brake() -> None:
    r = run_closed_loop(make_settings(max_throttle=0.6, max_brake=0.7), syn.full_session())
    for c in r.commands:
        ctl = c["control"]
        assert -1.0 <= ctl["steering"] <= 1.0
        assert 0.0 <= ctl["throttle"] <= 0.6
        assert 0.0 <= ctl["brake"] <= 0.7
        assert not (ctl["throttle"] > 0 and ctl["brake"] > 0)
        assert c["valid_until"] - c["reference_timestamp"] >= 0


def test_command_sequence_is_monotonic_and_contract_compliant() -> None:
    r = run_closed_loop(make_settings(), syn.straight(duration=6.0))
    seqs = [c["sequence"] for c in r.commands]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    for c in r.commands:
        assert c["type"] == "control_command" and c["session_id"] == "session_001"
        assert c["simulation_dt"] == pytest.approx(1 / 60)  # BeamNG do Inmetro: 60 passos/s


def test_explicit_simulation_dt_overrides_steps_per_second() -> None:
    r = run_closed_loop(make_settings(simulation_dt=0.01), syn.straight(duration=2.0))
    assert all(c["simulation_dt"] == pytest.approx(0.01) for c in r.commands)


def test_start_with_spatial_offset_converges() -> None:
    r = run_closed_loop(make_settings(), syn.full_session(), start_offset=(0.0, 3.0))
    s = summarize(r.errors, skip_s=25.0)
    assert s["lat_max"] < 2.0


def test_heavy_latency_still_tracks() -> None:
    r = run_closed_loop(make_settings(max_reference_age_ms=2000), syn.full_session(), vehicle_latency_ms=250)
    s = summarize(r.errors)
    assert s["pos_mean"] < 3.0


def test_first_fix_alignment_of_unreferenced_map() -> None:
    # Mapa não georreferenciado: veículo virtual nasce em (500, −200) no mundo BeamNG.
    settings = make_settings(sim_alignment="first_fix")
    r = run_closed_loop(settings, syn.full_session(), start_offset=(500.0, -200.0))
    assert r.session.frame.aligned
    assert r.session.frame.origin_x == pytest.approx(500.0, abs=0.5)
    assert r.session.frame.origin_y == pytest.approx(-200.0, abs=0.5)
    s = summarize(r.errors)
    assert s["pos_mean"] < 2.0


def test_complementary_estimator_also_closes_the_loop() -> None:
    r = run_closed_loop(make_settings(estimator_type="complementary"), syn.full_session())
    assert summarize(r.errors)["pos_mean"] < 2.5


@pytest.mark.parametrize("radius", [12.0, 25.0])
def test_inmetro_campus_profile_at_12_kmh(radius: float) -> None:
    """Circuitos do campus do Inmetro: HB20 a 12 km/h (padrão do simulate.py) em curvas fechadas."""
    r = run_closed_loop(make_settings(), syn.curve_from_rest(duration=40.0, speed=12 / 3.6, radius=radius))
    s = summarize(r.errors, skip_s=12.0)
    assert s["lat_max"] < 1.3
    assert s["pos_mean"] < 1.5
    assert s["ev_mean"] < 0.3
