"""Ferramenta de reprodução de percursos gravados pelo simulador do Inmetro (``readable.csv``).

O CSV de teste é gerado no formato exato do ``simulate.py`` (``;``, ``vel`` como tupla) a partir de
uma trajetória sintética conhecida, posicionada no mundo do BeamNG perto do spawn do Inmetro.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from app.simulator.frames import SimFrameMapping
from tests.conftest import make_settings
from tests.support import synthetic as syn
from tools.beamng_replay import (
    ReplayError,
    ReplayNoise,
    TruthTrack,
    build_packets,
    evaluate,
    main,
    parse_vector,
    read_beamng_csv,
)

SPAWN = (111.048, 245.349, 23.921)  # spawn dos circuitos em config.py do simulador


def write_csv(path: Path, sc: syn.Scenario, hz: float, pitch_deg: float = 0.0, rotation: float = 0.0) -> None:
    truth = syn.simulate_truth(sc)
    step = int(round(1000 / hz))
    c, s = math.cos(rotation), math.sin(rotation)
    with open(path, "w", encoding="utf-8") as f:
        f.write("time;step;angle;posX;posY;posZ;fuel;brake_input;throttle;vel\n")
        for i, tr in enumerate(truth[::step]):
            # mundo = R(rot)·ENU + spawn ; velocidade no referencial do mundo (como vehicle.state['vel'])
            x = c * tr.x - s * tr.y + SPAWN[0]
            y = s * tr.x + c * tr.y + SPAWN[1]
            vx, vy = tr.v * math.cos(tr.psi), tr.v * math.sin(tr.psi)
            vel = (c * vx - s * vy, s * vx + c * vy, 0.0)
            f.write(f"{tr.t_ms / 1000:.3f};{i};{pitch_deg};{x};{y};{SPAWN[2]};0.8;0.0;0.2;{vel}\n")


def test_parse_vector_formats() -> None:
    assert parse_vector("(1.5, -2, 3e-1)") == (1.5, -2.0, 0.3)
    assert parse_vector("[0.0 1.0 2.0]") == (0.0, 1.0, 2.0)
    with pytest.raises(ReplayError):
        parse_vector("(1, 2)")


def test_reads_simulator_csv_format(tmp_path: Path) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.straight(duration=3.0, speed=3.33), hz=20)
    rows = read_beamng_csv(p)
    assert len(rows) == 61 and rows[0].x == pytest.approx(SPAWN[0])
    bad = tmp_path / "bad.csv"
    bad.write_text("time;posX\n1;2\n")
    with pytest.raises(ReplayError):
        read_beamng_csv(bad)


@pytest.mark.parametrize("rotation_deg", [0.0, 37.0])
def test_truth_track_recovers_heading_yaw_rate_and_world_to_enu(tmp_path: Path, rotation_deg: float) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.circle(duration=20.0, speed=3.33, radius=15.0), hz=20, rotation=math.radians(rotation_deg))
    mapping = SimFrameMapping(math.radians(rotation_deg), SPAWN[0], SPAWN[1])
    track = TruthTrack(read_beamng_csv(p), mapping, 0.02)
    mid = track.samples[len(track.samples) // 2]
    assert mid.v == pytest.approx(3.33, abs=1e-3)
    assert mid.r == pytest.approx(3.33 / 15.0, abs=2e-3)
    assert mid.ay == pytest.approx(3.33**2 / 15.0, abs=0.01)
    first = track.samples[0]
    assert (first.e, first.n) == pytest.approx((0.0, 0.0), abs=1e-6)  # spawn ↦ origem ENU


def test_packets_follow_app_contract_and_include_ramp_gravity(tmp_path: Path) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.straight(duration=2.0, speed=3.0), hz=20, pitch_deg=5.0)
    settings = make_settings(sim_origin_x=SPAWN[0], sim_origin_y=SPAWN[1])
    track = TruthTrack(read_beamng_csv(p), SimFrameMapping(0.0, SPAWN[0], SPAWN[1]), 0.02)
    pkts = build_packets(track, settings, "replay_001", "hb20")
    from app.ingestion.parser import parse_vehicle_packet

    parsed = parse_vehicle_packet(pkts[0], "replay_001", settings.min_valid_timestamp_ms, 10_000)
    assert parsed.gps and parsed.imu and parsed.obd and not parsed.sensor_errors
    acc = pkts[10]["imu"]["accelerometer"]
    assert acc["x"] == pytest.approx(9.80665 * math.sin(math.radians(5.0)), abs=1e-6)  # rampa de 5°
    assert pkts[0]["obd"]["speed"] == pytest.approx(3.0 * 3.6)  # km/h por padrão
    assert len(pkts) == 101 and sum("gps" in q for q in pkts) == 11


@pytest.mark.parametrize("estimator", ["complementary", "ekf"])
def test_offline_evaluation_on_campus_circuit(tmp_path: Path, estimator: str) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.curve_from_rest(duration=30.0, speed=3.33, radius=12.0), hz=20)
    settings = make_settings(estimator_type=estimator, sim_origin_x=SPAWN[0], sim_origin_y=SPAWN[1])
    track = TruthTrack(read_beamng_csv(p), SimFrameMapping(0.0, SPAWN[0], SPAWN[1]), 0.02)
    report = evaluate(build_packets(track, settings, "replay_001", "hb20"), track, settings)
    assert not report["low_rate_warning"]
    assert report["position_error_m"]["max"] < 0.5
    assert report["speed_error_mps"]["mean"] < 0.1
    assert report["heading_error_rad"]["p95"] < 0.1


def test_evaluation_with_georeferenced_origin(tmp_path: Path) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.curve_from_rest(duration=20.0, speed=3.33, radius=15.0), hz=20)
    settings = make_settings(enu_origin_latitude=-22.6, enu_origin_longitude=-43.3,
                             sim_origin_x=SPAWN[0], sim_origin_y=SPAWN[1])
    track = TruthTrack(read_beamng_csv(p), SimFrameMapping(0.0, SPAWN[0], SPAWN[1]), 0.02)
    report = evaluate(build_packets(track, settings, "replay_001", "hb20"), track, settings)
    assert report["position_error_m"]["max"] < 0.5


def test_low_rate_csv_is_flagged(tmp_path: Path) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.straight(duration=10.0, speed=3.33), hz=1)  # taxa atual do simulate.py
    settings = make_settings()
    track = TruthTrack(read_beamng_csv(p), SimFrameMapping(), 0.02)
    report = evaluate(build_packets(track, settings, "replay_001", "hb20"), track, settings)
    assert report["low_rate_warning"] is True


def test_cli_writes_packets_and_report(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    p = tmp_path / "readable.csv"
    out = tmp_path / "pacotes.jsonl"
    write_csv(p, syn.straight(duration=3.0, speed=3.33), hz=20)
    assert main([str(p), "--out", str(out), "--evaluate", "--noise"]) == 0
    lines = out.read_text().splitlines()
    assert json.loads(lines[0])["session_id"] == "replay_001"
    report = json.loads(capsys.readouterr().out)
    assert report["packets"] == len(lines)


def test_up_and_down_ramps_with_noise_keep_speed_accurate(tmp_path: Path) -> None:
    """Circuito tipo c2 (sobe/desce o prédio 20): pitch variável de ±6° com ruído de smartphone/OBD."""
    p = tmp_path / "readable.csv"
    write_csv(p, syn.curve_from_rest(duration=60.0, speed=3.33, radius=12.0), hz=20)
    lines = p.read_text().splitlines()
    out = [lines[0]]
    for ln in lines[1:]:
        f = ln.split(";")
        t = float(f[1]) / 20.0
        f[2] = str(6.0 * math.sin(2 * math.pi * t / 20.0) if t > 8 else 0.0)
        out.append(";".join(f))
    p.write_text("\n".join(out) + "\n")
    settings = make_settings(sim_origin_x=SPAWN[0], sim_origin_y=SPAWN[1])
    track = TruthTrack(read_beamng_csv(p), SimFrameMapping(0.0, SPAWN[0], SPAWN[1]), 0.02)
    noise = ReplayNoise(1.5, 0.3, 3.0, 0.2, 0.01, 1.0)
    report = evaluate(build_packets(track, settings, "replay_001", "hb20", noise=noise), track, settings)
    assert report["speed_error_mps"]["mean"] < 0.2
    assert report["position_error_m"]["mean"] < 0.6


def test_obd_noise_is_quantized_and_zero_when_stopped(tmp_path: Path) -> None:
    p = tmp_path / "readable.csv"
    write_csv(p, syn.full_session(duration=8.0), hz=20)
    track = TruthTrack(read_beamng_csv(p), SimFrameMapping(), 0.02)
    pkts = build_packets(track, make_settings(), "s", "v", noise=ReplayNoise(obd_speed_sigma_kmh=1.0))
    speeds = [q["obd"]["speed"] for q in pkts if "obd" in q]
    assert all(v == int(v) for v in speeds)
    assert speeds[0] == 0.0 and speeds[5] == 0.0  # parado nos 3 s iniciais
