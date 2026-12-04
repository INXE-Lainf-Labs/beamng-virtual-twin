"""Gerador de dados sintéticos com verdade de campo conhecida.

Simula um veículo com perfis de velocidade ``v(t)`` e Yaw Rate ``r(t)``
integrados finamente (passo de 1 ms) e produz pacotes no formato exato do
contrato do app (proposta §4.1). Serve **apenas para testes**: não substitui o
app Flutter nem representa a física do BeamNG.tech.
"""

from __future__ import annotations

import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field

from app.processing.geodesy import EnuOrigin

ORIGIN = EnuOrigin(-22.8597, -43.2302, 10.0)  # coordenada ilustrativa (Rio de Janeiro)
G = 9.80665
T0_MS = 1_794_950_000_000


@dataclass(slots=True)
class TruthSample:
    t_ms: int
    x: float
    y: float
    psi: float
    v: float
    r: float
    ax: float
    ay: float


@dataclass(slots=True)
class Scenario:
    duration_s: float
    speed: Callable[[float], float]
    yaw_rate: Callable[[float], float]
    psi0: float = 0.0
    name: str = "scenario"


def stationary(duration: float = 10.0) -> Scenario:
    return Scenario(duration, lambda t: 0.0, lambda t: 0.0, 0.3, "stationary")


def straight(duration: float = 20.0, speed: float = 15.0, psi0: float = 0.5) -> Scenario:
    return Scenario(duration, lambda t: speed, lambda t: 0.0, psi0, "straight")


def circle(duration: float = 30.0, speed: float = 10.0, radius: float = 50.0) -> Scenario:
    return Scenario(duration, lambda t: speed, lambda t: speed / radius, 0.0, f"circle_r{radius}")


def accelerate(duration: float = 15.0, v0: float = 0.0, accel: float = 2.0, v_max: float = 25.0) -> Scenario:
    return Scenario(duration, lambda t: min(v0 + accel * t, v_max), lambda t: 0.0, 1.0, "accelerate")


def brake(duration: float = 10.0, v0: float = 20.0, decel: float = 3.0) -> Scenario:
    return Scenario(duration, lambda t: max(v0 - decel * t, 0.0), lambda t: 0.0, -1.0, "brake")


def s_curve(duration: float = 40.0, speed: float = 12.0) -> Scenario:
    return Scenario(duration, lambda t: speed, lambda t: 0.25 * math.sin(2 * math.pi * t / 20.0), 0.0, "s_curve")


def curve_from_rest(duration: float = 40.0, speed: float = 10.0, radius: float = 30.0) -> Scenario:
    """Parte do repouso, acelera em reta e entra numa curva de raio constante."""

    def v(t: float) -> float:
        return 0.0 if t < 2 else min(2.0 * (t - 2), speed)

    def r(t: float) -> float:
        return v(t) / radius if t >= 10 else 0.0

    return Scenario(duration, v, r, 0.4, f"curve_from_rest_r{radius}")


def full_session(duration: float = 60.0) -> Scenario:
    def v(t: float) -> float:
        if t < 3:
            return 0.0
        if t < 13:
            return 1.5 * (t - 3)
        if t < 45:
            return 15.0
        return max(15.0 - 2.0 * (t - 45), 0.0)

    def r(t: float) -> float:
        if 18 <= t < 28:
            return 0.15
        if 32 <= t < 38:
            return -0.3
        return 0.0

    return Scenario(duration, v, r, 0.2, "full_session")


def simulate_truth(sc: Scenario, dt_ms: int = 1) -> list[TruthSample]:
    out: list[TruthSample] = []
    x = y = 0.0
    psi = sc.psi0
    n = int(sc.duration_s * 1000 / dt_ms)
    h = dt_ms / 1000.0
    for k in range(n + 1):
        t = k * h
        v = sc.speed(t)
        r = sc.yaw_rate(t)
        ax = (sc.speed(t + 1e-3) - sc.speed(max(t - 1e-3, 0.0))) / (t + 1e-3 - max(t - 1e-3, 0.0))
        out.append(TruthSample(T0_MS + k * dt_ms, x, y, psi, v, r, ax, v * r))
        # integração com ponto médio (verdade de referência precisa)
        vm = sc.speed(t + h / 2)
        psim = psi + sc.yaw_rate(t) * h / 2
        x += vm * math.cos(psim) * h
        y += vm * math.sin(psim) * h
        psi += sc.yaw_rate(t + h / 2) * h
    return out


@dataclass(slots=True)
class NoiseModel:
    gps_pos_sigma: float = 0.0
    gps_speed_sigma: float = 0.0
    gps_heading_sigma_deg: float = 0.0
    accel_sigma: float = 0.0
    gyro_sigma: float = 0.0
    gyro_bias_z: float = 0.0
    obd_speed_sigma_kmh: float = 0.0
    horizontal_accuracy: float = 3.0
    seed: int = 1234


@dataclass(slots=True)
class PacketStream:
    truth: list[TruthSample]
    packets: list[dict]
    truth_by_ms: dict[int, TruthSample] = field(default_factory=dict)


def compass_from_psi(psi: float) -> float:
    return (90.0 - math.degrees(psi)) % 360.0


def generate_packets(
    sc: Scenario,
    session_id: str = "session_001",
    vehicle_id: str = "vehicle_001",
    imu_hz: float = 50.0,
    gps_hz: float = 5.0,
    obd_hz: float = 10.0,
    noise: NoiseModel | None = None,
    repeat_slow_sensors: bool = False,
    obd_unit: str = "km/h",
    include: tuple[str, ...] = ("gps", "imu", "obd"),
) -> PacketStream:
    noise = noise or NoiseModel()
    rng = random.Random(noise.seed)
    truth = simulate_truth(sc)
    by_ms = {s.t_ms: s for s in truth}
    imu_dt = int(round(1000 / imu_hz))
    gps_dt = int(round(1000 / gps_hz))
    obd_dt = int(round(1000 / obd_hz))
    packets: list[dict] = []
    last_gps: dict | None = None
    last_obd: dict | None = None
    seq = 0
    total_ms = int(sc.duration_s * 1000)
    for off in range(0, total_ms + 1, imu_dt):
        s = by_ms[T0_MS + off]
        pkt: dict = {"session_id": session_id, "vehicle_id": vehicle_id, "sequence": seq}
        if "imu" in include:
            pkt["imu"] = {
                "timestamp": s.t_ms,
                "accelerometer": {
                    "x": s.ax + rng.gauss(0, noise.accel_sigma),
                    "y": s.ay + rng.gauss(0, noise.accel_sigma),
                    "z": G + rng.gauss(0, noise.accel_sigma),
                },
                "gyroscope": {
                    "x": rng.gauss(0, noise.gyro_sigma),
                    "y": rng.gauss(0, noise.gyro_sigma),
                    "z": s.r + noise.gyro_bias_z + rng.gauss(0, noise.gyro_sigma),
                },
            }
        if "gps" in include and off % gps_dt == 0:
            e = s.x + rng.gauss(0, noise.gps_pos_sigma)
            n = s.y + rng.gauss(0, noise.gps_pos_sigma)
            lat, lon, alt = ORIGIN.from_enu(e, n, 0.0)
            gps = {
                "timestamp": s.t_ms,
                "latitude": lat,
                "longitude": lon,
                "speed": max(0.0, s.v + rng.gauss(0, noise.gps_speed_sigma)),
                "heading": (compass_from_psi(s.psi) + rng.gauss(0, noise.gps_heading_sigma_deg)) % 360.0,
                "horizontal_accuracy": noise.horizontal_accuracy,
            }
            pkt["gps"] = gps
            last_gps = gps
        elif "gps" in include and repeat_slow_sensors and last_gps is not None:
            pkt["gps"] = dict(last_gps)
        if "obd" in include and off % obd_dt == 0:
            v_kmh = max(0.0, s.v * 3.6 + rng.gauss(0, noise.obd_speed_sigma_kmh))
            obd = {
                "timestamp": s.t_ms,
                "speed": v_kmh if obd_unit == "km/h" else v_kmh / 3.6,
                "rpm": 800 + 120 * s.v,
                "throttle_position": 20,
            }
            pkt["obd"] = obd
            last_obd = obd
        elif "obd" in include and repeat_slow_sensors and last_obd is not None:
            pkt["obd"] = dict(last_obd)
        packets.append(pkt)
        seq += 1
    return PacketStream(truth, packets, by_ms)


def shift_packets(packets: list[dict], new_t0_ms: int) -> list[dict]:
    """Desloca todos os timestamps de aquisição para começar em ``new_t0_ms`` (testes em tempo real)."""
    delta = new_t0_ms - T0_MS
    out = []
    for p in packets:
        q = dict(p)
        for k in ("gps", "imu", "obd"):
            if k in q:
                q[k] = dict(q[k], timestamp=q[k]["timestamp"] + delta)
        out.append(q)
    return out
