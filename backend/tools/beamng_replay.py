"""Reprodução de percursos gravados pelo simulador do Inmetro como se fossem o veículo real.

Lê o ``readable.csv`` gerado por ``simulate.py`` (colunas ``time;step;angle;posX;posY;posZ;...;vel``,
com ``vel`` = vetor ``(vx, vy, vz)`` do ``vehicle.state`` em m/s no referencial do mundo) e gera
pacotes no **formato exato do app** (proposta §4.1): GPS, IMU e OBD com timestamps de aquisição.
O percurso foi produzido pela física do BeamNG.tech (IA dirigindo o HB20), o que permite avaliar
o estimador e a trajetória do backend com uma verdade de campo fisicamente plausível.

Usos::

    # Avalia o estimador offline (sem servidor) e imprime um resumo JSON
    python -m tools.beamng_replay data/s_20261204_0900/readable.csv --evaluate

    # Gera os pacotes em JSON Lines
    python -m tools.beamng_replay readable.csv --out pacotes.jsonl

    # Envia em tempo real para um backend em execução (requer o pacote ``websockets``)
    python -m tools.beamng_replay readable.csv --send ws://127.0.0.1:8000/ws/vehicle/replay_001

Conversões (todas documentadas no README):

* mundo do BeamNG → ENU pelo inverso de ``BVT_SIM_ORIGIN_*``/``BVT_SIM_ROTATION_DEG``;
* ENU → lat/lon pela origem ``BVT_ENU_ORIGIN_*`` (se ausente, uma origem sintética é usada e as
  coordenadas absolutas não têm significado geográfico, apenas relativo);
* rumo = direção da velocidade horizontal (retido abaixo de 0,5 m/s); Yaw Rate e aceleração
  longitudinal por diferenças centrais; aceleração lateral = v·r;
* acelerômetro no referencial do veículo **com a gravidade** e com a componente do pitch
  (coluna ``angle``, graus, positivo = nariz para cima): ``f_x = a_x + g·sen θ``, ``f_z = g·cos θ``,
  reproduzindo o efeito das rampas (circuito c2) sobre a IMU real.

Limitação: o ``simulate.py`` atual grava a cerca de 1 Hz (``SIM_STEP_SLEEP = 1.0``); as derivadas
ficam grosseiras. Para avaliações úteis, grave a ≥ 20 Hz.
"""

from __future__ import annotations

import argparse
import asyncio
import bisect
import csv
import json
import math
import random
import re
import sys
import time
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from app.config import Settings
from app.core.clock import ManualClock
from app.core.mathutils import angle_diff, wrap_angle
from app.core.session import Session
from app.processing.geodesy import EnuOrigin
from app.simulator.frames import SimFrameMapping
from app.storage.repository import NullRepository

# Origem usada quando BVT_ENU_ORIGIN_* não está configurado (apenas para gerar lat/lon válidas).
SYNTHETIC_ORIGIN = EnuOrigin(0.0, 0.0, 0.0)
HEADING_HOLD_SPEED = 0.5
_NUM = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")


class ReplayError(ValueError):
    pass


@dataclass(frozen=True, slots=True)
class BeamngRow:
    t: float  # s (época Unix; coluna ``time`` do simulate.py)
    x: float
    y: float
    z: float
    pitch_deg: float
    vx: float
    vy: float
    vz: float


def parse_vector(text: str) -> tuple[float, float, float]:
    nums = [float(n) for n in _NUM.findall(text)]
    if len(nums) != 3:
        raise ReplayError(f"vetor de velocidade inválido: {text!r}")
    return nums[0], nums[1], nums[2]


def read_beamng_csv(path: str | Path) -> list[BeamngRow]:
    """Lê o ``readable.csv`` do simulador (separador ``;``)."""
    rows: list[BeamngRow] = []
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f, delimiter=";")
        required = {"time", "posX", "posY", "posZ", "vel"}
        missing = required - set(reader.fieldnames or [])
        if missing:
            raise ReplayError(f"colunas ausentes no CSV: {sorted(missing)}")
        for line in reader:
            try:
                vx, vy, vz = parse_vector(line["vel"])
                row = BeamngRow(float(line["time"]), float(line["posX"]), float(line["posY"]), float(line["posZ"]),
                                float(line.get("angle") or 0.0), vx, vy, vz)
            except (TypeError, ValueError) as exc:
                raise ReplayError(f"linha inválida {reader.line_num}: {exc}") from exc
            if rows and row.t <= rows[-1].t:
                continue  # timestamps repetidos/retrocedendo são descartados
            rows.append(row)
    if len(rows) < 2:
        raise ReplayError("o CSV precisa de pelo menos duas linhas válidas")
    return rows


@dataclass(frozen=True, slots=True)
class TruthSample:
    t: float
    e: float
    n: float
    u: float
    psi: float
    v: float
    r: float
    ax: float
    ay: float
    pitch: float


class TruthTrack:
    """Verdade de campo em ENU reamostrada em uma grade regular ``dt``."""

    def __init__(self, rows: Sequence[BeamngRow], mapping: SimFrameMapping, dt: float) -> None:
        self.dt = dt
        self.median_input_dt = sorted(b.t - a.t for a, b in zip(rows, rows[1:], strict=False))[(len(rows) - 1) // 2]
        ts = [r.t for r in rows]
        enu = [mapping.sim_to_enu(r.x, r.y) for r in rows]
        vel = [mapping.vec_sim_to_enu(r.vx, r.vy) for r in rows]

        def interp(t: float, values: Sequence[float]) -> float:
            i = min(max(bisect.bisect_right(ts, t), 1), len(ts) - 1)
            w = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
            return values[i - 1] + w * (values[i] - values[i - 1])

        grid = [ts[0] + k * dt for k in range(int((ts[-1] - ts[0]) / dt) + 1)]
        es = [interp(t, [p[0] for p in enu]) for t in grid]
        ns = [interp(t, [p[1] for p in enu]) for t in grid]
        us = [interp(t, [r.z for r in rows]) for t in grid]
        ves = [interp(t, [v[0] for v in vel]) for t in grid]
        vns = [interp(t, [v[1] for v in vel]) for t in grid]
        pitches = [math.radians(interp(t, [r.pitch_deg for r in rows])) for t in grid]
        speeds = [math.hypot(a, b) for a, b in zip(ves, vns, strict=True)]

        psis: list[float] = []
        last = 0.0
        for k in range(len(grid)):
            if speeds[k] >= HEADING_HOLD_SPEED:
                last = math.atan2(vns[k], ves[k])
            elif k + 1 < len(grid) and not psis:
                # parado no início: usa o primeiro rumo em movimento
                nxt = next((math.atan2(vns[j], ves[j]) for j in range(k, len(grid)) if speeds[j] >= HEADING_HOLD_SPEED),
                           0.0)
                last = nxt
            psis.append(last)
        unwrapped = [psis[0]]
        for p in psis[1:]:
            unwrapped.append(unwrapped[-1] + angle_diff(p, unwrapped[-1]))

        def central(vals: Sequence[float], k: int) -> float:
            if len(vals) < 2:
                return 0.0
            a, b = max(k - 1, 0), min(k + 1, len(vals) - 1)
            return (vals[b] - vals[a]) / ((b - a) * dt)

        self.samples = []
        for k, t in enumerate(grid):
            r = central(unwrapped, k)
            self.samples.append(TruthSample(t, es[k], ns[k], us[k], wrap_angle(unwrapped[k]), speeds[k], r,
                                            central(speeds, k), speeds[k] * r, pitches[k]))
        self._ts = [s.t for s in self.samples]

    def at(self, t: float) -> TruthSample:
        k = min(max(int(round((t - self._ts[0]) / self.dt)), 0), len(self.samples) - 1)
        return self.samples[k]


@dataclass(frozen=True, slots=True)
class ReplayNoise:
    gps_pos_sigma: float = 0.0
    gps_speed_sigma: float = 0.0
    gps_heading_sigma_deg: float = 0.0
    accel_sigma: float = 0.0
    gyro_sigma: float = 0.0
    obd_speed_sigma_kmh: float = 0.0
    horizontal_accuracy: float = 3.0
    seed: int = 1


def build_packets(
    track: TruthTrack,
    settings: Settings,
    session_id: str,
    vehicle_id: str,
    imu_hz: float = 50.0,
    gps_hz: float = 5.0,
    obd_hz: float = 10.0,
    noise: ReplayNoise | None = None,
    start_ms: int | None = None,
) -> list[dict[str, Any]]:
    """Gera pacotes no formato do app a partir da verdade reamostrada."""
    noise = noise or ReplayNoise()
    rng = random.Random(noise.seed)
    fixed = settings.fixed_enu_origin
    origin = EnuOrigin(*fixed) if fixed is not None else SYNTHETIC_ORIGIN
    g = settings.gravity_mps2
    t0 = track.samples[0].t
    base_ms = start_ms if start_ms is not None else int(round(t0 * 1000))
    period_ms = int(round(1000 / imu_hz))
    gps_every = max(1, int(round(imu_hz / gps_hz)))
    obd_every = max(1, int(round(imu_hz / obd_hz)))
    obd_kmh = settings.obd_speed_unit == "km/h"
    packets = []
    duration = track.samples[-1].t - t0
    for seq in range(int(duration * imu_hz) + 1):
        ts = base_ms + seq * period_ms
        s = track.at(t0 + seq * period_ms / 1000.0)
        pkt: dict[str, Any] = {
            "session_id": session_id,
            "vehicle_id": vehicle_id,
            "sequence": seq,
            "imu": {
                "timestamp": ts,
                "accelerometer": {
                    "x": s.ax + g * math.sin(s.pitch) + rng.gauss(0, noise.accel_sigma),
                    "y": s.ay + rng.gauss(0, noise.accel_sigma),
                    "z": g * math.cos(s.pitch) + rng.gauss(0, noise.accel_sigma),
                },
                "gyroscope": {
                    "x": rng.gauss(0, noise.gyro_sigma),
                    "y": rng.gauss(0, noise.gyro_sigma),
                    "z": s.r + rng.gauss(0, noise.gyro_sigma),
                },
            },
        }
        if seq % gps_every == 0:
            lat, lon, alt = origin.from_enu(s.e + rng.gauss(0, noise.gps_pos_sigma),
                                            s.n + rng.gauss(0, noise.gps_pos_sigma), s.u)
            pkt["gps"] = {
                "timestamp": ts,
                "latitude": lat,
                "longitude": lon,
                "altitude": alt,
                "speed": max(0.0, s.v + rng.gauss(0, noise.gps_speed_sigma)),
                "heading": ((90.0 - math.degrees(s.psi)) + rng.gauss(0, noise.gps_heading_sigma_deg)) % 360.0,
                "horizontal_accuracy": noise.horizontal_accuracy,
            }
        if seq % obd_every == 0:
            v_kmh = max(0.0, s.v * 3.6 + rng.gauss(0, noise.obd_speed_sigma_kmh))
            if noise.obd_speed_sigma_kmh > 0:
                # Como o PID 0x0D real: inteiro em km/h e exatamente 0 com o veículo parado.
                v_kmh = 0.0 if s.v < 0.05 else float(round(v_kmh))
            pkt["obd"] = {"timestamp": ts, "speed": v_kmh if obd_kmh else v_kmh / 3.6}
        packets.append(pkt)
    return packets


def evaluate(packets: Iterable[dict[str, Any]], track: TruthTrack, settings: Settings,
             latency_ms: int = 30) -> dict[str, Any]:
    """Executa uma sessão offline e compara o estado estimado com a verdade do BeamNG."""
    pkts = list(packets)
    clock = ManualClock(pkts[0]["imu"]["timestamp"])
    sess = Session(pkts[0]["session_id"], settings, clock, NullRepository())
    base_ms = pkts[0]["imu"]["timestamp"]
    t0 = track.samples[0].t
    pos, psi, vel = [], [], []
    origin_offset: tuple[float, float] | None = None
    for p in pkts:
        clock.set(p["imu"]["timestamp"] + latency_ms)
        sess.handle_vehicle_message(p)
        st = sess.pipeline.estimator.state()
        if st is None or not st.position_valid:
            continue
        truth = track.at(t0 + (st.t_ms - base_ms) / 1000.0)
        if origin_offset is None and settings.fixed_enu_origin is None:
            # Sem origem fixa, o ENU da sessão nasce no 1º fix: alinha a verdade a ele.
            o = sess.pipeline.normalizer.origin
            assert o is not None
            e0, n0, _ = SYNTHETIC_ORIGIN.to_enu(o.latitude, o.longitude, o.altitude)
            origin_offset = (e0, n0)
        de, dn = origin_offset or (0.0, 0.0)
        pos.append(math.hypot(st.x - (truth.e - de), st.y - (truth.n - dn)))
        vel.append(abs(st.v - truth.v))
        if st.heading_valid and truth.v >= HEADING_HOLD_SPEED:
            psi.append(abs(angle_diff(st.psi, truth.psi)))

    def stats(xs: list[float]) -> dict[str, float | int | None]:
        if not xs:
            return {"n": 0, "mean": None, "rms": None, "max": None, "p95": None}
        srt = sorted(xs)
        return {"n": len(xs), "mean": sum(xs) / len(xs), "rms": math.sqrt(sum(x * x for x in xs) / len(xs)),
                "max": srt[-1], "p95": srt[int(0.95 * (len(srt) - 1))]}

    return {
        "packets": len(pkts),
        "input_median_dt_s": track.median_input_dt,
        "low_rate_warning": track.median_input_dt > 0.1,
        "estimator": settings.estimator_type,
        "position_error_m": stats(pos),
        "speed_error_mps": stats(vel),
        "heading_error_rad": stats(psi),
        "trajectory_points": len(sess.pipeline.trajectory),
    }


async def send_realtime(uri: str, packets: Sequence[dict[str, Any]], realign_to_now: bool = True) -> int:
    """Envia os pacotes respeitando os intervalos originais (timestamps realinhados para agora)."""
    import websockets  # dependência de desenvolvimento

    shift = int(time.time() * 1000) - packets[0]["imu"]["timestamp"] if realign_to_now else 0
    async with websockets.connect(uri) as ws:
        start = time.monotonic()
        t0 = packets[0]["imu"]["timestamp"]
        for p in packets:
            q = json.loads(json.dumps(p))
            for k in ("gps", "imu", "obd"):
                if k in q:
                    q[k]["timestamp"] += shift
            delay = (p["imu"]["timestamp"] - t0) / 1000.0 - (time.monotonic() - start)
            if delay > 0:
                await asyncio.sleep(delay)
            await ws.send(json.dumps(q))
    return len(packets)


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("csv", help="readable.csv gerado pelo simulate.py")
    ap.add_argument("--session-id", default="replay_001")
    ap.add_argument("--vehicle-id", default="hb20_replay")
    ap.add_argument("--imu-hz", type=float, default=50.0)
    ap.add_argument("--gps-hz", type=float, default=5.0)
    ap.add_argument("--obd-hz", type=float, default=10.0)
    ap.add_argument("--noise", action="store_true", help="adiciona ruído típico de smartphone/OBD")
    ap.add_argument("--out", help="grava os pacotes em JSON Lines")
    ap.add_argument("--evaluate", action="store_true", help="avalia o estimador offline")
    ap.add_argument("--send", metavar="WS_URL", help="envia em tempo real para /ws/vehicle/{session_id}")
    args = ap.parse_args(argv)

    settings = Settings()
    mapping = SimFrameMapping(math.radians(settings.sim_rotation_deg), settings.sim_origin_x, settings.sim_origin_y)
    rows = read_beamng_csv(args.csv)
    track = TruthTrack(rows, mapping, 1.0 / args.imu_hz)
    if track.median_input_dt > 0.1:
        print(f"[aviso] CSV gravado a ~{1 / track.median_input_dt:.1f} Hz; derivadas (r, ax) ficam grosseiras. "
              "Grave a >= 20 Hz para avaliar o backend.", file=sys.stderr)
    noise = ReplayNoise(1.5, 0.3, 3.0, 0.2, 0.01, 1.0) if args.noise else None
    packets = build_packets(track, settings, args.session_id, args.vehicle_id, args.imu_hz, args.gps_hz,
                            args.obd_hz, noise)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            for p in packets:
                f.write(json.dumps(p) + "\n")
        print(f"{len(packets)} pacotes gravados em {args.out}", file=sys.stderr)
    if args.evaluate:
        print(json.dumps(evaluate(packets, track, settings), indent=2, ensure_ascii=False))
    if args.send:
        n = asyncio.run(send_realtime(args.send, packets))
        print(f"{n} pacotes enviados para {args.send}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
