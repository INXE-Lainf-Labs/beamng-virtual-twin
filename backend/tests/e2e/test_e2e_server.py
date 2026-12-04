"""Ponta a ponta: servidor uvicorn real (processo separado), clientes WebSocket reais.

Simula uma sessão completa entre os três componentes: app Flutter (cliente de
teste enviando pacotes sintéticos em tempo real), backend real e cliente
BeamNGpy (cliente de teste com modelo cinemático). **Não** é validação física
do BeamNG.tech.
"""

from __future__ import annotations

import asyncio
import json
import os
import socket
import sqlite3
import ssl
import subprocess
import sys
import time
import urllib.request
from collections.abc import Iterator
from pathlib import Path

import pytest
import websockets

from tests.support import synthetic as syn
from tests.support.fake_simulator import CommandPolicy, KinematicVehicle

pytestmark = pytest.mark.e2e
BACKEND_DIR = Path(__file__).resolve().parents[2]


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def start_server(tmp: Path, extra_env: dict[str, str] | None = None) -> tuple[subprocess.Popen, int, Path]:
    port = free_port()
    db = tmp / "e2e.sqlite3"
    env = {k: v for k, v in os.environ.items() if not k.startswith("BVT_")}
    env.update({"BVT_HOST": "127.0.0.1", "BVT_PORT": str(port), "BVT_STORAGE_BACKEND": "sqlite",
                "BVT_SQLITE_PATH": str(db), "BVT_LOG_LEVEL": "WARNING", "BVT_CONTROL_RATE_HZ": "20"})
    env.update(extra_env or {})
    log = open(tmp / "server.log", "w")  # noqa: SIM115
    proc = subprocess.Popen([sys.executable, "-m", "app"], cwd=tmp, env={**env, "PYTHONPATH": str(BACKEND_DIR)},
                            stdout=log, stderr=subprocess.STDOUT)
    return proc, port, db


def wait_ready(url: str, ctx: ssl.SSLContext | None = None, timeout: float = 20.0) -> None:
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1, context=ctx) as r:
                if r.status == 200:
                    return
        except OSError:
            time.sleep(0.1)
    raise RuntimeError("servidor não iniciou")


def stop_server(proc: subprocess.Popen) -> int:
    proc.terminate()  # SIGTERM → encerramento gracioso do uvicorn (lifespan)
    return proc.wait(timeout=20)


@pytest.fixture
def server(tmp_path: Path) -> Iterator[tuple[int, Path, subprocess.Popen]]:
    proc, port, db = start_server(tmp_path)
    try:
        wait_ready(f"http://127.0.0.1:{port}/health")
        yield port, db, proc
    finally:
        if proc.poll() is None:
            stop_server(proc)


async def run_vehicle(uri: str, packets: list[dict]) -> int:
    async with websockets.connect(uri) as ws:
        start = time.time() * 1000
        t0 = packets[0]["imu"]["timestamp"]
        for p in packets:
            delay = (p["imu"]["timestamp"] - t0) - (time.time() * 1000 - start)
            if delay > 0:
                await asyncio.sleep(delay / 1000)
            await ws.send(json.dumps(p))
        return len(packets)


async def run_simulator(uri: str, duration_s: float, car: KinematicVehicle, session_id: str = "e2e_session") -> dict:
    policy = CommandPolicy()
    received: list[dict] = []
    async with websockets.connect(uri) as ws:
        ack = json.loads(await ws.recv())

        async def reader() -> None:
            async for raw in ws:
                msg = json.loads(raw)
                if msg.get("type") == "control_command":
                    received.append(msg)
                    policy.receive(msg)

        task = asyncio.create_task(reader())
        seq = 0
        t_end = time.time() + duration_s
        next_step = time.time()
        while time.time() < t_end:
            now_ms = int(time.time() * 1000)
            car.apply(**policy.current(now_ms))
            car.step(0.01)
            if seq % 2 == 0:
                await ws.send(json.dumps(car.telemetry(session_id, seq // 2, now_ms)))
            seq += 1
            next_step += 0.01
            await asyncio.sleep(max(0.0, next_step - time.time()))
        task.cancel()
    return {"ack": ack, "commands": received, "expired": policy.expired, "applied": policy.applied}


def test_full_session_three_components(server: tuple[int, Path, subprocess.Popen]) -> None:
    port, db, proc = server
    sc = syn.curve_from_rest(duration=12.0, speed=8.0, radius=30.0)
    packets = syn.generate_packets(sc, session_id="e2e_session", vehicle_id="car_e2e").packets
    packets = syn.shift_packets(packets, int(time.time() * 1000) + 300)
    car = KinematicVehicle(yaw=sc.psi0)

    async def main() -> tuple[int, dict]:
        veh = asyncio.create_task(run_vehicle(f"ws://127.0.0.1:{port}/ws/vehicle/e2e_session", packets))
        await asyncio.sleep(0.2)
        sim = asyncio.create_task(run_simulator(f"ws://127.0.0.1:{port}/ws/simulator/e2e_session", 12.5, car))
        return await veh, await sim

    sent, sim = asyncio.run(main())
    assert sent == len(packets)
    assert sim["ack"]["type"] == "connection_ack"
    assert len(sim["commands"]) > 150  # 20 Hz × ~12 s
    modes_ok = [c for c in sim["commands"] if c["control"]["throttle"] > 0]
    assert modes_ok, "o veículo virtual deveria ter sido acelerado"
    assert car.v > 5.0  # acompanhou a referência (8 m/s)

    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/sessions/e2e_session/metrics") as r:
        metrics = json.loads(r.read())
    ind = metrics["indicators"]
    assert metrics["vehicle_sequence"]["lost"] == 0
    assert ind["position_error_m"]["count"] > 50
    assert ind["position_error_m"]["mean"] < 5.0
    assert ind["backend_processing_ms"]["p95_abs"] < 20.0
    # O uvicorn encerra graciosamente (lifespan) e depois repropaga o SIGTERM (código −15).
    assert stop_server(proc) in (0, -15)

    con = sqlite3.connect(db)
    counts = {t: con.execute(f"SELECT COUNT(*) FROM {t} WHERE session_id='e2e_session'").fetchone()[0]
              for t in ("raw_packets", "raw_gps", "raw_imu", "raw_obd", "processed_measurements", "estimated_states",
                        "trajectory_points", "control_commands", "raw_virtual_telemetry", "virtual_states",
                        "sync_errors", "latency_samples", "metrics_snapshots")}
    closed = con.execute("SELECT COUNT(*) FROM sessions WHERE session_id='e2e_session' AND event='closed'").fetchone()[0]
    con.close()
    assert closed == 1  # a sessão foi finalizada no encerramento gracioso (dados descarregados)
    assert counts["raw_packets"] == len(packets)
    assert all(v > 0 for v in counts.values()), counts


def test_wss_with_tls(tmp_path: Path) -> None:
    cert, key = tmp_path / "cert.pem", tmp_path / "key.pem"
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-keyout", str(key), "-out",
                    str(cert), "-days", "1", "-subj", "/CN=localhost", "-addext", "subjectAltName=IP:127.0.0.1"],
                   check=True, capture_output=True)
    proc, port, _ = start_server(tmp_path, {"BVT_TLS_CERTFILE": str(cert), "BVT_TLS_KEYFILE": str(key),
                                            "BVT_AUTH_TOKEN": "token-e2e", "BVT_VEHICLE_SEND_FEEDBACK": "true"})
    ctx = ssl.create_default_context(cafile=str(cert))
    try:
        wait_ready(f"https://127.0.0.1:{port}/health", ctx)

        async def main() -> dict:
            uri = f"wss://127.0.0.1:{port}/ws/vehicle/tls_session?token=token-e2e"
            async with websockets.connect(uri, ssl=ctx) as ws:
                return json.loads(await ws.recv())

        assert asyncio.run(main())["type"] == "connection_ack"

        async def unauthorized() -> None:
            async with websockets.connect(f"wss://127.0.0.1:{port}/ws/vehicle/tls_session", ssl=ctx) as ws:
                await ws.recv()

        # Em um servidor real, fechar antes do accept rejeita o handshake com HTTP 403.
        with pytest.raises(websockets.exceptions.InvalidStatus) as exc:
            asyncio.run(unauthorized())
        assert exc.value.response.status_code == 403
    finally:
        stop_server(proc)


def test_replay_tool_streams_simulator_log_to_real_server(server: tuple[int, Path, subprocess.Popen],
                                                         tmp_path: Path) -> None:
    from app.simulator.frames import SimFrameMapping
    from tests.conftest import make_settings
    from tests.integration.test_beamng_replay import write_csv
    from tools.beamng_replay import TruthTrack, build_packets, read_beamng_csv, send_realtime

    port, _, _ = server
    csv_path = tmp_path / "readable.csv"
    write_csv(csv_path, syn.straight(duration=2.0, speed=3.33), hz=20)
    track = TruthTrack(read_beamng_csv(csv_path), SimFrameMapping(), 0.02)
    packets = build_packets(track, make_settings(), "replay_e2e", "hb20_replay")
    sent = asyncio.run(send_realtime(f"ws://127.0.0.1:{port}/ws/vehicle/replay_e2e", packets))
    assert sent == len(packets)
    time.sleep(0.3)
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/sessions/replay_e2e") as r:
        status = json.loads(r.read())
    assert status["vehicle_id"] == "hb20_replay"
    assert status["estimated_state"]["v"] == pytest.approx(3.33, abs=0.2)
    assert status["reference_age_ms"] is not None
