"""Endpoints WebSocket e REST no servidor ASGI em processo (TestClient).

Os clientes aqui simulam o app Flutter e o cliente BeamNGpy apenas para teste.
"""

from __future__ import annotations

import json
import time

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from app.core.clock import SystemClock
from app.main import create_app
from app.storage.repository import MemoryRepository
from tests.conftest import DATA_DIR, make_settings
from tests.support import synthetic as syn
from tests.support.fake_simulator import KinematicVehicle


def client(**overrides: object) -> tuple[TestClient, MemoryRepository]:
    repo = MemoryRepository()
    app = create_app(make_settings(**overrides), SystemClock(), repo)
    return TestClient(app), repo


def live_packets(duration: float = 2.0, session_id: str = "session_001", vehicle_id: str = "vehicle_001") -> list[dict]:
    pkts = syn.generate_packets(syn.straight(duration=duration, speed=10.0, psi0=0.0), session_id=session_id,
                                vehicle_id=vehicle_id).packets
    return syn.shift_packets(pkts, SystemClock().now_ms() - int(duration * 1000))


class TestVehicleEndpoint:
    def test_stream_packets_and_query_status(self) -> None:
        tc, repo = client()
        with tc:
            with tc.websocket_connect("/ws/vehicle/session_001") as ws:
                for p in live_packets():
                    ws.send_text(json.dumps(p))
            time.sleep(0.05)
            st = tc.get("/api/sessions/session_001").json()
            assert st["vehicle_id"] == "vehicle_001"
            assert st["estimated_state"]["position_valid"]
            assert st["estimated_state"]["v"] == pytest.approx(10.0, abs=0.2)
            assert st["sensors"]["imu"]["accepted"] > 90
            assert not st["vehicle_connected"]
            m = tc.get("/api/sessions/session_001/metrics").json()
            assert m["vehicle_sequence"]["received"] == 101 and m["vehicle_sequence"]["lost"] == 0
            traj = tc.get("/api/sessions/session_001/trajectory?limit=10").json()
            assert traj["count"] == 10 and set(traj["points"][0]) >= {"t", "x", "y", "psi", "v", "kappa", "ax", "ay"}
        assert repo.fetch("raw_packets")

    def test_invalid_messages_do_not_close_connection(self) -> None:
        tc, _ = client(vehicle_send_feedback=True)
        with tc, tc.websocket_connect("/ws/vehicle/session_001") as ws:
            ack = ws.receive_json()
            assert ack["type"] == "connection_ack" and ack["role"] == "vehicle"
            ws.send_text((DATA_DIR / "invalid/truncated_json.json").read_text())
            assert ws.receive_json()["code"] == "invalid_json"
            ws.send_text((DATA_DIR / "invalid/nan_value.json").read_text())
            assert ws.receive_json()["code"] == "invalid_json"
            ws.send_text((DATA_DIR / "invalid/session_mismatch.json").read_text())
            assert ws.receive_json()["code"] == "session_mismatch"
            ws.send_text((DATA_DIR / "valid/vehicle_packet_proposal_example.json").read_text())
            assert ws.receive_json()["type"] == "status"

    def test_binary_frames_are_accepted(self) -> None:
        tc, _ = client()
        with tc:
            with tc.websocket_connect("/ws/vehicle/session_001") as ws:
                ws.send_bytes((DATA_DIR / "valid/vehicle_packet_proposal_example.json").read_bytes())
            time.sleep(0.05)
            assert tc.get("/api/sessions/session_001/metrics").json()["vehicle_sequence"]["received"] == 1

    def test_oversized_message_closes_with_1009(self) -> None:
        tc, _ = client(max_message_bytes=1024)
        with tc, tc.websocket_connect("/ws/vehicle/session_001") as ws:
            ws.send_text(json.dumps({"session_id": "session_001", "pad": "x" * 5000}))
            with pytest.raises(WebSocketDisconnect) as exc:
                ws.receive_text()
            assert exc.value.code == 1009

    def test_invalid_session_id_rejected(self) -> None:
        tc, _ = client()
        with tc, pytest.raises(WebSocketDisconnect) as exc:
            with tc.websocket_connect("/ws/vehicle/sess%20ão!") as ws:
                ws.receive_text()
        assert exc.value.code == 1008

    def test_session_limit(self) -> None:
        tc, _ = client(max_sessions=1)
        with tc, tc.websocket_connect("/ws/vehicle/a"):
            with pytest.raises(WebSocketDisconnect) as exc:
                with tc.websocket_connect("/ws/vehicle/b") as ws2:
                    ws2.receive_text()
            assert exc.value.code == 1013

    def test_new_connection_replaces_old_one(self) -> None:
        tc, _ = client()
        with tc, tc.websocket_connect("/ws/vehicle/session_001") as ws1:
            ws1.send_text((DATA_DIR / "valid/vehicle_packet_imu_only.json").read_text())
            with tc.websocket_connect("/ws/vehicle/session_001") as ws2:
                with pytest.raises(WebSocketDisconnect) as exc:
                    ws1.receive_text()
                assert exc.value.code == 4001
                ws2.send_text((DATA_DIR / "valid/vehicle_packet_obd_only.json").read_text())
                time.sleep(0.05)
                st = tc.get("/api/sessions/session_001").json()
                assert st["vehicle_connected"]

    def test_disconnect_and_reconnect_keeps_session_state(self) -> None:
        tc, _ = client()
        pkts = live_packets(duration=2.0)
        with tc:
            with tc.websocket_connect("/ws/vehicle/session_001") as ws:
                for p in pkts[:50]:
                    ws.send_text(json.dumps(p))
            time.sleep(0.05)
            assert not tc.get("/api/sessions/session_001").json()["vehicle_connected"]
            with tc.websocket_connect("/ws/vehicle/session_001") as ws:
                for p in pkts[60:]:  # 10 pacotes perdidos durante a queda
                    ws.send_text(json.dumps(p))
            time.sleep(0.05)
            m = tc.get("/api/sessions/session_001/metrics").json()
            assert m["vehicle_sequence"]["lost"] == 10
            assert m["vehicle_sequence"]["received"] == 91
            assert tc.get("/api/sessions/session_001").json()["trajectory_points"] > 50


class TestSimulatorEndpoint:
    def test_bidirectional_flow_produces_valid_commands(self) -> None:
        tc, repo = client(control_rate_hz=50)
        clock = SystemClock()
        with tc:
            with tc.websocket_connect("/ws/vehicle/session_001") as wv:
                for p in live_packets(duration=3.0):
                    wv.send_text(json.dumps(p))
                with tc.websocket_connect("/ws/simulator/session_001") as ws:
                    ack = ws.receive_json()
                    assert ack == {**ack, "type": "connection_ack", "role": "simulator", "resumed": False}
                    car = KinematicVehicle(x=25.0, y=0.0, yaw=0.0)
                    commands = []
                    for seq in range(20):
                        ws.send_text(json.dumps(car.telemetry("session_001", seq, clock.now_ms())))
                        msg = ws.receive_json()
                        if msg["type"] == "control_command":
                            commands.append(msg)
                            assert msg["valid_until"] >= clock.now_ms() - 50
                    assert commands
                    c = commands[-1]
                    assert set(c) == {"type", "session_id", "sequence", "reference_timestamp", "valid_until",
                                      "simulation_dt", "control"}
                    assert c["control"]["throttle"] > 0  # referência a 10 m/s, virtual parado
        assert repo.fetch("control_commands") and repo.fetch("sync_errors")

    def test_no_commands_without_virtual_telemetry(self) -> None:
        tc, _ = client(control_rate_hz=50)
        with tc, tc.websocket_connect("/ws/simulator/session_001") as ws:
            assert ws.receive_json()["type"] == "connection_ack"
            time.sleep(0.2)
            st = tc.get("/api/sessions/session_001").json()
            assert st["last_control"]["mode"] == "no_virtual"
            assert st["last_control"]["command"] is None

    def test_safe_command_when_reference_absent(self) -> None:
        tc, _ = client(control_rate_hz=50)
        clock = SystemClock()
        with tc, tc.websocket_connect("/ws/simulator/session_001") as ws:
            ws.receive_json()
            ws.send_text(json.dumps(KinematicVehicle().telemetry("session_001", 0, clock.now_ms())))
            msg = ws.receive_json()
            assert msg["type"] == "control_command"
            assert msg["control"]["throttle"] == 0.0 and msg["control"]["brake"] > 0

    def test_invalid_simulator_message_gets_error(self) -> None:
        tc, _ = client()
        with tc, tc.websocket_connect("/ws/simulator/session_001") as ws:
            ws.receive_json()
            ws.send_text(json.dumps({"type": "virtual_telemetry", "session_id": "session_001"}))
            err = ws.receive_json()
            assert err["type"] == "error" and err["code"] == "invalid_message"

    def test_simulator_reconnection_is_resumed(self) -> None:
        tc, _ = client()
        with tc:
            with tc.websocket_connect("/ws/simulator/session_001") as ws:
                assert ws.receive_json()["resumed"] is False
            with tc.websocket_connect("/ws/simulator/session_001") as ws:
                assert ws.receive_json()["resumed"] is True
            assert not tc.app.state.bvt.control_tasks  # laço de controle encerrado

    def test_periodic_time_sync_requests(self) -> None:
        tc, _ = client(sim_time_sync_interval_s=0.05, control_rate_hz=50)
        with tc, tc.websocket_connect("/ws/simulator/session_001") as ws:
            ws.receive_json()
            req = ws.receive_json()
            assert req["type"] == "time_sync_request"
            now = SystemClock().now_ms()
            ws.send_text(json.dumps({"type": "time_sync_response", "t0": req["t0"], "t1": now, "t2": now}))
            time.sleep(0.1)
            m = tc.get("/api/sessions/session_001/metrics").json()
            assert m["clock"]["simulator_synchronized"] is True


class TestConcurrentSessions:
    def test_sessions_are_isolated(self) -> None:
        tc, _ = client()
        a = live_packets(duration=1.0, session_id="sess_a", vehicle_id="car_a")
        b = syn.shift_packets(
            syn.generate_packets(syn.circle(duration=1.0, speed=5.0), session_id="sess_b", vehicle_id="car_b").packets,
            SystemClock().now_ms() - 1000,
        )
        with tc:
            with tc.websocket_connect("/ws/vehicle/sess_a") as wa, tc.websocket_connect("/ws/vehicle/sess_b") as wb:
                for pa, pb in zip(a, b, strict=True):
                    wa.send_text(json.dumps(pa))
                    wb.send_text(json.dumps(pb))
                # pacote da sessão A enviado na conexão B é rejeitado
                wb.send_text(json.dumps(a[0]))
            time.sleep(0.05)
            sa = tc.get("/api/sessions/sess_a").json()
            sb = tc.get("/api/sessions/sess_b").json()
            assert sa["vehicle_id"] == "car_a" and sb["vehicle_id"] == "car_b"
            assert sa["estimated_state"]["v"] == pytest.approx(10.0, abs=0.3)
            assert sb["estimated_state"]["v"] == pytest.approx(5.0, abs=0.3)
            mb = tc.get("/api/sessions/sess_b/metrics").json()
            assert mb["counters"]["vehicle_invalid_packets"] == 1
            assert {s["session_id"] for s in tc.get("/api/sessions").json()} == {"sess_a", "sess_b"}


class TestRestAndSecurity:
    def test_health(self) -> None:
        tc, _ = client()
        with tc:
            assert tc.get("/health").json()["status"] == "ok"

    def test_unknown_session_404(self) -> None:
        tc, _ = client()
        with tc:
            assert tc.get("/api/sessions/nope").status_code == 404

    def test_calibration_endpoint(self) -> None:
        tc, _ = client()
        with tc:
            with tc.websocket_connect("/ws/vehicle/session_001"):
                pass
            r = tc.put("/api/sessions/session_001/calibration", json={"yaw_deg": -90, "gyro_bias": [0, 0, 0.01]})
            assert r.status_code == 200
            rot = r.json()["rotation"]
            assert rot[0] == pytest.approx([0, 1, 0], abs=1e-9)
            bad = tc.put("/api/sessions/session_001/calibration", json={"rotation": [[1, 0, 0], [0, 1, 0], [0, 0, -1]]})
            assert bad.status_code == 422
            both = tc.put("/api/sessions/session_001/calibration", json={"rotation": [[1, 0, 0]] * 3, "yaw_deg": 1})
            assert both.status_code == 422

    def test_config_hides_secrets(self) -> None:
        tc, _ = client(auth_token="segredo-de-teste")
        with tc:
            cfg = tc.get("/api/config", headers={"Authorization": "Bearer segredo-de-teste"}).json()
            assert cfg["auth_token"] == "***"

    def test_token_authentication(self) -> None:
        tc, _ = client(auth_token="segredo-de-teste")
        with tc:
            assert tc.get("/api/sessions").status_code == 401
            assert tc.get("/api/sessions?token=errado").status_code == 401
            assert tc.get("/api/sessions", headers={"Authorization": "Bearer segredo-de-teste"}).status_code == 200
            with pytest.raises(WebSocketDisconnect) as exc:
                with tc.websocket_connect("/ws/vehicle/session_001") as ws:
                    ws.receive_text()
            assert exc.value.code == 1008
            with tc.websocket_connect("/ws/vehicle/session_001?token=segredo-de-teste") as ws:
                ws.send_text((DATA_DIR / "valid/vehicle_packet_imu_only.json").read_text())
            with tc.websocket_connect("/ws/simulator/session_001",
                                      headers={"Authorization": "Bearer segredo-de-teste"}) as ws:
                assert ws.receive_json()["type"] == "connection_ack"
