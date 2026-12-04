"""Fase 1 — sequência, buffer de reordenação, relógio, saúde dos sensores e parser."""

from __future__ import annotations

import json

import pytest

from app.ingestion.clock_sync import ClockOffsetEstimator
from app.ingestion.parser import MessageError, decode_json_object, parse_vehicle_packet
from app.ingestion.reorder_buffer import BufferResult, ReorderBuffer
from app.ingestion.sensor_health import SensorHealthMonitor
from app.ingestion.sequence import SequenceStatus, SequenceTracker
from app.models.state import ObdMeasurement, SensorKind
from tests.conftest import DATA_DIR

MIN_TS = 946_684_800_000


def obd(t_ms: int, v: float = 1.0) -> ObdMeasurement:
    return ObdMeasurement(t_ms / 1000.0, t_ms, v, None, None)


class TestSequenceTracker:
    def test_in_order_gap_duplicate_out_of_order(self) -> None:
        s = SequenceTracker()
        assert s.register(10).status is SequenceStatus.FIRST
        assert s.register(11).status is SequenceStatus.IN_ORDER
        r = s.register(15)
        assert r.status is SequenceStatus.GAP and r.missing == 3
        assert s.lost == 3
        assert s.register(15).status is SequenceStatus.DUPLICATE
        assert s.register(13).status is SequenceStatus.OUT_OF_ORDER
        assert s.lost == 2 and s.out_of_order == 1
        assert s.register(13).status is SequenceStatus.DUPLICATE
        assert s.duplicates == 2
        assert s.received == 4

    def test_reset_after_large_drop(self) -> None:
        s = SequenceTracker(reset_threshold=100)
        s.register(5000)
        assert s.register(3).status is SequenceStatus.RESET
        assert s.register(4).status is SequenceStatus.IN_ORDER
        assert s.resets == 1

    def test_reset_after_reconnection_with_restarted_counter(self) -> None:
        s = SequenceTracker(reset_threshold=1000)
        for i in range(50):
            s.register(i)
        s.mark_reconnection()
        # contador reiniciado: sequência já vista, porém com dados novos
        assert s.register(0, fresh=True).status is SequenceStatus.RESET

    def test_resend_of_local_buffer_after_reconnection_recovers_losses(self) -> None:
        s = SequenceTracker()
        for i in (0, 1, 2, 6, 7):
            s.register(i)
        assert s.lost == 3
        s.mark_reconnection()
        assert s.register(3, fresh=False).status is SequenceStatus.OUT_OF_ORDER
        assert s.register(6, fresh=False).status is SequenceStatus.DUPLICATE
        assert s.lost == 2 and s.resets == 0

    def test_duplicate_with_fresh_data_is_reset(self) -> None:
        s = SequenceTracker()
        for i in range(5):
            s.register(i)
        assert s.register(2, fresh=True).status is SequenceStatus.RESET

    def test_reconnection_with_continuing_counter_counts_losses(self) -> None:
        s = SequenceTracker()
        for i in range(10):
            s.register(i)
        s.mark_reconnection()
        r = s.register(20)
        assert r.status is SequenceStatus.GAP and r.missing == 10

    def test_too_old_and_bounded_memory(self) -> None:
        s = SequenceTracker(window=16, reset_threshold=10_000)
        for i in range(100):
            s.register(i)
        assert len(s._seen) <= 16
        assert s.register(50).status is SequenceStatus.TOO_OLD

    def test_negative_raises(self) -> None:
        with pytest.raises(ValueError):
            SequenceTracker().register(-1)


class TestReorderBuffer:
    def test_releases_in_timestamp_order_after_window(self) -> None:
        b = ReorderBuffer(window_s=0.1)
        for t in (1000, 1040, 1020, 1100, 1060):
            assert b.push(obd(1_794_950_000_000 + t)) is BufferResult.ACCEPTED
        ready = b.pop_ready()
        ts = [m.t_ms - 1_794_950_000_000 for m in ready]
        assert ts == [1000]  # newest=1100 → libera ≤ 1000
        b.push(obd(1_794_950_000_000 + 1200))
        assert [m.t_ms - 1_794_950_000_000 for m in b.pop_ready()] == [1020, 1040, 1060, 1100]

    def test_late_and_duplicate(self) -> None:
        b = ReorderBuffer(window_s=0.0)
        base = 1_794_950_000_000
        b.push(obd(base + 100))
        b.push(obd(base + 200))
        b.pop_ready()
        assert b.push(obd(base + 150)) is BufferResult.LATE
        assert b.push(obd(base + 200)) is BufferResult.DUPLICATE
        assert b.late == 1 and b.duplicates == 1

    def test_overflow_is_bounded(self) -> None:
        b = ReorderBuffer(window_s=100.0, max_items=10)
        base = 1_794_950_000_000
        results = [b.push(obd(base + i)) for i in range(15)]
        assert results.count(BufferResult.OVERFLOW) == 5
        assert len(b) == 10

    def test_flush_releases_everything(self) -> None:
        b = ReorderBuffer(window_s=10.0)
        base = 1_794_950_000_000
        b.push(obd(base + 3))
        b.push(obd(base + 1))
        assert [m.t_ms - base for m in b.flush()] == [1, 3]
        assert len(b) == 0


class TestClockOffset:
    def test_relative_latency_and_offset_without_sync(self) -> None:
        c = ClockOffsetEstimator()
        offset = 5_000  # relógio local adiantado 5 s
        for lat in (40, 20, 35, 60):
            s = c.observe(1_000_000, 1_000_000 + offset + lat)
        assert s.apparent_delay_ms == offset + 60
        assert s.relative_latency_ms == 40  # 60 − mínimo (20)
        assert s.latency_ms is None and not s.synchronized
        assert c.offset_ms == offset + 20  # offset + latência mínima

    def test_ntp_sample_estimates_offset_and_latency(self) -> None:
        c = ClockOffsetEstimator()
        true_offset = 1234.0  # local − remoto
        # ida 10 ms, processamento remoto 2 ms, volta 10 ms
        t0 = 100_000.0
        t1 = t0 - true_offset + 10
        t2 = t1 + 2
        t3 = t2 + true_offset + 10
        off, rtt = c.add_ntp_sample(t0, t1, t2, t3)
        assert off == pytest.approx(true_offset)
        assert rtt == pytest.approx(20.0)
        s = c.observe(500_000, 500_000 + true_offset + 15)
        assert s.synchronized and s.latency_ms == pytest.approx(15.0)
        assert c.remote_to_local(0) == pytest.approx(true_offset)
        assert c.local_to_remote(true_offset) == pytest.approx(0.0)

    def test_negative_rtt_rejected(self) -> None:
        with pytest.raises(ValueError):
            ClockOffsetEstimator().add_ntp_sample(100, 50, 200, 110)


class TestSensorHealth:
    def test_status_rate_and_counters(self) -> None:
        h = SensorHealthMonitor(1000, 100, 500)
        assert h.snapshot(0)["gps"]["status"] == "never_seen"
        for k in range(20):
            h.record_reading(SensorKind.IMU, 1_000 + 20 * k, 10_000 + 20 * k)
        snap = h.snapshot(10_400)
        assert snap["imu"]["status"] == "ok"
        assert snap["imu"]["rate_hz"] == pytest.approx(50.0)
        assert h.snapshot(10_000 + 20 * 19 + 101)["imu"]["status"] == "stale"
        h.record_invalid(SensorKind.GPS, "erro")
        assert h.snapshot(0)["gps"]["invalid"] == 1


def load(path: str) -> str:
    return (DATA_DIR / path).read_text(encoding="utf-8")


class TestParser:
    def test_proposal_example_is_valid(self) -> None:
        data = decode_json_object(load("valid/vehicle_packet_proposal_example.json"), 65536)
        p = parse_vehicle_packet(data, "session_001", MIN_TS, 10_000)
        assert p.sequence == 1250 and p.vehicle_id == "vehicle_001"
        assert p.gps is not None and p.gps.heading == 120.5
        assert p.imu is not None and p.imu.gyroscope is not None and p.imu.gyroscope.z == 0.18
        assert p.obd is not None and p.obd.rpm == 3200
        assert p.sensor_errors == {}

    @pytest.mark.parametrize("name", ["vehicle_packet_imu_only", "vehicle_packet_obd_only", "vehicle_packet_gps_extended"])
    def test_partial_packets_are_valid(self, name: str) -> None:
        data = decode_json_object(load(f"valid/{name}.json"), 65536)
        p = parse_vehicle_packet(data, "session_001", MIN_TS, 10_000)
        assert len(p.sensors_present) == 1 and not p.sensor_errors

    @pytest.mark.parametrize(
        ("name", "code"),
        [
            ("negative_sequence", "invalid_packet"),
            ("string_sequence", "invalid_packet"),
            ("missing_session_id", "invalid_packet"),
            ("missing_vehicle_id", "invalid_packet"),
            ("session_mismatch", "session_mismatch"),
            ("not_an_object", "invalid_json"),
            ("nan_value", "invalid_json"),
            ("infinity_value", "invalid_json"),
            ("truncated_json", "invalid_json"),
        ],
    )
    def test_invalid_packets_are_rejected(self, name: str, code: str) -> None:
        with pytest.raises(MessageError) as exc:
            data = decode_json_object(load(f"invalid/{name}.json"), 65536)
            parse_vehicle_packet(data, "session_001", MIN_TS, 10_000)
        assert exc.value.code == code

    @pytest.mark.parametrize(
        ("name", "bad", "good"),
        [
            ("gps_latitude_out_of_range", "gps", "obd"),
            ("imu_without_data", "imu", "obd"),
            ("obd_negative_timestamp", "obd", "imu"),
            ("obd_timestamp_before_2000", "obd", "imu"),
            ("obd_timestamp_inconsistent", "obd", "imu"),
            ("gyro_out_of_range", "imu", None),
        ],
    )
    def test_invalid_sensor_block_does_not_drop_others(self, name: str, bad: str, good: str | None) -> None:
        data = decode_json_object(load(f"invalid_sensor/{name}.json"), 65536)
        p = parse_vehicle_packet(data, "session_001", MIN_TS, 10_000)
        assert bad in p.sensor_errors and getattr(p, bad) is None
        if good:
            assert getattr(p, good) is not None

    def test_message_too_large(self) -> None:
        with pytest.raises(MessageError) as exc:
            decode_json_object(json.dumps({"x": "a" * 2000}), 1024)
        assert exc.value.code == "message_too_large"

    def test_bytes_payload(self) -> None:
        assert decode_json_object(b'{"a": 1}', 100) == {"a": 1}

    def test_boolean_is_not_accepted_as_sequence(self) -> None:
        with pytest.raises(MessageError):
            parse_vehicle_packet({"session_id": "s", "vehicle_id": "v", "sequence": True}, "s", MIN_TS, 10_000)
