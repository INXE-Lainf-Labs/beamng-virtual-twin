"""Sessões: isolamento de estado, orquestração do fluxo e registro de dados.

Cada sessão tem seu próprio pipeline, rastreadores de sequência, estimadores
de relógio, mapeamento de referencial, sincronizador e métricas. Nenhum
estado é compartilhado entre sessões.

Concorrência: os manipuladores são **síncronos** e executados no laço de
eventos do asyncio, portanto atômicos em relação às demais corrotinas (não há
``await`` no meio de uma atualização de estado). O envio pelos WebSockets é
serializado por conexão em ``api/connection.py`` e a persistência é feita por
uma fila consumida em outra *thread*.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import Any, Literal

from pydantic import ValidationError

from app.config import Settings
from app.core.clock import Clock
from app.ingestion.clock_sync import ClockOffsetEstimator
from app.ingestion.parser import MessageError, ParsedVehiclePacket, format_validation_error, parse_vehicle_packet
from app.ingestion.sequence import SequenceStatus, SequenceTracker
from app.models.simulator import (
    ConnectionAck,
    ErrorMessage,
    StatusMessage,
    TimeSyncRequest,
    TimeSyncResponse,
    VirtualTelemetry,
)
from app.models.state import EstimatedState, Measurement, VirtualState
from app.monitoring.metrics import SessionMetrics
from app.processing.imu import ImuCalibration
from app.processing.pipeline import PipelineResult, VehiclePipeline
from app.simulator.frames import SimFrameMapping
from app.simulator.synchronizer import ControlDecision, Synchronizer
from app.simulator.virtual_tracker import SimTimeStatus, SimTimeTracker, to_virtual_state
from app.storage.repository import Repository, to_json

log = logging.getLogger(__name__)


@dataclass(slots=True)
class HandleResult:
    accepted: bool
    replies: list[dict[str, Any]] = field(default_factory=list)
    status: str = ""
    error: ErrorMessage | None = None


class Session:
    def __init__(self, session_id: str, settings: Settings, clock: Clock, repo: Repository) -> None:
        self.id = session_id
        self.s = settings
        self.clock = clock
        self.repo = repo
        self.created_ms = clock.now_ms()
        self.last_activity_ms = self.created_ms
        self.vehicle_id: str | None = None
        self.pipeline = VehiclePipeline(settings)
        self.vehicle_seq = SequenceTracker(reset_threshold=settings.sequence_reset_threshold)
        self.sim_seq = SequenceTracker(reset_threshold=settings.sequence_reset_threshold)
        self.vehicle_clock = ClockOffsetEstimator(settings.clock_offset_window)
        self.sim_clock = ClockOffsetEstimator(settings.clock_offset_window)
        self.metrics = SessionMetrics()
        self.frame = SimFrameMapping(
            math.radians(settings.sim_rotation_deg), settings.sim_origin_x, settings.sim_origin_y,
            settings.sim_alignment,
        )
        self.sim_time = SimTimeTracker(settings.sim_time_reset_threshold_s)
        self.sync = Synchronizer(settings, session_id)
        self.latest_virtual: VirtualState | None = None
        self.last_decision: ControlDecision | None = None
        self.vehicle_connected = False
        self.simulator_connected = False
        self.vehicle_connections = 0
        self.simulator_connections = 0
        self.closed = False
        self._pending_time_sync: dict[int, int] = {}
        self._newest_vehicle_ts: int | None = None
        self._record("sessions", {"session_id": session_id, "vehicle_id": None, "created_ms": self.created_ms,
                                  "event": "created", "detail_json": None})

    # ------------------------------------------------------------ utilitários
    def _record(self, table: str, row: dict[str, Any]) -> None:
        try:
            self.repo.record(table, row)
        except Exception:  # noqa: BLE001 - a persistência nunca derruba o processamento
            log.exception("falha ao registrar em %s (sessão %s)", table, self.id)

    def event(self, source: str, kind: str, detail: dict[str, Any] | None = None, level: int = logging.INFO) -> None:
        log.log(level, "[%s] %s/%s %s", self.id, source, kind, detail or "")
        self._record("events", {"session_id": self.id, "server_ms": self.clock.now_ms(), "source": source,
                                "kind": kind, "detail_json": to_json(detail) if detail else None})

    def _error(self, code: str, detail: str) -> ErrorMessage:
        return ErrorMessage(session_id=self.id, server_time=self.clock.now_ms(), code=code, detail=detail)

    def touch(self) -> None:
        self.last_activity_ms = self.clock.now_ms()

    # ------------------------------------------------------------ conexões
    def on_connect(self, role: Literal["vehicle", "simulator"]) -> ConnectionAck:
        self.touch()
        if role == "vehicle":
            resumed = self.vehicle_connections > 0
            self.vehicle_connections += 1
            self.vehicle_connected = True
            if resumed:
                self.vehicle_seq.mark_reconnection()
        else:
            resumed = self.simulator_connections > 0
            self.simulator_connections += 1
            self.simulator_connected = True
            if resumed:
                self.sim_seq.mark_reconnection()
                self.sync.reset_controllers()
        self.event(role, "reconnected" if resumed else "connected")
        return ConnectionAck(session_id=self.id, role=role, server_time=self.clock.now_ms(), resumed=resumed)

    def on_disconnect(self, role: str, reason: str = "") -> None:
        self.touch()
        if role == "vehicle":
            self.vehicle_connected = False
            # Libera as leituras retidas no buffer de reordenação.
            self._store_pipeline_result(self.pipeline.flush())
        else:
            self.simulator_connected = False
            self.latest_virtual = None
            self.sync.reset_controllers()
        self.event(role, "disconnected", {"reason": reason} if reason else None)

    # ------------------------------------------------------------ veículo real
    def handle_vehicle_message(self, data: dict[str, Any]) -> HandleResult:
        now = self.clock.now_ms()
        self.touch()
        mtype = data.get("type")
        if mtype is not None:
            return self._handle_common_message(data, "vehicle", self.vehicle_clock)
        try:
            packet = parse_vehicle_packet(data, self.id, self.s.min_valid_timestamp_ms, self.s.max_intra_packet_spread_ms)
        except MessageError as exc:
            self.metrics.incr("vehicle_invalid_packets")
            self._record("raw_packets", {"session_id": self.id, "sequence": _int_or_none(data.get("sequence")),
                                         "received_ms": now, "sequence_status": None, "accepted": False,
                                         "error": f"{exc.code}: {exc.detail}", "payload_json": _safe_json(data)})
            self.event("vehicle", "invalid_packet", {"code": exc.code, "detail": exc.detail}, logging.WARNING)
            return HandleResult(False, status=exc.code, error=self._error(exc.code, exc.detail))

        if self.vehicle_id is None:
            self.vehicle_id = packet.vehicle_id
            self._record("sessions", {"session_id": self.id, "vehicle_id": packet.vehicle_id, "created_ms": now,
                                      "event": "vehicle_identified", "detail_json": None})
        elif packet.vehicle_id != self.vehicle_id:
            self.metrics.incr("vehicle_invalid_packets")
            detail = f"vehicle_id '{packet.vehicle_id}' difere de '{self.vehicle_id}' da sessão"
            self._record("raw_packets", {"session_id": self.id, "sequence": packet.sequence, "received_ms": now,
                                         "sequence_status": None, "accepted": False,
                                         "error": "vehicle_mismatch", "payload_json": _safe_json(data)})
            self.event("vehicle", "vehicle_mismatch", {"detail": detail}, logging.WARNING)
            return HandleResult(False, status="vehicle_mismatch", error=self._error("vehicle_mismatch", detail))

        timestamps = [getattr(packet, n).timestamp for n in packet.sensors_present]
        newest = max(timestamps) if timestamps else None
        fresh = None if newest is None or self._newest_vehicle_ts is None else newest > self._newest_vehicle_ts
        seq = self.vehicle_seq.register(packet.sequence, fresh)
        self._record("raw_packets", {"session_id": self.id, "sequence": packet.sequence, "received_ms": now,
                                     "sequence_status": seq.status.value, "accepted": seq.accepted,
                                     "error": None, "payload_json": _safe_json(data)})
        if seq.status is SequenceStatus.GAP:
            self.metrics.incr("vehicle_lost_packets", seq.missing)
            self.event("vehicle", "packets_lost", {"missing": seq.missing, "sequence": packet.sequence},
                       logging.DEBUG)
        elif seq.status is SequenceStatus.RESET:
            self.event("vehicle", "sequence_reset", {"sequence": packet.sequence}, logging.WARNING)
        elif seq.status in (SequenceStatus.OUT_OF_ORDER, SequenceStatus.TOO_OLD):
            self.metrics.incr("vehicle_late_packets")
        if not seq.accepted:
            self.metrics.incr("vehicle_duplicate_packets")
            return HandleResult(False, status=seq.status.value)

        self._record_raw_sensors(packet, now)
        if newest is not None:
            if self._newest_vehicle_ts is None or newest > self._newest_vehicle_ts:
                self._newest_vehicle_ts = newest
            lat = self.vehicle_clock.observe(newest, now)
            self.metrics.add("vehicle_apparent_delay_ms", lat.apparent_delay_ms)
            self.metrics.add("vehicle_relative_latency_ms", lat.relative_latency_ms)
            self.metrics.add("vehicle_latency_ms", lat.latency_ms)
            self._record("latency_samples", {"session_id": self.id, "server_ms": now, "source": "vehicle",
                                             "apparent_delay_ms": lat.apparent_delay_ms,
                                             "relative_latency_ms": lat.relative_latency_ms,
                                             "latency_ms": lat.latency_ms, "synchronized": lat.synchronized})
        for name, err in packet.sensor_errors.items():
            self.metrics.incr(f"{name}_invalid_readings")
            self.event("vehicle", "invalid_sensor_reading", {"sensor": name, "error": err}, logging.WARNING)

        result = self.pipeline.ingest(packet, now)
        self.metrics.add("backend_processing_ms", result.processing_time_ms)
        self._store_pipeline_result(result)
        if result.clock_discontinuity:
            self.metrics.incr("vehicle_clock_discontinuities")
            self.vehicle_clock.reset()
            self.sync.reset_controllers()
            self.event("vehicle", "clock_discontinuity", {"sequence": packet.sequence}, logging.WARNING)
        if result.calibration_updated:
            self.event("vehicle", "imu_calibrated", self.pipeline.transformer.calibration.as_dict())
        replies = []
        if self.s.vehicle_send_feedback:
            replies.append(StatusMessage(session_id=self.id, server_time=now, state="packet_received",
                                         details={"sequence": packet.sequence, "sequence_status": seq.status.value,
                                                  "sensor_errors": packet.sensor_errors}).model_dump())
        return HandleResult(True, replies, seq.status.value)

    def _record_raw_sensors(self, p: ParsedVehiclePacket, now: int) -> None:
        raw = p.raw
        base = {"session_id": self.id, "sequence": p.sequence, "received_ms": now}
        if isinstance(raw.get("gps"), dict):
            g = raw["gps"]
            self._record("raw_gps", {**base, "timestamp_ms": _int_or_none(g.get("timestamp")),
                                     "latitude": _num(g.get("latitude")), "longitude": _num(g.get("longitude")),
                                     "altitude": _num(g.get("altitude")), "speed": _num(g.get("speed")),
                                     "heading": _num(g.get("heading")),
                                     "horizontal_accuracy": _num(g.get("horizontal_accuracy")),
                                     "speed_accuracy": _num(g.get("speed_accuracy")),
                                     "valid": p.gps is not None, "error": p.sensor_errors.get("gps")})
        if isinstance(raw.get("imu"), dict):
            i = raw["imu"]
            acc = i.get("accelerometer") if isinstance(i.get("accelerometer"), dict) else {}
            gyr = i.get("gyroscope") if isinstance(i.get("gyroscope"), dict) else {}
            self._record("raw_imu", {**base, "timestamp_ms": _int_or_none(i.get("timestamp")),
                                     "acc_x": _num(acc.get("x")), "acc_y": _num(acc.get("y")),
                                     "acc_z": _num(acc.get("z")), "gyro_x": _num(gyr.get("x")),
                                     "gyro_y": _num(gyr.get("y")), "gyro_z": _num(gyr.get("z")),
                                     "valid": p.imu is not None, "error": p.sensor_errors.get("imu")})
        if isinstance(raw.get("obd"), dict):
            o = raw["obd"]
            self._record("raw_obd", {**base, "timestamp_ms": _int_or_none(o.get("timestamp")),
                                     "speed": _num(o.get("speed")), "rpm": _num(o.get("rpm")),
                                     "throttle_position": _num(o.get("throttle_position")),
                                     "valid": p.obd is not None, "error": p.sensor_errors.get("obd")})

    def _store_pipeline_result(self, r: PipelineResult) -> None:
        for m in r.processed:
            self._record("processed_measurements", {"session_id": self.id, "sensor": m.kind.value,
                                                    "timestamp_ms": m.t_ms, "status": "fused",
                                                    "data_json": to_json(_measurement_dict(m))})
        for sensor, t_ms, reason in r.rejected:
            self._record("processed_measurements", {"session_id": self.id, "sensor": sensor, "timestamp_ms": t_ms,
                                                    "status": reason, "data_json": "{}"})
        if r.state is not None:
            st = r.state
            self._record("estimated_states", {"session_id": self.id, "t_ms": st.t_ms, "estimator": st.estimator,
                                              "x": st.x, "y": st.y, "v": st.v, "psi": st.psi, "r": st.r,
                                              "ax": st.ax, "ay": st.ay, "std_json": to_json(list(st.std)),
                                              "position_valid": st.position_valid,
                                              "heading_valid": st.heading_valid})
        if r.aligned is not None and r.state is not None:
            self._record("aligned_samples", {"session_id": self.id, "reference_ms": r.state.t_ms,
                                             "data_json": to_json(r.aligned)})
        for p in r.trajectory_points:
            self._record("trajectory_points", {"session_id": self.id, "t_ms": int(round(p.t * 1000)), "x": p.x,
                                               "y": p.y, "psi": p.psi, "v": p.v, "kappa": p.kappa,
                                               "kappa_gps": p.kappa_gps, "steer_angle": p.steer_angle,
                                               "ax": p.ax, "ay": p.ay, "r": p.r})

    def set_calibration(self, calibration: ImuCalibration) -> None:
        self.pipeline.set_calibration(calibration)
        self.event("api", "imu_calibration_set", calibration.as_dict())

    # ------------------------------------------------------------ simulador
    def handle_simulator_message(self, data: dict[str, Any]) -> HandleResult:
        now = self.clock.now_ms()
        self.touch()
        mtype = data.get("type")
        if mtype != "virtual_telemetry":
            return self._handle_common_message(data, "simulator", self.sim_clock)
        try:
            msg = VirtualTelemetry.model_validate(data)
            if msg.session_id != self.id:
                raise MessageError("session_mismatch", f"session_id '{msg.session_id}' difere da sessão da conexão")
        except (ValidationError, MessageError) as exc:
            code, detail = (
                (exc.code, exc.detail) if isinstance(exc, MessageError) else ("invalid_message",
                                                                              format_validation_error(exc))
            )
            self.metrics.incr("simulator_invalid_messages")
            self._record("raw_virtual_telemetry", {"session_id": self.id,
                                                   "sequence": _int_or_none(data.get("sequence")),
                                                   "received_ms": now, "accepted": False, "error": detail,
                                                   "payload_json": _safe_json(data)})
            self.event("simulator", "invalid_message", {"code": code, "detail": detail}, logging.WARNING)
            return HandleResult(False, status=code, error=self._error(code, detail))

        seq = self.sim_seq.register(msg.sequence)
        self._record("raw_virtual_telemetry", {"session_id": self.id, "sequence": msg.sequence, "received_ms": now,
                                               "accepted": seq.accepted, "error": None,
                                               "payload_json": _safe_json(data)})
        if seq.status is SequenceStatus.GAP:
            self.metrics.incr("simulator_lost_messages", seq.missing)
        if not seq.accepted:
            self.metrics.incr("simulator_duplicate_messages")
            return HandleResult(False, status=seq.status.value)

        lat = self.sim_clock.observe(msg.wall_time, now)
        self.metrics.add("simulator_apparent_delay_ms", lat.apparent_delay_ms)
        self.metrics.add("simulator_latency_ms", lat.latency_ms)
        self._record("latency_samples", {"session_id": self.id, "server_ms": now, "source": "simulator",
                                         "apparent_delay_ms": lat.apparent_delay_ms,
                                         "relative_latency_ms": lat.relative_latency_ms,
                                         "latency_ms": lat.latency_ms, "synchronized": lat.synchronized})

        ts = self.sim_time.observe(msg.simulation_time, msg.wall_time)
        if ts.status is SimTimeStatus.OK:
            self.metrics.add("simulation_step_s", ts.step_s)
            self.metrics.add("real_time_factor", ts.real_time_factor)
        elif ts.status is SimTimeStatus.RESET:
            self.event("simulator", "simulation_reset", {"simulation_time": msg.simulation_time}, logging.WARNING)
            self.sync.reset_controllers()
        elif ts.status in (SimTimeStatus.NON_MONOTONIC, SimTimeStatus.REPEATED):
            self.metrics.incr(f"simulation_time_{ts.status.value}")
            if ts.status is SimTimeStatus.NON_MONOTONIC:
                self.event("simulator", "non_monotonic_time", {"simulation_time": msg.simulation_time},
                           logging.WARNING)
            return HandleResult(False, status=ts.status.value)

        if not self.frame.aligned:
            ref = self.pipeline.estimator.state()
            if ref is not None and ref.position_valid:
                self.frame.align_first_fix(msg.vehicle_state.position.x, msg.vehicle_state.position.y, ref.x, ref.y)
                self.event("simulator", "frame_aligned", {"origin_x": self.frame.origin_x,
                                                          "origin_y": self.frame.origin_y})
        vs = to_virtual_state(msg, self.frame, now)
        self._record("virtual_states", {"session_id": self.id, "sequence": vs.sequence, "received_ms": now,
                                        "simulation_time": vs.simulation_time, "wall_time_ms": vs.wall_time_ms,
                                        "x_enu": vs.x, "y_enu": vs.y, "psi_enu": vs.psi, "v": vs.v, "ax": vs.ax,
                                        "ay": vs.ay, "r": vs.r, "sim_time_status": ts.status.value,
                                        "sim_step_s": ts.step_s, "real_time_factor": ts.real_time_factor})
        if self.frame.aligned:
            self.latest_virtual = vs
        return HandleResult(True, status=ts.status.value)

    # ------------------------------------------------------- mensagens comuns
    def _handle_common_message(self, data: dict[str, Any], source: str, clk: ClockOffsetEstimator) -> HandleResult:
        now = self.clock.now_ms()
        mtype = data.get("type")
        try:
            if mtype == "time_sync_request":
                req = TimeSyncRequest.model_validate(data)
                reply = TimeSyncResponse(session_id=self.id, t0=req.t0, t1=now, t2=self.clock.now_ms())
                return HandleResult(True, [reply.model_dump()], "time_sync_request")
            if mtype == "time_sync_response":
                resp = TimeSyncResponse.model_validate(data)
                if self._pending_time_sync.pop(resp.t0, None) is None:
                    raise MessageError("unexpected_time_sync", "t0 não corresponde a nenhum pedido pendente")
                offset, rtt = clk.add_ntp_sample(resp.t0, resp.t1, resp.t2, now)
                self.event(source, "time_sync", {"offset_ms": offset, "rtt_ms": rtt}, logging.DEBUG)
                return HandleResult(True, status="time_sync_response")
            if mtype == "status":
                self.event(source, "remote_status", {k: data.get(k) for k in ("state", "details")})
                return HandleResult(True, status="status")
        except (ValidationError, MessageError, ValueError) as exc:
            detail = format_validation_error(exc) if isinstance(exc, ValidationError) else str(exc)
            self.metrics.incr(f"{source}_invalid_messages")
            self.event(source, "invalid_message", {"type": mtype, "detail": detail}, logging.WARNING)
            return HandleResult(False, status="invalid_message", error=self._error("invalid_message", detail))
        detail = f"tipo de mensagem não suportado: {mtype!r}"
        self.metrics.incr(f"{source}_invalid_messages")
        self.event(source, "unsupported_message", {"type": str(mtype)[:50]}, logging.WARNING)
        return HandleResult(False, status="unsupported", error=self._error("unsupported_message", detail))

    def make_time_sync_request(self) -> dict[str, Any]:
        t0 = self.clock.now_ms()
        self._pending_time_sync[t0] = t0
        if len(self._pending_time_sync) > 32:
            self._pending_time_sync.pop(next(iter(self._pending_time_sync)))
        return TimeSyncRequest(session_id=self.id, t0=t0).model_dump()

    # ------------------------------------------------------------ controle
    def reference_age_ms(self, now_ms: int, ref: EstimatedState | None) -> float | None:
        if ref is None:
            return None
        now_dev = self.vehicle_clock.local_to_remote(now_ms)
        if now_dev is None:
            return None
        return now_dev - ref.t * 1000.0

    def control_tick(self) -> ControlDecision | None:
        """Executa um ciclo de sincronização; retorna a decisão (comando opcional)."""
        if not self.simulator_connected:
            return None
        start = self.clock.monotonic()
        now = self.clock.now_ms()
        ref = self.pipeline.estimator.state()
        ref_age = self.reference_age_ms(now, ref)
        virtual = self.latest_virtual
        virtual_age = None
        virtual_dev_t = None
        if virtual is not None:
            v_server = (self.sim_clock.remote_to_local(virtual.wall_time_ms)
                        if self.sim_clock.synchronized else virtual.received_ms)
            virtual_age = now - (v_server if v_server is not None else virtual.received_ms)
            dev = self.vehicle_clock.local_to_remote(v_server) if v_server is not None else None
            virtual_dev_t = dev / 1000.0 if dev is not None else None
        comp = self.metrics.stats["simulator_latency_ms"].mean or 0.0
        decision = self.sync.step(
            now, ref, ref_age,
            lambda t: self.pipeline.reference_state(t, self.s.max_prediction_horizon_ms / 1000.0),
            self.pipeline.trajectory, virtual, virtual_age, virtual_dev_t, max(0.0, comp),
        )
        self.last_decision = decision
        self.metrics.incr(f"control_mode_{decision.mode}")
        if ref_age is not None:
            self.metrics.add("reference_age_ms", ref_age)
        if decision.errors is not None:
            e = decision.errors
            self.metrics.add("position_error_m", e.position_error)
            self.metrics.add("heading_error_rad", e.epsi)
            self.metrics.add("speed_error_mps", e.ev)
            self.metrics.add("longitudinal_accel_error_mps2", e.eax)
            self.metrics.add("lateral_accel_error_mps2", e.eay)
            self.metrics.add("yaw_rate_error_rad_s", e.er)
            self._record("sync_errors", {"session_id": self.id, "server_ms": now,
                                         "reference_t_ms": int(round(e.reference_t * 1000)),
                                         "simulation_time": e.virtual_simulation_time, "ex": e.ex, "ey": e.ey,
                                         "position_error": e.position_error,
                                         "longitudinal_error": e.longitudinal_error,
                                         "lateral_error": e.lateral_error, "ev": e.ev, "epsi": e.epsi,
                                         "eax": e.eax, "eay": e.eay, "er": e.er, "reference_age_ms": ref_age})
        self.metrics.add("control_cycle_ms", (self.clock.monotonic() - start) * 1000.0)
        return decision

    def record_command_sent(self, decision: ControlDecision, sent_ms: int) -> None:
        cmd = decision.command
        if cmd is None:
            return
        self.metrics.incr("commands_sent")
        self._record("control_commands", {"session_id": self.id, "sequence": cmd.sequence, "sent_ms": sent_ms,
                                          "reference_timestamp": cmd.reference_timestamp,
                                          "valid_until": cmd.valid_until, "simulation_dt": cmd.simulation_dt,
                                          "steering": cmd.control.steering, "throttle": cmd.control.throttle,
                                          "brake": cmd.control.brake, "mode": decision.mode,
                                          "debug_json": to_json(decision.debug) if decision.debug else None})

    # ------------------------------------------------------------ estado
    def snapshot_metrics(self) -> None:
        self._record("metrics_snapshots", {"session_id": self.id, "server_ms": self.clock.now_ms(),
                                           "snapshot_json": to_json(self.metrics_report())})

    def metrics_report(self) -> dict[str, Any]:
        report = self.metrics.snapshot()
        report["vehicle_sequence"] = self.vehicle_seq.snapshot()
        report["simulator_sequence"] = self.sim_seq.snapshot()
        report["simulation_time"] = {"non_monotonic": self.sim_time.non_monotonic, "resets": self.sim_time.resets,
                                     "repeated": self.sim_time.repeated, "last": self.sim_time.last_sim_time}
        est = self.pipeline.estimator
        report["estimator"] = {"type": est.name, "updates": est.updates, "rejected": est.rejected,
                               "resets": est.resets, "out_of_order": est.out_of_order}
        report["reorder_buffer"] = {"late": self.pipeline.buffer.late, "duplicates": self.pipeline.buffer.duplicates,
                                    "overflow": self.pipeline.buffer.overflow, "pending": len(self.pipeline.buffer)}
        report["clock"] = {"vehicle_offset_ms": self.vehicle_clock.offset_ms,
                           "vehicle_synchronized": self.vehicle_clock.synchronized,
                           "simulator_offset_ms": self.sim_clock.offset_ms,
                           "simulator_synchronized": self.sim_clock.synchronized}
        return report

    def status(self) -> dict[str, Any]:
        now = self.clock.now_ms()
        st = self.pipeline.estimator.state()
        origin = self.pipeline.normalizer.origin
        d = self.last_decision
        return {
            "session_id": self.id,
            "vehicle_id": self.vehicle_id,
            "created_ms": self.created_ms,
            "last_activity_ms": self.last_activity_ms,
            "vehicle_connected": self.vehicle_connected,
            "simulator_connected": self.simulator_connected,
            "enu_origin": None if origin is None else {"latitude": origin.latitude, "longitude": origin.longitude,
                                                       "altitude": origin.altitude,
                                                       "fixed": self.pipeline.normalizer.origin_fixed},
            "estimated_state": st.as_dict() if st else None,
            "reference_age_ms": self.reference_age_ms(now, st),
            "trajectory_points": len(self.pipeline.trajectory),
            "sensors": self.pipeline.health.snapshot(now),
            "imu_calibration": self.pipeline.transformer.calibration.as_dict(),
            "sim_frame": {"mode": self.frame.mode, "aligned": self.frame.aligned, "origin_x": self.frame.origin_x,
                          "origin_y": self.frame.origin_y, "rotation_rad": self.frame.rotation_rad},
            "last_control": None if d is None else {
                "mode": d.mode, "reason": d.reason,
                "command": d.command.model_dump() if d.command else None,
                "errors": d.errors.as_dict() if d.errors else None,
            },
        }

    def close(self) -> None:
        if self.closed:
            return
        self._store_pipeline_result(self.pipeline.flush())
        self.snapshot_metrics()
        self._record("sessions", {"session_id": self.id, "vehicle_id": self.vehicle_id,
                                  "created_ms": self.clock.now_ms(), "event": "closed", "detail_json": None})
        self.closed = True


def _num(v: Any) -> float | None:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    f = float(v)
    return f if math.isfinite(f) else None


def _int_or_none(v: Any) -> int | None:
    return v if isinstance(v, int) and not isinstance(v, bool) and abs(v) < 2**62 else None


def _safe_json(data: Any) -> str:
    try:
        return to_json(data)
    except (TypeError, ValueError):
        return to_json({"unserializable": str(data)[:1000]})


def _measurement_dict(m: Measurement) -> dict[str, Any]:
    return {k: (v.value if hasattr(v, "value") else v) for k, v in
            ((f, getattr(m, f)) for f in m.__dataclass_fields__)}


class SessionLimitError(RuntimeError):
    pass


class SessionManager:
    def __init__(self, settings: Settings, clock: Clock, repo: Repository) -> None:
        self.s = settings
        self.clock = clock
        self.repo = repo
        self.sessions: dict[str, Session] = {}

    def get(self, session_id: str) -> Session | None:
        return self.sessions.get(session_id)

    def get_or_create(self, session_id: str) -> Session:
        sess = self.sessions.get(session_id)
        if sess is not None:
            return sess
        if len(self.sessions) >= self.s.max_sessions:
            raise SessionLimitError(f"limite de {self.s.max_sessions} sessões simultâneas atingido")
        sess = Session(session_id, self.s, self.clock, self.repo)
        self.sessions[session_id] = sess
        log.info("sessão criada: %s", session_id)
        return sess

    def reap_idle(self) -> list[str]:
        """Encerra sessões sem conexões e sem atividade além do tempo limite."""
        now = self.clock.now_ms()
        removed = []
        for sid, sess in list(self.sessions.items()):
            idle = (now - sess.last_activity_ms) / 1000.0
            if not sess.vehicle_connected and not sess.simulator_connected and idle > self.s.session_idle_timeout_s:
                sess.close()
                del self.sessions[sid]
                removed.append(sid)
                log.info("sessão encerrada por inatividade: %s", sid)
        return removed

    def close_all(self) -> None:
        for sess in self.sessions.values():
            sess.close()
        self.sessions.clear()
