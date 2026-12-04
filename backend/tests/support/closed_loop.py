"""Harness determinístico de malha fechada (sem rede) para os testes de sincronização.

Executa no mesmo relógio manual: app sintético → ``Session`` → comandos →
``KinematicVehicle`` (modelo de teste) → telemetria virtual → ``Session``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from app.config import Settings
from app.core.clock import ManualClock
from app.core.session import Session
from app.storage.repository import MemoryRepository
from tests.support import synthetic as syn
from tests.support.fake_simulator import CommandPolicy, KinematicVehicle


@dataclass(slots=True)
class LoopResult:
    session: Session
    vehicle: KinematicVehicle
    policy: CommandPolicy
    repo: MemoryRepository
    errors: list[dict] = field(default_factory=list)
    commands: list[dict] = field(default_factory=list)


def run_closed_loop(
    settings: Settings,
    scenario: syn.Scenario,
    vehicle_latency_ms: int = 40,
    sim_step_ms: int = 10,
    sim_telemetry_every: int = 2,
    noise: syn.NoiseModel | None = None,
    start_offset: tuple[float, float] = (0.0, 0.0),
    sim_start_delay_ms: int = 0,
) -> LoopResult:
    clock = ManualClock(syn.T0_MS)
    repo = MemoryRepository()
    sess = Session("session_001", settings, clock, repo)
    stream = syn.generate_packets(scenario, noise=noise)
    sess.on_connect("vehicle")
    car = KinematicVehicle(x=start_offset[0], y=start_offset[1], yaw=scenario.psi0,
                           wheelbase=settings.wheelbase_m, max_steer=settings.max_steer_angle_rad,
                           steering_sign=settings.steering_sign)
    policy = CommandPolicy()
    res = LoopResult(sess, car, policy, repo)
    control_every_ms = int(round(settings.control_period_s * 1000))
    pkt_i = 0
    sim_seq = 0
    end_ms = syn.T0_MS + int(scenario.duration_s * 1000)
    sim_connected = False
    for now in range(syn.T0_MS, end_ms + 1, sim_step_ms):
        clock.set(now)
        while pkt_i < len(stream.packets):
            pkt = stream.packets[pkt_i]
            if pkt["imu"]["timestamp"] + vehicle_latency_ms > now:
                break
            sess.handle_vehicle_message(pkt)
            pkt_i += 1
        if not sim_connected and now >= syn.T0_MS + sim_start_delay_ms:
            sess.on_connect("simulator")
            sim_connected = True
        if not sim_connected:
            continue
        car.apply(**policy.current(now))
        car.step(sim_step_ms / 1000.0)
        if (now // sim_step_ms) % sim_telemetry_every == 0:
            sess.handle_simulator_message(car.telemetry("session_001", sim_seq, now))
            sim_seq += 1
        if (now - syn.T0_MS) % control_every_ms == 0:
            d = sess.control_tick()
            if d is not None and d.command is not None:
                cmd = d.command.model_dump()
                policy.receive(cmd)
                sess.record_command_sent(d, now)
                res.commands.append({"mode": d.mode, **cmd})
            if d is not None and d.errors is not None:
                truth = stream.truth_by_ms.get(int(round(d.errors.reference_t * 1000)))
                res.errors.append({"t": now, **d.errors.as_dict(), "truth_ok": truth is not None})
    return res


def summarize(errors: list[dict], skip_s: float = 5.0) -> dict[str, float]:
    if not errors:
        return {"n": 0}
    t0 = errors[0]["t"]
    tail = [e for e in errors if e["t"] - t0 >= skip_s * 1000]
    pos = [e["position_error"] for e in tail]
    lat = [abs(e["lateral_error"]) for e in tail]
    ev = [abs(e["ev"]) for e in tail]
    epsi = [abs(e["epsi"]) for e in tail if e["epsi"] is not None] or [0.0]
    return {
        "n": len(tail),
        "pos_mean": sum(pos) / len(pos),
        "pos_max": max(pos),
        "lat_max": max(lat),
        "lat_rms": math.sqrt(sum(x * x for x in lat) / len(lat)),
        "ev_mean": sum(ev) / len(ev),
        "epsi_max": max(epsi),
    }
