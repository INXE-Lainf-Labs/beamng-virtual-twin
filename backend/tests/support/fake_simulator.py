"""Simulador cinemático **de teste** que imita o protocolo do cliente BeamNGpy.

Atenção: é um modelo de bicicleta simplificado, usado apenas para fechar a
malha nos testes do backend. **Não** representa a física do BeamNG.tech e não
serve como validação física do gêmeo digital.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from app.core.mathutils import wrap_angle


@dataclass(slots=True)
class KinematicVehicle:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    wheelbase: float = 2.7
    max_steer: float = 0.6
    steering_sign: int = -1  # convenção BeamNG assumida: positivo = direita
    max_accel: float = 4.0
    max_decel: float = 8.0
    drag: float = 0.02
    steer_tau: float = 0.1
    sim_time: float = 0.0
    delta: float = 0.0
    yaw_rate: float = 0.0
    ax: float = 0.0
    controls: dict[str, float] = field(default_factory=lambda: {"steering": 0.0, "throttle": 0.0, "brake": 0.0})

    def apply(self, steering: float, throttle: float, brake: float) -> None:
        self.controls = {"steering": steering, "throttle": throttle, "brake": brake}

    def step(self, dt: float) -> None:
        c = self.controls
        target_delta = self.steering_sign * c["steering"] * self.max_steer
        self.delta += (1 - math.exp(-dt / self.steer_tau)) * (target_delta - self.delta)
        a = c["throttle"] * self.max_accel - c["brake"] * self.max_decel * (1 if self.v > 0 else 0) - self.drag * self.v
        v_new = max(0.0, self.v + a * dt)
        self.ax = (v_new - self.v) / dt
        self.v = v_new
        self.yaw_rate = self.v * math.tan(self.delta) / self.wheelbase
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = wrap_angle(self.yaw + self.yaw_rate * dt)
        self.sim_time += dt

    def telemetry(self, session_id: str, sequence: int, wall_time_ms: int) -> dict:
        return {
            "type": "virtual_telemetry",
            "session_id": session_id,
            "sequence": sequence,
            "simulation_time": round(self.sim_time, 6),
            "wall_time": wall_time_ms,
            "vehicle_state": {
                "position": {"x": self.x, "y": self.y, "z": 0.0},
                "orientation": {"yaw": self.yaw, "pitch": 0.0, "roll": 0.0},
                "velocity": {"x": self.v * math.cos(self.yaw), "y": self.v * math.sin(self.yaw), "z": 0.0},
                "acceleration": {"longitudinal": self.ax, "lateral": self.v * self.yaw_rate},
                "yaw_rate": self.yaw_rate,
            },
            "controls_applied": dict(self.controls),
        }


class CommandPolicy:
    """Política do lado do cliente: último comando válido + expiração → comando seguro."""

    def __init__(self) -> None:
        self.last: dict | None = None
        self.expired = 0
        self.applied = 0

    def receive(self, cmd: dict) -> None:
        if cmd.get("type") == "control_command" and (self.last is None or cmd["sequence"] > self.last["sequence"]):
            self.last = cmd

    def current(self, now_ms: int) -> dict[str, float]:
        if self.last is None:
            return {"steering": 0.0, "throttle": 0.0, "brake": 0.0}
        if now_ms > self.last["valid_until"]:
            self.expired += 1
            return {"steering": self.last["control"]["steering"], "throttle": 0.0, "brake": 0.3}
        self.applied += 1
        return dict(self.last["control"])
