"""Conversão do resultado do controle em ``control_command`` (proposta §9.1).

``steering`` do BeamNGpy (``Vehicle.control``) é adimensional em [−1, 1]. O
backend calcula o ângulo das rodas ``δ`` (rad, positivo à esquerda) e o
converte por

    steering = sinal · clamp(δ / δ_max, −1, 1)

``δ_max`` (``BVT_MAX_STEER_ANGLE_RAD``) é o ângulo de roda correspondente a
``steering = ±1`` no veículo virtual e ``sinal`` (``BVT_STEERING_SIGN``) mapeia
a convenção "positivo à esquerda" para a convenção do BeamNG. **Ambos precisam
ser confirmados/calibrados com o veículo usado no BeamNG.tech.**

Validade: ``valid_until = horário_do_servidor + validade``. ``reference_timestamp``
é o instante (relógio de aquisição do veículo real, ms) do estado de
referência usado no cálculo.
"""

from __future__ import annotations

import math

from app.core.mathutils import clamp
from app.models.simulator import ControlCommand, ControlValues


class CommandError(ValueError):
    pass


def steering_to_normalized(delta: float, max_steer_angle: float, sign: int) -> float:
    if not math.isfinite(delta):
        raise CommandError("ângulo de esterçamento não finito")
    return sign * clamp(delta / max_steer_angle, -1.0, 1.0)


def build_command(
    session_id: str,
    sequence: int,
    reference_timestamp_ms: int,
    now_server_ms: int,
    validity_ms: int,
    simulation_dt: float,
    steering: float,
    throttle: float,
    brake: float,
) -> ControlCommand:
    for name, val in (("steering", steering), ("throttle", throttle), ("brake", brake)):
        if not math.isfinite(val):
            raise CommandError(f"{name} não finito")
    if throttle > 0 and brake > 0:
        raise CommandError("acelerador e freio simultâneos")
    return ControlCommand(
        session_id=session_id,
        sequence=sequence,
        reference_timestamp=int(reference_timestamp_ms),
        valid_until=int(now_server_ms + validity_ms),
        simulation_dt=simulation_dt,
        control=ControlValues(
            steering=clamp(steering, -1.0, 1.0),
            throttle=clamp(throttle, 0.0, 1.0),
            brake=clamp(brake, 0.0, 1.0),
        ),
    )


def is_command_valid(cmd: ControlCommand, now_server_ms: int) -> bool:
    """Um comando só pode ser enviado/aplicado antes de ``valid_until``."""
    return now_server_ms <= cmd.valid_until
