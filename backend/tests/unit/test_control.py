"""Fase 4 — comparação de estados, Pure Pursuit, PID, controle de velocidade e comandos."""

from __future__ import annotations

import math

import pytest

from app.control.commands import CommandError, build_command, is_command_valid, steering_to_normalized
from app.control.pid import PidController, PidParams
from app.control.pure_pursuit import (
    PurePursuitController,
    PurePursuitParams,
    lookahead_distance,
    pure_pursuit_curvature,
)
from app.control.speed_controller import SpeedController, SpeedControllerParams
from app.control.state_comparison import compare_states
from app.models.simulator import ControlCommand
from app.models.state import EstimatedState, VirtualState
from app.trajectory.trajectory import ReferenceTrajectory


def vstate(x: float, y: float, psi: float, v: float, ax: float | None = 0.0, ay: float | None = 0.0,
           r: float | None = 0.0) -> VirtualState:
    return VirtualState(1.0, 0, 0, 0, x, y, psi, v, v * math.cos(psi), v * math.sin(psi), ax, ay, r, x, y, psi)


class TestStateComparison:
    def test_error_equations(self) -> None:
        e = compare_states(0.0, 10.0, 5.0, 0.2, 12.0, 1.0, 0.5, 0.1, vstate(7.0, 9.0, 0.1, 11.0, 0.5, 0.0, 0.05))
        assert e.ex == pytest.approx(3.0)  # x_real − x_virtual
        assert e.ey == pytest.approx(-4.0)
        assert e.position_error == pytest.approx(5.0)
        assert e.ev == pytest.approx(1.0)
        assert e.epsi == pytest.approx(0.1)
        assert e.eax == pytest.approx(0.5) and e.eay == pytest.approx(0.5) and e.er == pytest.approx(0.05)

    def test_heading_error_periodicity(self) -> None:
        e = compare_states(0, 0, 0, math.radians(179), 0, None, None, None, vstate(0, 0, math.radians(-179), 0))
        assert e.epsi == pytest.approx(math.radians(-2))
        assert e.eax is None

    def test_longitudinal_and_lateral_projection(self) -> None:
        # real em (0,0) apontando para o Norte (ψ=π/2); virtual 2 m atrás e 1 m à direita (Leste)
        e = compare_states(0, 0, 0, math.pi / 2, 0, None, None, None, vstate(1.0, -2.0, math.pi / 2, 0))
        assert e.longitudinal_error == pytest.approx(2.0)  # virtual está atrás → real à frente
        assert e.lateral_error == pytest.approx(1.0)  # real está à esquerda do virtual


def pp_params(**kw: float) -> PurePursuitParams:
    base = {"wheelbase_m": 2.7, "max_steer_angle_rad": 0.6, "lookahead_min_m": 4.0, "lookahead_max_m": 25.0,
            "lookahead_gain_s": 0.6, "steering_rate_limit_rad_s": 100.0, "steering_filter_tau_s": 0.0}
    base.update(kw)
    return PurePursuitParams(**base)  # type: ignore[arg-type]


def straight_traj(n: int = 200, spacing: float = 1.0, psi: float = 0.0) -> ReferenceTrajectory:
    tr = ReferenceTrajectory(2.7, 0.6, 1.0, 10_000, 0.0, 0.0)
    for k in range(n):
        d = k * spacing
        tr.append_state(EstimatedState(float(k), d * math.cos(psi), d * math.sin(psi), 10.0, psi, 0.0, 0, 0,
                                       position_valid=True, heading_valid=True))
    return tr


def circle_traj(radius: float, n: int = 400) -> ReferenceTrajectory:
    tr = ReferenceTrajectory(2.7, 0.6, 1.0, 10_000, 0.0, 0.0)
    for k in range(n):
        a = k * 0.01
        tr.append_state(EstimatedState(float(k), radius * math.sin(a), radius * (1 - math.cos(a)), 10.0, a,
                                       10.0 / radius, 0, 0, position_valid=True, heading_valid=True))
    return tr


class TestPurePursuit:
    def test_formulas(self) -> None:
        assert pure_pursuit_curvature(math.pi / 6, 10.0) == pytest.approx(2 * 0.5 / 10.0)
        p = pp_params()
        assert lookahead_distance(0.0, p) == 4.0
        assert lookahead_distance(10.0, p) == pytest.approx(10.0)
        assert lookahead_distance(100.0, p) == 25.0

    def test_on_straight_path_zero_steering(self) -> None:
        c = PurePursuitController(pp_params())
        out = c.compute(straight_traj(), 10.0, 0.0, 0.0, 10.0, 0.05)
        assert out.delta == pytest.approx(0.0, abs=1e-9)
        assert out.target_x == pytest.approx(20.0)  # L_d = 4 + 0.6·10 = 10 m à frente

    def test_lateral_offset_steers_back_with_correct_sign(self) -> None:
        c = PurePursuitController(pp_params())
        out = c.compute(straight_traj(), 10.0, -2.0, 0.0, 10.0, 0.05)  # veículo 2 m à direita
        assert out.delta > 0  # deve virar à esquerda (positivo)
        alpha = math.atan2(2.0, 10.0)
        dist = math.hypot(10.0, 2.0)
        assert out.alpha == pytest.approx(alpha, abs=1e-6)
        assert out.delta == pytest.approx(math.atan(2.7 * 2 * math.sin(alpha) / dist), abs=1e-6)

    def test_on_circle_matches_geometric_steering(self) -> None:
        radius = 40.0
        c = PurePursuitController(pp_params())
        tr = circle_traj(radius)
        a = 1.0
        out = c.compute(tr, radius * math.sin(a), radius * (1 - math.cos(a)), a, 10.0, 0.05)
        # sobre o círculo, κ_d = 1/R exatamente (corda subtende o arco)
        assert out.curvature == pytest.approx(1 / radius, rel=1e-3)
        assert out.delta == pytest.approx(math.atan(2.7 / radius), rel=1e-3)

    def test_saturation_and_rate_limit(self) -> None:
        c = PurePursuitController(pp_params(steering_rate_limit_rad_s=1.0))
        tr = straight_traj()
        # veículo 1 m à direita da pista, apontando para o Sul: alvo atrás-à-esquerda
        first = c.compute(tr, 10.0, -1.0, -math.pi / 2, 1.0, 0.05)
        assert first.delta_raw > 0.6
        assert first.delta == pytest.approx(0.6)  # saturado em δ_max
        c2 = PurePursuitController(pp_params(steering_rate_limit_rad_s=1.0))
        c2.compute(tr, 10.0, 0.0, 0.0, 1.0, 0.05)
        out = c2.compute(tr, 10.0, -1.0, -math.pi / 2, 1.0, 0.05)
        assert out.delta == pytest.approx(0.05)  # 1 rad/s × 0,05 s

    def test_insufficient_trajectory_extrapolates(self) -> None:
        c = PurePursuitController(pp_params())
        out = c.compute(straight_traj(n=5), 3.0, 0.0, 0.0, 10.0, 0.05)
        assert out.extrapolated and out.target_x == pytest.approx(13.0)
        assert out.delta == pytest.approx(0.0, abs=1e-9)

    def test_empty_trajectory_uses_fallback_or_returns_none(self) -> None:
        empty = ReferenceTrajectory(2.7, 0.6, 1.0)
        c = PurePursuitController(pp_params())
        assert c.compute(empty, 0, 0, 0, 5.0, 0.05) is None
        out = c.compute(empty, 0, 0, 0, 5.0, 0.05, fallback_pose=(0.0, 3.0, 0.0))
        assert out is not None and out.delta > 0

    def test_relocalization_after_large_jump(self) -> None:
        c = PurePursuitController(pp_params())
        tr = straight_traj(n=3000)
        c.compute(tr, 2500.0, 0, 0, 10.0, 0.05)
        out = c.compute(tr, 10.0, 0, 0, 10.0, 0.05)
        assert out.target_x == pytest.approx(20.0)


def pid_params(**kw: float) -> PidParams:
    base = {"kp": 1.0, "ki": 0.5, "kd": 0.0, "out_min": -1.0, "out_max": 1.0, "integral_limit": 0.5,
            "derivative_tau_s": 0.0, "max_dt_s": 0.5}
    base.update(kw)
    return PidParams(**base)  # type: ignore[arg-type]


class TestPid:
    def test_proportional_and_integral(self) -> None:
        pid = PidController(pid_params(kp=0.1, ki=0.2))
        out = pid.update(10.0, 8.0, 0.1)
        assert out.p_term == pytest.approx(0.2)
        assert out.i_term == pytest.approx(0.2 * 2.0 * 0.1)
        assert out.output == pytest.approx(0.2 + 0.04)

    def test_derivative_on_measurement(self) -> None:
        pid = PidController(pid_params(kp=0.0, ki=0.0, kd=1.0))
        pid.update(5.0, 0.0, 0.1)
        out = pid.update(5.0, 1.0, 0.1)  # medição subiu 1 em 0,1 s → d = −10
        assert out.d_term == pytest.approx(-10.0)
        # mudança de setpoint não gera pico (sem derivative kick)
        out2 = pid.update(50.0, 1.0, 0.1)
        assert out2.d_term == pytest.approx(0.0)

    def test_saturation_and_anti_windup(self) -> None:
        pid = PidController(pid_params(kp=1.0, ki=1.0, integral_limit=10.0))
        for _ in range(100):
            out = pid.update(100.0, 0.0, 0.1)
        assert out.output == 1.0 and out.saturated
        assert pid.integral == pytest.approx(0.0)  # não acumulou enquanto saturado
        # erro muda de sinal: sai da saturação imediatamente
        assert pid.update(0.0, 0.5, 0.1).output < 0

    def test_integral_limit(self) -> None:
        pid = PidController(pid_params(kp=0.0, ki=1.0, integral_limit=0.3, out_max=10.0, out_min=-10.0))
        for _ in range(100):
            out = pid.update(1.0, 0.0, 0.1)
        assert out.i_term == pytest.approx(0.3)

    @pytest.mark.parametrize("dt", [0.0, -0.1, 5.0])
    def test_invalid_dt_skips_integral(self, dt: float) -> None:
        pid = PidController(pid_params())
        out = pid.update(1.0, 0.0, dt)
        assert pid.integral == 0.0 and out.output == pytest.approx(1.0)

    def test_invalid_limits(self) -> None:
        with pytest.raises(ValueError):
            PidController(pid_params(out_min=1.0, out_max=1.0))

    def test_closed_loop_first_order_plant_converges(self) -> None:
        pid = PidController(pid_params(kp=0.5, ki=0.3, kd=0.0))
        v = 0.0
        for _ in range(2000):
            u = pid.update(15.0, v, 0.01).output
            v += (6.0 * u - 0.1 * v) * 0.01  # planta: aceleração ∝ comando, com arrasto
        assert v == pytest.approx(15.0, abs=0.05)


def speed_ctrl(**kw: float) -> SpeedController:
    base = {"accel_feedforward": 0.0, "brake_gain": 1.0, "deadband": 0.02, "max_throttle": 1.0, "max_brake": 1.0,
            "along_track_gain": 0.2, "max_speed_correction": 3.0, "stop_speed": 0.3, "hold_brake": 0.3}
    base.update(kw)
    return SpeedController(SpeedControllerParams(pid=pid_params(kp=0.3, ki=0.05), **base))  # type: ignore[arg-type]


class TestSpeedController:
    def test_accelerate_and_brake_never_simultaneous(self) -> None:
        sc = speed_ctrl()
        up = sc.compute(20.0, 10.0, 0.05)
        assert up.throttle > 0 and up.brake == 0
        sc.reset()
        down = sc.compute(5.0, 15.0, 0.05)
        assert down.brake > 0 and down.throttle == 0

    def test_deadband(self) -> None:
        sc = speed_ctrl()
        out = sc.compute(10.0, 9.99, 0.05)
        assert out.throttle == 0 and out.brake == 0

    def test_hold_when_stopped(self) -> None:
        sc = speed_ctrl()
        out = sc.compute(0.0, 0.1, 0.05)
        assert out.holding and out.brake == pytest.approx(0.3) and out.throttle == 0

    def test_along_track_correction_is_bounded(self) -> None:
        sc = speed_ctrl()
        assert sc.target_speed(10.0, 5.0) == pytest.approx(11.0)
        assert sc.target_speed(10.0, 100.0) == pytest.approx(13.0)
        assert sc.target_speed(1.0, -100.0) == 0.0

    def test_limits(self) -> None:
        sc = speed_ctrl(max_throttle=0.4, max_brake=0.6)
        assert sc.compute(40.0, 0.5, 0.05).throttle <= 0.4
        sc.reset()
        assert sc.compute(0.5, 40.0, 0.05).brake <= 0.6


class TestCommands:
    def test_contract_fields_and_validity(self) -> None:
        cmd = build_command("session_001", 7, 1794950000125, 1794950000130, 100, 0.01, 0.12, 0.35, 0.0)
        d = cmd.model_dump()
        assert set(d) == {"type", "session_id", "sequence", "reference_timestamp", "valid_until", "simulation_dt",
                          "control"}
        assert d["type"] == "control_command" and set(d["control"]) == {"steering", "throttle", "brake"}
        assert d["valid_until"] == 1794950000230
        assert is_command_valid(cmd, 1794950000230)
        assert not is_command_valid(cmd, 1794950000231)  # expirado

    def test_proposal_example_parses(self) -> None:
        from tests.conftest import DATA_DIR

        raw = (DATA_DIR / "valid/control_command_proposal_example.json").read_text()
        cmd = ControlCommand.model_validate_json(raw)
        assert cmd.control.steering == 0.12

    def test_rejects_simultaneous_and_non_finite(self) -> None:
        with pytest.raises(CommandError):
            build_command("s", 0, 0, 0, 100, 0.01, 0.0, 0.5, 0.5)
        with pytest.raises(CommandError):
            build_command("s", 0, 0, 0, 100, 0.01, float("nan"), 0.0, 0.0)

    def test_values_are_clamped(self) -> None:
        cmd = build_command("s", 0, 0, 0, 100, 0.01, 3.0, 2.0, 0.0)
        assert cmd.control.steering == 1.0 and cmd.control.throttle == 1.0

    def test_steering_normalization_and_sign(self) -> None:
        assert steering_to_normalized(0.3, 0.6, 1) == pytest.approx(0.5)
        assert steering_to_normalized(0.3, 0.6, -1) == pytest.approx(-0.5)
        assert steering_to_normalized(5.0, 0.6, 1) == 1.0
        with pytest.raises(CommandError):
            steering_to_normalized(float("inf"), 0.6, 1)
