"""Fase 2 — padronização de unidades, ângulos e conversão geodésica (ENU)."""

from __future__ import annotations

import math

import pytest

from app.core.mathutils import (
    LowPassFilter,
    angle_diff,
    clamp,
    compass_deg_to_enu_yaw,
    lowpass_alpha,
    wrap_angle,
)
from app.processing.geodesy import EnuOrigin, geodetic_to_ecef
from app.processing.units import kmh_to_mps, ms_to_s, speed_to_mps


class TestUnits:
    def test_kmh_to_mps_formula(self) -> None:
        assert kmh_to_mps(36.0) == pytest.approx(10.0)
        assert kmh_to_mps(3.6) == pytest.approx(1.0)
        assert kmh_to_mps(0.0) == 0.0

    def test_speed_to_mps_respects_unit_and_does_not_double_convert(self) -> None:
        assert speed_to_mps(54.0, "km/h") == pytest.approx(15.0)
        assert speed_to_mps(15.0, "m/s") == 15.0
        with pytest.raises(ValueError):
            speed_to_mps(1.0, "mph")  # type: ignore[arg-type]

    def test_ms_to_s(self) -> None:
        assert ms_to_s(1794950000125) == pytest.approx(1794950000.125)


class TestAngles:
    @pytest.mark.parametrize(
        ("angle", "expected"),
        [(0.0, 0.0), (math.pi, -math.pi), (-math.pi, -math.pi), (3 * math.pi / 2, -math.pi / 2), (7.0, 7.0 - 2 * math.pi)],
    )
    def test_wrap(self, angle: float, expected: float) -> None:
        assert wrap_angle(angle) == pytest.approx(expected)

    def test_angle_diff_across_discontinuity(self) -> None:
        assert angle_diff(math.radians(179), math.radians(-179)) == pytest.approx(math.radians(-2))
        assert angle_diff(math.radians(-179), math.radians(179)) == pytest.approx(math.radians(2))

    @pytest.mark.parametrize(
        ("heading", "yaw"),
        [(0.0, math.pi / 2), (90.0, 0.0), (180.0, -math.pi / 2), (270.0, -math.pi), (45.0, math.pi / 4)],
    )
    def test_compass_to_enu_yaw(self, heading: float, yaw: float) -> None:
        # Norte (0°) => ψ=π/2 ; Leste (90°) => ψ=0 ; anti-horário positivo (esquerda)
        assert angle_diff(compass_deg_to_enu_yaw(heading), yaw) == pytest.approx(0.0, abs=1e-12)

    def test_clamp(self) -> None:
        assert clamp(5, 0, 1) == 1
        assert clamp(-5, 0, 1) == 0
        with pytest.raises(ValueError):
            clamp(0, 1, 0)

    def test_lowpass_alpha_and_filter(self) -> None:
        assert lowpass_alpha(0.0, 1.0) == 0.0
        assert lowpass_alpha(1.0, 0.0) == 1.0
        assert lowpass_alpha(1.0, 1.0) == pytest.approx(1 - math.exp(-1))
        f = LowPassFilter(0.5)
        assert f.update(10.0, 0.1) == 10.0  # primeira amostra inicializa
        # resposta ao degrau: após τ, ~63,2% do caminho
        f.reset(0.0)
        for _ in range(50):
            f.update(1.0, 0.01)
        assert f.value == pytest.approx(1 - math.exp(-1), rel=1e-9)


class TestGeodesy:
    def test_ecef_of_equator_prime_meridian(self) -> None:
        x, y, z = geodetic_to_ecef(0.0, 0.0, 0.0)
        assert (x, y, z) == pytest.approx((6378137.0, 0.0, 0.0))

    def test_origin_maps_to_zero(self) -> None:
        o = EnuOrigin(-23.55052, -46.63331, 760.0)
        assert o.to_enu(-23.55052, -46.63331, 760.0) == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)

    def test_known_offsets(self) -> None:
        o = EnuOrigin(0.0, 0.0, 0.0)
        # 1e-3 grau de latitude no equador ≈ 110.574 m (elipsoide WGS-84)
        e, n, _ = o.to_enu(1e-3, 0.0, 0.0)
        assert e == pytest.approx(0.0, abs=1e-6)
        assert n == pytest.approx(110.574, abs=0.01)
        # 1e-3 grau de longitude no equador ≈ 111.319 m
        e, n, _ = o.to_enu(0.0, 1e-3, 0.0)
        assert e == pytest.approx(111.319, abs=0.01)
        assert n == pytest.approx(0.0, abs=1e-3)

    def test_round_trip(self) -> None:
        o = EnuOrigin(-22.8597, -43.2302, 10.0)
        for e, n in [(0, 0), (150.0, -80.0), (-1234.5, 987.6), (5000.0, 5000.0)]:
            lat, lon, alt = o.from_enu(e, n, 0.0)
            e2, n2, u2 = o.to_enu(lat, lon, alt)
            assert (e2, n2, u2) == pytest.approx((e, n, 0.0), abs=1e-4)

    def test_invalid_origin(self) -> None:
        with pytest.raises(ValueError):
            EnuOrigin(95.0, 0.0)
