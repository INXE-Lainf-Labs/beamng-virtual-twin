"""Trajetória de referência do veículo real (proposta §6.4).

Armazena pontos ``TrajectoryPoint`` (timestamp, x, y, ψ, v, κ, ax, ay) em um
buffer limitado, com comprimento de arco acumulado para buscas do Pure
Pursuit e interpolação temporal para comparar estados no mesmo instante.
"""

from __future__ import annotations

import bisect
import math
from collections import deque

from app.core.mathutils import angle_diff, wrap_angle
from app.models.state import EstimatedState, TrajectoryPoint
from app.trajectory.geometry import (
    curvature_from_yaw_rate,
    max_curvature,
    menger_curvature,
    steering_from_curvature,
)


class GpsCurvatureEstimator:
    """Curvatura a partir da trajetória GPS (pontos espaçados de ``spacing_m``)."""

    def __init__(self, spacing_m: float = 3.0) -> None:
        self.spacing_m = spacing_m
        self._pts: deque[tuple[float, float]] = deque(maxlen=3)
        self.kappa: float | None = None

    def add(self, east: float, north: float) -> float | None:
        if self._pts and math.hypot(east - self._pts[-1][0], north - self._pts[-1][1]) < self.spacing_m:
            return self.kappa
        self._pts.append((east, north))
        if len(self._pts) == 3:
            self.kappa = menger_curvature(self._pts[0], self._pts[1], self._pts[2])
        return self.kappa

    def reset(self) -> None:
        self._pts.clear()
        self.kappa = None


class ReferenceTrajectory:
    def __init__(
        self,
        wheelbase_m: float,
        max_steer_angle_rad: float,
        curvature_min_speed: float,
        max_points: int = 20_000,
        min_spacing_m: float = 0.2,
        min_interval_s: float = 0.05,
    ) -> None:
        self.wheelbase_m = wheelbase_m
        self.kappa_max = max_curvature(wheelbase_m, max_steer_angle_rad)
        self.curvature_min_speed = curvature_min_speed
        self.min_spacing_m = min_spacing_m
        self.min_interval_s = min_interval_s
        self.max_points = max_points
        # Listas (acesso O(1) por índice); o descarte dos pontos mais antigos é
        # feito em blocos e contabilizado em ``removed`` (índices globais).
        self.points: list[TrajectoryPoint] = []
        self._s: list[float] = []
        self._t: list[float] = []
        self.removed = 0
        self.gps_curvature = GpsCurvatureEstimator()
        self.total_appended = 0

    def __len__(self) -> int:
        return len(self.points)

    def reset(self) -> None:
        self.points.clear()
        self._s.clear()
        self._t.clear()
        self.removed = 0
        self.gps_curvature.reset()

    def make_point(self, st: EstimatedState) -> TrajectoryPoint:
        kappa = curvature_from_yaw_rate(st.r, st.v, self.curvature_min_speed, self.kappa_max)
        steer = steering_from_curvature(kappa, self.wheelbase_m) if kappa is not None else None
        return TrajectoryPoint(
            t=st.t,
            x=st.x,
            y=st.y,
            psi=st.psi,
            v=st.v,
            kappa=kappa,
            ax=st.ax,
            ay=st.ay,
            r=st.r,
            kappa_gps=self.gps_curvature.kappa,
            steer_angle=steer,
        )

    def append_state(self, st: EstimatedState) -> TrajectoryPoint | None:
        """Adiciona um ponto se respeitar o espaçamento mínimo (tempo **ou** distância)."""
        if not st.position_valid:
            return None
        if self.points:
            last = self.points[-1]
            if st.t <= last.t:
                return None
            moved = math.hypot(st.x - last.x, st.y - last.y)
            if moved < self.min_spacing_m and st.t - last.t < self.min_interval_s:
                return None
            s = self._s[-1] + moved
        else:
            s = 0.0
        p = self.make_point(st)
        self.points.append(p)
        self._s.append(s)
        self._t.append(p.t)
        self.total_appended += 1
        if len(self.points) > self.max_points:
            drop = max(1, self.max_points // 10)
            del self.points[:drop]
            del self._s[:drop]
            del self._t[:drop]
            self.removed += drop
        return p

    # --------------------------------------------------------------- consultas
    def state_at(self, t: float) -> TrajectoryPoint | None:
        """Interpolação linear (ψ com wrap) entre os pontos que cercam ``t``."""
        if not self.points or t < self._t[0] or t > self._t[-1]:
            return None
        i = bisect.bisect_left(self._t, t)
        if self._t[i] == t:
            return self.points[i]
        a, b = self.points[i - 1], self.points[i]
        w = (t - a.t) / (b.t - a.t)

        def lerp(u: float, v: float) -> float:
            return u + w * (v - u)

        def lerp_opt(u: float | None, v: float | None) -> float | None:
            return None if u is None or v is None else lerp(u, v)

        return TrajectoryPoint(
            t=t,
            x=lerp(a.x, b.x),
            y=lerp(a.y, b.y),
            psi=wrap_angle(a.psi + w * angle_diff(b.psi, a.psi)),
            v=lerp(a.v, b.v),
            kappa=lerp_opt(a.kappa, b.kappa),
            ax=lerp(a.ax, b.ax),
            ay=lerp(a.ay, b.ay),
            r=lerp(a.r, b.r),
            kappa_gps=lerp_opt(a.kappa_gps, b.kappa_gps),
            steer_angle=lerp_opt(a.steer_angle, b.steer_angle),
        )

    def nearest_index(self, x: float, y: float, start: int = 0, max_search: int | None = None) -> int | None:
        if not self.points:
            return None
        n = len(self.points)
        start = max(0, min(start, n - 1))
        end = n if max_search is None else min(n, start + max_search)
        best, best_d = start, float("inf")
        for i in range(start, end):
            p = self.points[i]
            d = (p.x - x) ** 2 + (p.y - y) ** 2
            if d < best_d:
                best, best_d = i, d
        return best

    def arc_length(self, i: int) -> float:
        return self._s[i]

    def point_at_arc(self, s_target: float, start: int = 0) -> tuple[float, float] | None:
        """Ponto (x, y) a um comprimento de arco ``s_target``; None se além do fim."""
        n = len(self.points)
        if n == 0 or s_target > self._s[-1]:
            return None
        i = bisect.bisect_left(self._s, s_target, lo=max(0, start))
        if i == 0:
            return self.points[0].x, self.points[0].y
        s0, s1 = self._s[i - 1], self._s[i]
        a, b = self.points[i - 1], self.points[i]
        w = 0.0 if s1 - s0 < 1e-9 else (s_target - s0) / (s1 - s0)
        return a.x + w * (b.x - a.x), a.y + w * (b.y - a.y)

    def tail(self, n: int) -> list[TrajectoryPoint]:
        if n <= 0:
            return []
        return self.points[-n:]
