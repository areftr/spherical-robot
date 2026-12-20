from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from sciutils.rotation.elementary import R_from_seq

from dynsysutils.physmdl.mechanical.mechanism.component import MechanismComponent


@dataclass(frozen=True)
class FieldContactHit:
    """Single active contact between a sphere and a field element."""

    element_name: str
    d_pen: float
    normal: np.ndarray  # unit outward normal from field element toward sphere (3,)
    r_cntc: np.ndarray  # world contact point (3,)
    v_surf: np.ndarray  # world velocity of field element at contact point (3,)


def _obb_closest_point(
    p: np.ndarray,
    center: np.ndarray,
    rot: np.ndarray,
    half_extents: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Exact closest point on an oriented bounding box (OBB) to point ``p``.

    Returns ``(q_world, n_out_world, signed_dist)`` where ``signed_dist > 0``
    outside the box and ``signed_dist <= 0`` inside the box.
    """
    local = rot.T @ (p - center)
    clamped = np.clip(local, -half_extents, half_extents)
    diff = local - clamped
    dist = float(np.linalg.norm(diff))
    if dist > 1e-12:
        q_world = center + rot @ clamped
        n_world = rot @ (diff / dist)
        return q_world, n_world, dist
    # Center of sphere is inside the OBB: push out along the shallowest face.
    margins = half_extents - np.abs(local)
    axis = int(np.argmin(margins))
    sign = 1.0 if local[axis] >= 0.0 else -1.0
    q_local = local.copy()
    q_local[axis] = sign * float(half_extents[axis])
    n_local = np.zeros(3, dtype=np.float64)
    n_local[axis] = sign
    q_world = center + rot @ q_local
    n_world = rot @ n_local
    return q_world, n_world, -float(margins[axis])


def _aabb_sphere_overlap(
    bmin: np.ndarray,
    bmax: np.ndarray,
    p: np.ndarray,
    r: float,
) -> bool:
    return bool(
        (p[0] + r >= bmin[0])
        and (p[0] - r <= bmax[0])
        and (p[1] + r >= bmin[1])
        and (p[1] - r <= bmax[1])
        and (p[2] + r >= bmin[2])
        and (p[2] - r <= bmax[2])
    )


class FieldElement(MechanismComponent, ABC):
    """Base class for any mathematical surface or obstacle in a Field."""

    category: str  # "surface" | "static_obstacle" | "dynamic_obstacle"
    is_dynamic: bool
    math_repr: str

    def __init__(
        self,
        uname: str,
        category: str,
        is_dynamic: bool = False,
        math_repr: str = "",
    ) -> None:
        super().__init__(uname=uname)
        self.category = category
        self.is_dynamic = bool(is_dynamic)
        self.math_repr = math_repr

    @abstractmethod
    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        """World-frame axis-aligned bounding box ``(bmin, bmax)``."""

    @abstractmethod
    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        """Return active contacts (``d_pen > 0``) against sphere ``(p_sphr, r_sphr)``."""

    def surface_height(self, x: float, y: float, t: float = 0.0) -> float | None:
        """Top walkable/rollable z height at ``(x, y)`` if this element is a surface."""
        _ = (x, y, t)
        return None

    def plot_3d(self, ax, t: float = 0.0) -> None:
        """Optional 3D Matplotlib rendering hook."""
        _ = (ax, t)


class FlatPlaneSurface(FieldElement):
    """Horizontal rectangular plane: ``z = z0`` for ``(x, y) in [xmin, xmax] x [ymin, ymax]``."""

    def __init__(
        self,
        uname: str = "flat_ground",
        z0: float = 0.0,
        bounds: tuple[float, float, float, float] = (-20.0, 20.0, -20.0, 20.0),
        thickness: float = 0.1,
    ) -> None:
        self.z0 = float(z0)
        self.bounds = tuple(float(v) for v in bounds)
        self.thickness = float(thickness)
        xmin, xmax, ymin, ymax = self.bounds
        self._bmin = np.array([xmin, ymin, self.z0 - self.thickness], dtype=np.float64)
        self._bmax = np.array([xmax, ymax, self.z0], dtype=np.float64)
        self._center = np.array(
            [0.5 * (xmin + xmax), 0.5 * (ymin + ymax), self.z0 - 0.5 * self.thickness],
            dtype=np.float64,
        )
        self._half = np.array(
            [0.5 * (xmax - xmin), 0.5 * (ymax - ymin), 0.5 * self.thickness],
            dtype=np.float64,
        )
        super().__init__(
            uname=uname,
            category="surface",
            is_dynamic=False,
            math_repr=(
                f"z = {self.z0:.4g} on [{xmin:.3g}, {xmax:.3g}] x [{ymin:.3g}, {ymax:.3g}], "
                "n = [0, 0, 1]^T"
            ),
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        if not _aabb_sphere_overlap(self._bmin, self._bmax, p_sphr, r_sphr):
            return []
        xmin, xmax, ymin, ymax = self.bounds
        if xmin <= p_sphr[0] <= xmax and ymin <= p_sphr[1] <= ymax and p_sphr[2] >= self.z0 - 0.5 * self.thickness:
            d_pen = r_sphr - (float(p_sphr[2]) - self.z0)
            if d_pen <= 0.0:
                return []
            n = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            r_cntc = np.array([float(p_sphr[0]), float(p_sphr[1]), self.z0 - 0.5 * d_pen], dtype=np.float64)
            return [
                FieldContactHit(
                    element_name=self.uname,
                    d_pen=float(d_pen),
                    normal=n,
                    r_cntc=r_cntc,
                    v_surf=np.zeros(3, dtype=np.float64),
                )
            ]
        q, n, sdist = _obb_closest_point(p_sphr, self._center, np.eye(3, dtype=np.float64), self._half)
        d_pen = r_sphr - sdist
        if d_pen <= 0.0:
            return []
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=np.zeros(3, dtype=np.float64),
            )
        ]

    def surface_height(self, x: float, y: float, t: float = 0.0) -> float | None:
        _ = t
        xmin, xmax, ymin, ymax = self.bounds
        if xmin <= x <= xmax and ymin <= y <= ymax:
            return self.z0
        return None


class InclinedPlaneSurface(FieldElement):
    """Finite tilted ramp/slope represented as an oriented slab (exact OBB SDF).

    Top surface satisfies ``n^T (p - p_top) = 0`` over local ``(u, v) in [-L/2, L/2] x [-W/2, W/2]``,
    where ``R = R_xyz(roll, pitch, yaw)`` and ``n = R[:, 2]``.
    """

    def __init__(
        self,
        uname: str,
        top_center: np.ndarray,
        length: float,
        width: float,
        pitch_rad: float = 0.0,
        roll_rad: float = 0.0,
        yaw_rad: float = 0.0,
        thickness: float = 0.08,
    ) -> None:
        self.top_center = np.asarray(top_center, dtype=np.float64).reshape(3).copy()
        self.length = float(length)
        self.width = float(width)
        self.pitch_rad = float(pitch_rad)
        self.roll_rad = float(roll_rad)
        self.yaw_rad = float(yaw_rad)
        self.thickness = float(thickness)
        self.rot = np.asarray(R_from_seq("xyz")(self.roll_rad, self.pitch_rad, self.yaw_rad), dtype=np.float64)
        self.normal_vec = self.rot[:, 2].copy()
        self._half = np.array([0.5 * self.length, 0.5 * self.width, 0.5 * self.thickness], dtype=np.float64)
        self._center = self.top_center - 0.5 * self.thickness * self.normal_vec
        ext = np.abs(self.rot) @ self._half
        self._bmin = self._center - ext
        self._bmax = self._center + ext
        super().__init__(
            uname=uname,
            category="surface",
            is_dynamic=False,
            math_repr=(
                f"n^T (p - {np.round(self.top_center, 3).tolist()}) = 0, "
                f"n = {np.round(self.normal_vec, 4).tolist()}, "
                f"pitch={np.degrees(self.pitch_rad):.1f}deg, roll={np.degrees(self.roll_rad):.1f}deg, "
                f"yaw={np.degrees(self.yaw_rad):.1f}deg, L={self.length:.3g}m, W={self.width:.3g}m"
            ),
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        if not _aabb_sphere_overlap(self._bmin, self._bmax, p_sphr, r_sphr):
            return []
        q, n, sdist = _obb_closest_point(p_sphr, self._center, self.rot, self._half)
        d_pen = r_sphr - sdist
        if d_pen <= 0.0:
            return []
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=np.zeros(3, dtype=np.float64),
            )
        ]

    def surface_height(self, x: float, y: float, t: float = 0.0) -> float | None:
        _ = t
        if abs(float(self.normal_vec[2])) < 1e-9:
            return None
        p_ref = self.top_center
        n = self.normal_vec
        z = float(p_ref[2] - (n[0] * (x - p_ref[0]) + n[1] * (y - p_ref[1])) / n[2])
        local = self.rot.T @ (np.array([x, y, z], dtype=np.float64) - p_ref)
        if abs(float(local[0])) <= 0.5 * self.length and abs(float(local[1])) <= 0.5 * self.width:
            return z
        return None


class AnalyticSurface(FieldElement):
    """Smooth non-planar mathematical surface ``z = h(x, y)`` with exact gradient.

    Uses 3-step damped Gauss-Newton projection onto ``(x, y, h(x, y))`` to find
    the exact closest surface point and unit normal ``n = [-hx, -hy, 1]^T / ||...||``.
    """

    def __init__(
        self,
        uname: str,
        height_fn: Callable[[float, float], float],
        grad_fn: Callable[[float, float], tuple[float, float]],
        bounds: tuple[float, float, float, float],
        z_range: tuple[float, float] = (-2.0, 2.0),
        math_repr: str = "z = h(x, y)",
    ) -> None:
        self.height_fn = height_fn
        self.grad_fn = grad_fn
        self.bounds = tuple(float(v) for v in bounds)
        self.z_range = (float(z_range[0]), float(z_range[1]))
        xmin, xmax, ymin, ymax = self.bounds
        self._bmin = np.array([xmin, ymin, self.z_range[0]], dtype=np.float64)
        self._bmax = np.array([xmax, ymax, self.z_range[1]], dtype=np.float64)
        super().__init__(
            uname=uname,
            category="surface",
            is_dynamic=False,
            math_repr=math_repr,
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def normal_at(self, x: float, y: float) -> np.ndarray:
        hx, hy = self.grad_fn(x, y)
        n = np.array([-float(hx), -float(hy), 1.0], dtype=np.float64)
        return n / float(np.linalg.norm(n))

    def _closest_xy(self, p: np.ndarray) -> tuple[float, float, float, float, float]:
        xmin, xmax, ymin, ymax = self.bounds
        x = float(np.clip(p[0], xmin, xmax))
        y = float(np.clip(p[1], ymin, ymax))
        px, py, pz = float(p[0]), float(p[1]), float(p[2])
        for _ in range(4):
            h = float(self.height_fn(x, y))
            hx, hy = self.grad_fn(x, y)
            hx_f, hy_f = float(hx), float(hy)
            dz = h - pz
            # Gradient of J(x, y) = 0.5 * ((x-px)^2 + (y-py)^2 + (h-pz)^2)
            gx = (x - px) + dz * hx_f
            gy = (y - py) + dz * hy_f
            # Gauss-Newton Hessian H = I + grad_h grad_h^T
            h00 = 1.0 + hx_f * hx_f
            h01 = hx_f * hy_f
            h11 = 1.0 + hy_f * hy_f
            det = h00 * h11 - h01 * h01
            dx = -(h11 * gx - h01 * gy) / det
            dy = -(-h01 * gx + h00 * gy) / det
            x_new = float(np.clip(x + dx, xmin, xmax))
            y_new = float(np.clip(y + dy, ymin, ymax))
            if (x_new - x) ** 2 + (y_new - y) ** 2 < 1e-22:
                x, y = x_new, y_new
                break
            x, y = x_new, y_new
        h = float(self.height_fn(x, y))
        hx, hy = self.grad_fn(x, y)
        return x, y, h, float(hx), float(hy)

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        if not _aabb_sphere_overlap(self._bmin, self._bmax, p_sphr, r_sphr):
            return []
        x, y, h, hx, hy = self._closest_xy(p_sphr)
        q = np.array([x, y, h], dtype=np.float64)
        n_surf = np.array([-hx, -hy, 1.0], dtype=np.float64)
        n_surf /= float(np.linalg.norm(n_surf))
        diff = p_sphr - q
        dist = float(np.linalg.norm(diff))
        side = float(np.dot(diff, n_surf))
        if side >= 0.0:
            sdist = dist
            n = diff / dist if dist > 1e-12 else n_surf
        else:
            sdist = -dist
            n = n_surf
        d_pen = r_sphr - sdist
        if d_pen <= 0.0:
            return []
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=np.zeros(3, dtype=np.float64),
            )
        ]

    def surface_height(self, x: float, y: float, t: float = 0.0) -> float | None:
        _ = t
        xmin, xmax, ymin, ymax = self.bounds
        if xmin <= x <= xmax and ymin <= y <= ymax:
            return float(self.height_fn(x, y))
        return None


class _SinusoidalHillKernel:
    """Picklable kernel for ``make_sinusoidal_hill_surface``."""

    def __init__(
        self,
        cx: float,
        cy: float,
        hx_dom: float,
        hy_dom: float,
        amp_wave: float,
        kx: float,
        ky: float,
        amp_dome: float,
        xc: float,
        yc: float,
        inv_s2: float,
        base_z: float,
        smooth_blend: bool,
    ) -> None:
        self.cx = cx
        self.cy = cy
        self.hx_dom = hx_dom
        self.hy_dom = hy_dom
        self.amp_wave = amp_wave
        self.kx = kx
        self.ky = ky
        self.amp_dome = amp_dome
        self.xc = xc
        self.yc = yc
        self.inv_s2 = inv_s2
        self.base_z = base_z
        self.smooth_blend = smooth_blend

    def _window_1d(self, u: float, u_mid: float, half_len: float) -> tuple[float, float]:
        if not self.smooth_blend:
            return 1.0, 0.0
        s = (u - u_mid) / half_len
        if abs(s) >= 1.0:
            return 0.0, 0.0
        c = np.cos(0.5 * np.pi * s)
        sn = np.sin(0.5 * np.pi * s)
        return float(c * c), float(-np.pi * c * sn / half_len)

    def _raw(self, x: float, y: float) -> tuple[float, float, float]:
        sx = float(np.sin(self.kx * x))
        cx_w = float(np.cos(self.kx * x))
        sy = float(np.sin(self.ky * y))
        cy_w = float(np.cos(self.ky * y))
        dx = x - self.xc
        dy = y - self.yc
        g = float(np.exp(-0.5 * (dx * dx + dy * dy) * self.inv_s2))
        f = self.amp_wave * sx * cy_w + self.amp_dome * g
        fx = self.amp_wave * self.kx * cx_w * cy_w - self.amp_dome * dx * self.inv_s2 * g
        fy = -self.amp_wave * self.ky * sx * sy - self.amp_dome * dy * self.inv_s2 * g
        return f, fx, fy

    def height(self, x: float, y: float) -> float:
        wx, _ = self._window_1d(x, self.cx, self.hx_dom)
        wy, _ = self._window_1d(y, self.cy, self.hy_dom)
        f, _, _ = self._raw(x, y)
        return float(self.base_z + wx * wy * f)

    def grad(self, x: float, y: float) -> tuple[float, float]:
        wx, dwx = self._window_1d(x, self.cx, self.hx_dom)
        wy, dwy = self._window_1d(y, self.cy, self.hy_dom)
        f, fx, fy = self._raw(x, y)
        return float(dwx * wy * f + wx * wy * fx), float(wx * dwy * f + wx * wy * fy)


def make_sinusoidal_hill_surface(
    uname: str = "complex_surface",
    bounds: tuple[float, float, float, float] = (-3.0, 3.0, -3.0, 3.0),
    amp_wave: float = 0.14,
    kx: float = 1.2,
    ky: float = 1.0,
    amp_dome: float = 0.18,
    dome_center: tuple[float, float] = (0.8, 0.5),
    dome_sigma: float = 0.85,
    base_z: float = 0.0,
    smooth_blend: bool = True,
) -> AnalyticSurface:
    """Factory for a smooth non-planar mathematical surface:

    ``h(x, y) = z0 + w(x, y) * (A1 * sin(kx*x)*cos(ky*y) + A2 * exp(-((x-xc)^2+(y-yc)^2)/(2*sigma^2)))``
    with optional C^2 cosine taper ``w(x, y)`` so the patch meets surrounding flat ground smoothly.
    """
    xmin, xmax, ymin, ymax = (float(v) for v in bounds)
    cx = 0.5 * (xmin + xmax)
    cy = 0.5 * (ymin + ymax)
    hx_dom = 0.5 * (xmax - xmin)
    hy_dom = 0.5 * (ymax - ymin)
    xc, yc = float(dome_center[0]), float(dome_center[1])
    inv_s2 = 1.0 / (float(dome_sigma) ** 2)
    kernel = _SinusoidalHillKernel(
        cx=cx,
        cy=cy,
        hx_dom=hx_dom,
        hy_dom=hy_dom,
        amp_wave=float(amp_wave),
        kx=float(kx),
        ky=float(ky),
        amp_dome=float(amp_dome),
        xc=xc,
        yc=yc,
        inv_s2=inv_s2,
        base_z=float(base_z),
        smooth_blend=bool(smooth_blend),
    )

    z_pad = abs(amp_wave) + abs(amp_dome) + 0.05
    blend_str = " * cos^2_taper(x, y)" if smooth_blend else ""
    math_repr = (
        f"z(x, y) = {base_z:.3g} + ({amp_wave:.3g}*sin({kx:.3g}*x)*cos({ky:.3g}*y) "
        f"+ {amp_dome:.3g}*exp(-((x-{xc:.3g})^2+(y-{yc:.3g})^2)/(2*{dome_sigma:.3g}^2))){blend_str} "
        f"on [{xmin:.3g}, {xmax:.3g}] x [{ymin:.3g}, {ymax:.3g}]"
    )
    return AnalyticSurface(
        uname=uname,
        height_fn=kernel.height,
        grad_fn=kernel.grad,
        bounds=bounds,
        z_range=(base_z - z_pad, base_z + z_pad),
        math_repr=math_repr,
    )


class StaircaseSurface(FieldElement):
    """Piecewise-stepped staircase with ``n_steps`` oriented steps and optional top landing.

    Step ``k`` (``k = 1..n_steps``) has top height ``z0 + k * riser`` spanning
    local ``u in [(k-1)*tread, k*tread]`` (plus landing on the last step) and ``v in [-W/2, W/2]``.
    """

    def __init__(
        self,
        uname: str = "stairs",
        origin: np.ndarray | tuple[float, float, float] = (1.5, 0.0, 0.0),
        n_steps: int = 5,
        tread: float = 0.35,
        riser: float = 0.08,
        width: float = 1.6,
        yaw_rad: float = 0.0,
        landing_length: float = 0.8,
    ) -> None:
        self.origin = np.asarray(origin, dtype=np.float64).reshape(3).copy()
        self.n_steps = int(n_steps)
        self.tread = float(tread)
        self.riser = float(riser)
        self.width = float(width)
        self.yaw_rad = float(yaw_rad)
        self.landing_length = float(landing_length)
        self.rot = np.asarray(R_from_seq("xyz")(0.0, 0.0, self.yaw_rad), dtype=np.float64)
        self._steps: list[tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]] = []
        bmins: list[np.ndarray] = []
        bmaxs: list[np.ndarray] = []
        for k in range(self.n_steps):
            step_len = self.tread + (self.landing_length if k == self.n_steps - 1 else 0.0)
            u_start = k * self.tread
            h_top = (k + 1) * self.riser
            # Each step is a solid block from z0 up to z0 + h_top so risers are solid.
            local_c = np.array([u_start + 0.5 * step_len, 0.0, 0.5 * h_top], dtype=np.float64)
            half = np.array([0.5 * step_len, 0.5 * self.width, 0.5 * h_top], dtype=np.float64)
            center = self.origin + self.rot @ local_c
            ext = np.abs(self.rot) @ half
            smin = center - ext
            smax = center + ext
            self._steps.append((center, half, smin, smax, float(self.origin[2]) + h_top))
            bmins.append(smin)
            bmaxs.append(smax)
        self._bmin = np.min(np.stack(bmins, axis=0), axis=0)
        self._bmax = np.max(np.stack(bmaxs, axis=0), axis=0)
        super().__init__(
            uname=uname,
            category="surface",
            is_dynamic=False,
            math_repr=(
                f"staircase: {self.n_steps} steps from {np.round(self.origin, 3).tolist()}, "
                f"z(u) = z0 + ceil(u/{self.tread:.3g})*{self.riser:.3g}, "
                f"tread={self.tread:.3g}m, riser={self.riser:.3g}m, W={self.width:.3g}m, "
                f"landing={self.landing_length:.3g}m, yaw={np.degrees(self.yaw_rad):.1f}deg"
            ),
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        if not _aabb_sphere_overlap(self._bmin, self._bmax, p_sphr, r_sphr):
            return []
        hits: list[FieldContactHit] = []
        for idx, (center, half, smin, smax, _z_top) in enumerate(self._steps):
            if not _aabb_sphere_overlap(smin, smax, p_sphr, r_sphr):
                continue
            q, n, sdist = _obb_closest_point(p_sphr, center, self.rot, half)
            d_pen = r_sphr - sdist
            if d_pen <= 0.0:
                continue
            r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
            hits.append(
                FieldContactHit(
                    element_name=f"{self.uname}_step{idx + 1}",
                    d_pen=float(d_pen),
                    normal=n,
                    r_cntc=r_cntc,
                    v_surf=np.zeros(3, dtype=np.float64),
                )
            )
        return hits

    def surface_height(self, x: float, y: float, t: float = 0.0) -> float | None:
        _ = t
        local = self.rot.T @ (np.array([x, y, float(self.origin[2])], dtype=np.float64) - self.origin)
        u, v = float(local[0]), float(local[1])
        total_u = self.n_steps * self.tread + self.landing_length
        if u < 0.0 or u > total_u or abs(v) > 0.5 * self.width:
            return None
        step_idx = min(int(np.floor(u / self.tread)), self.n_steps - 1)
        return float(self.origin[2]) + (step_idx + 1) * self.riser


class StaticBoxObstacle(FieldElement):
    """Static oriented box obstacle (exact OBB SDF)."""

    def __init__(
        self,
        uname: str,
        center: np.ndarray | tuple[float, float, float],
        dim: np.ndarray | tuple[float, float, float],
        rpy_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        self.center = np.asarray(center, dtype=np.float64).reshape(3).copy()
        self.dim = np.asarray(dim, dtype=np.float64).reshape(3).copy()
        self._half = 0.5 * self.dim
        self.rot = np.asarray(R_from_seq("xyz")(*rpy_rad), dtype=np.float64)
        ext = np.abs(self.rot) @ self._half
        self._bmin = self.center - ext
        self._bmax = self.center + ext
        super().__init__(
            uname=uname,
            category="static_obstacle",
            is_dynamic=False,
            math_repr=(
                f"OBB center={np.round(self.center, 3).tolist()}, "
                f"dim={np.round(self.dim, 3).tolist()}, "
                f"rpy_deg={np.round(np.degrees(rpy_rad), 1).tolist()}"
            ),
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        if not _aabb_sphere_overlap(self._bmin, self._bmax, p_sphr, r_sphr):
            return []
        q, n, sdist = _obb_closest_point(p_sphr, self.center, self.rot, self._half)
        d_pen = r_sphr - sdist
        if d_pen <= 0.0:
            return []
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=np.zeros(3, dtype=np.float64),
            )
        ]


class StaticCylinderObstacle(FieldElement):
    """Static vertical finite cylinder obstacle."""

    def __init__(
        self,
        uname: str,
        center_xy: tuple[float, float],
        radius: float,
        height: float,
        z_base: float = 0.0,
    ) -> None:
        self.cx = float(center_xy[0])
        self.cy = float(center_xy[1])
        self.radius = float(radius)
        self.height = float(height)
        self.z_base = float(z_base)
        self._bmin = np.array([self.cx - self.radius, self.cy - self.radius, self.z_base], dtype=np.float64)
        self._bmax = np.array(
            [self.cx + self.radius, self.cy + self.radius, self.z_base + self.height],
            dtype=np.float64,
        )
        super().__init__(
            uname=uname,
            category="static_obstacle",
            is_dynamic=False,
            math_repr=(
                f"Cylinder (x-{self.cx:.3g})^2 + (y-{self.cy:.3g})^2 <= {self.radius:.3g}^2, "
                f"z in [{self.z_base:.3g}, {self.z_base + self.height:.3g}]"
            ),
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        if not _aabb_sphere_overlap(self._bmin, self._bmax, p_sphr, r_sphr):
            return []
        q, n, sdist = _cylinder_closest_point(p_sphr, self.cx, self.cy, self.z_base, self.radius, self.height)
        d_pen = r_sphr - sdist
        if d_pen <= 0.0:
            return []
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=np.zeros(3, dtype=np.float64),
            )
        ]


def _cylinder_closest_point(
    p: np.ndarray,
    cx: float,
    cy: float,
    z_base: float,
    radius: float,
    height: float,
) -> tuple[np.ndarray, np.ndarray, float]:
    dx = float(p[0]) - cx
    dy = float(p[1]) - cy
    rho = float(np.hypot(dx, dy))
    z_top = z_base + height
    z_clamped = float(np.clip(p[2], z_base, z_top))
    if rho > radius:
        qx = cx + dx * (radius / rho)
        qy = cy + dy * (radius / rho)
    else:
        qx, qy = float(p[0]), float(p[1])
    q = np.array([qx, qy, z_clamped], dtype=np.float64)
    diff = p - q
    dist = float(np.linalg.norm(diff))
    if dist > 1e-12:
        return q, diff / dist, dist
    # Inside cylinder: nearest boundary is either radial wall or top/bottom cap.
    d_rad = radius - rho
    d_top = z_top - float(p[2])
    d_bot = float(p[2]) - z_base
    if d_rad <= d_top and d_rad <= d_bot:
        nx, ny = (dx / rho, dy / rho) if rho > 1e-12 else (1.0, 0.0)
        q_out = np.array([cx + radius * nx, cy + radius * ny, float(p[2])], dtype=np.float64)
        return q_out, np.array([nx, ny, 0.0], dtype=np.float64), -d_rad
    if d_top <= d_bot:
        q_out = np.array([float(p[0]), float(p[1]), z_top], dtype=np.float64)
        return q_out, np.array([0.0, 0.0, 1.0], dtype=np.float64), -d_top
    q_out = np.array([float(p[0]), float(p[1]), z_base], dtype=np.float64)
    return q_out, np.array([0.0, 0.0, -1.0], dtype=np.float64), -d_bot


class StaticSphereObstacle(FieldElement):
    """Static spherical obstacle: ``||p - c|| <= r``."""

    def __init__(
        self,
        uname: str,
        center: np.ndarray | tuple[float, float, float],
        radius: float,
    ) -> None:
        self.center = np.asarray(center, dtype=np.float64).reshape(3).copy()
        self.radius = float(radius)
        rad3 = np.full(3, self.radius, dtype=np.float64)
        self._bmin = self.center - rad3
        self._bmax = self.center + rad3
        super().__init__(
            uname=uname,
            category="static_obstacle",
            is_dynamic=False,
            math_repr=f"Sphere ||p - {np.round(self.center, 3).tolist()}|| <= {self.radius:.3g}",
        )

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        _ = t
        return self._bmin, self._bmax

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        _ = t
        diff = p_sphr - self.center
        dist = float(np.linalg.norm(diff))
        d_pen = (r_sphr + self.radius) - dist
        if d_pen <= 0.0:
            return []
        n = diff / dist if dist > 1e-12 else np.array([1.0, 0.0, 0.0], dtype=np.float64)
        q = self.center + self.radius * n
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=np.zeros(3, dtype=np.float64),
            )
        ]


class MotionLaw(ABC):
    """Analytical trajectory ``(p(t), v(t))`` for a dynamic obstacle."""

    math_repr: str

    @abstractmethod
    def state(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """Return ``(pos_world(3,), vel_world(3,))`` at time ``t``."""


class SinusoidalMotion(MotionLaw):
    """Harmonic patrol: ``p(t) = p0 + A * sin(omega * t + phase)``."""

    def __init__(
        self,
        p0: np.ndarray | tuple[float, float, float],
        amplitude: np.ndarray | tuple[float, float, float],
        omega: float,
        phase: float = 0.0,
    ) -> None:
        self.p0 = np.asarray(p0, dtype=np.float64).reshape(3).copy()
        self.amplitude = np.asarray(amplitude, dtype=np.float64).reshape(3).copy()
        self.omega = float(omega)
        self.phase = float(phase)
        self.math_repr = (
            f"p(t) = {np.round(self.p0, 3).tolist()} + {np.round(self.amplitude, 3).tolist()} "
            f"* sin({self.omega:.3g}*t + {self.phase:.3g})"
        )

    def state(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        arg = self.omega * float(t) + self.phase
        p = self.p0 + self.amplitude * float(np.sin(arg))
        v = self.amplitude * (self.omega * float(np.cos(arg)))
        return p, v


class CircularMotion(MotionLaw):
    """Planar circular orbit: ``p(t) = c + r * [cos(w*t+phi), sin(w*t+phi), 0]``."""

    def __init__(
        self,
        center: np.ndarray | tuple[float, float, float],
        orbit_radius: float,
        omega: float,
        phase: float = 0.0,
    ) -> None:
        self.center = np.asarray(center, dtype=np.float64).reshape(3).copy()
        self.orbit_radius = float(orbit_radius)
        self.omega = float(omega)
        self.phase = float(phase)
        self.math_repr = (
            f"p(t) = {np.round(self.center, 3).tolist()} + {self.orbit_radius:.3g} "
            f"* [cos({self.omega:.3g}*t + {self.phase:.3g}), sin({self.omega:.3g}*t + {self.phase:.3g}), 0]"
        )

    def state(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        arg = self.omega * float(t) + self.phase
        c = float(np.cos(arg))
        s = float(np.sin(arg))
        r = self.orbit_radius
        w = self.omega
        p = self.center + np.array([r * c, r * s, 0.0], dtype=np.float64)
        v = np.array([-r * w * s, r * w * c, 0.0], dtype=np.float64)
        return p, v


class DynamicObstacle(FieldElement):
    """Moving obstacle (sphere, cylinder, or box) driven by an analytical ``MotionLaw``."""

    def __init__(
        self,
        uname: str,
        shape: str,
        motion: MotionLaw,
        radius: float = 0.25,
        height: float = 0.6,
        dim: np.ndarray | tuple[float, float, float] | None = None,
    ) -> None:
        if shape not in ("sphere", "cylinder", "box"):
            raise ValueError(f"unsupported DynamicObstacle shape: {shape!r}")
        self.shape = shape
        self.motion = motion
        self.radius = float(radius)
        self.height = float(height)
        self.dim = (
            np.array([2.0 * self.radius, 2.0 * self.radius, self.height], dtype=np.float64)
            if dim is None
            else np.asarray(dim, dtype=np.float64).reshape(3).copy()
        )
        self._half = 0.5 * self.dim
        if shape == "sphere":
            shape_desc = f"Sphere(r={self.radius:.3g})"
        elif shape == "cylinder":
            shape_desc = f"Cylinder(r={self.radius:.3g}, h={self.height:.3g})"
        else:
            shape_desc = f"Box(dim={np.round(self.dim, 3).tolist()})"
        super().__init__(
            uname=uname,
            category="dynamic_obstacle",
            is_dynamic=True,
            math_repr=f"Dynamic {shape_desc}, {motion.math_repr}",
        )

    def pose(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        return self.motion.state(t)

    def aabb(self, t: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
        p, _ = self.motion.state(t)
        if self.shape == "sphere":
            ext = np.full(3, self.radius, dtype=np.float64)
            return p - ext, p + ext
        if self.shape == "cylinder":
            return (
                np.array([p[0] - self.radius, p[1] - self.radius, p[2]], dtype=np.float64),
                np.array([p[0] + self.radius, p[1] + self.radius, p[2] + self.height], dtype=np.float64),
            )
        return p - self._half, p + self._half

    def contact_query(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
    ) -> list[FieldContactHit]:
        p_obs, v_obs = self.motion.state(t)
        if self.shape == "sphere":
            diff = p_sphr - p_obs
            dist = float(np.linalg.norm(diff))
            d_pen = (r_sphr + self.radius) - dist
            if d_pen <= 0.0:
                return []
            n = diff / dist if dist > 1e-12 else np.array([1.0, 0.0, 0.0], dtype=np.float64)
            q = p_obs + self.radius * n
        elif self.shape == "cylinder":
            bmin = np.array([p_obs[0] - self.radius, p_obs[1] - self.radius, p_obs[2]], dtype=np.float64)
            bmax = np.array([p_obs[0] + self.radius, p_obs[1] + self.radius, p_obs[2] + self.height], dtype=np.float64)
            if not _aabb_sphere_overlap(bmin, bmax, p_sphr, r_sphr):
                return []
            q, n, sdist = _cylinder_closest_point(
                p_sphr, float(p_obs[0]), float(p_obs[1]), float(p_obs[2]), self.radius, self.height
            )
            d_pen = r_sphr - sdist
            if d_pen <= 0.0:
                return []
        else:
            bmin = p_obs - self._half
            bmax = p_obs + self._half
            if not _aabb_sphere_overlap(bmin, bmax, p_sphr, r_sphr):
                return []
            q, n, sdist = _obb_closest_point(p_sphr, p_obs, np.eye(3, dtype=np.float64), self._half)
            d_pen = r_sphr - sdist
            if d_pen <= 0.0:
                return []
        r_cntc = 0.5 * (q + (p_sphr - r_sphr * n))
        return [
            FieldContactHit(
                element_name=self.uname,
                d_pen=float(d_pen),
                normal=n,
                r_cntc=r_cntc,
                v_surf=v_obs,
            )
        ]
