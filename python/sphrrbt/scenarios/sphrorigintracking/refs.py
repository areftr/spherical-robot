import numpy as np
from beartype import beartype

from sciutils.trajectory import Trajectory, TranslationalKinematicTrajectory3D


@beartype
class CircleTrackRef(TranslationalKinematicTrajectory3D):
    cx: np.float64
    cy: np.float64
    cz: np.float64
    rad: np.float64
    omega: np.float64

    def __init__(
        self,
        cx: np.float64,
        cy: np.float64,
        rad: np.float64,
        omega: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "circle",
        unit: str = "m",
    ) -> None:
        super().__init__(
            name=name,
            acc_continuous=True,
            unit=unit,
            vel_unit=f"{unit}/s",
            acc_unit=f"{unit}/s^2",
        )
        self.cx = cx
        self.cy = cy
        self.cz = cz
        self.rad = rad
        self.omega = omega

    def describe(self) -> str:
        return (
            f"3D translational kinematic trajectory ({self.name}: circle, "
            f"cx={float(self.cx):g}, cy={float(self.cy):g}, cz={float(self.cz):g}, "
            f"rad={float(self.rad):g}, omega={float(self.omega):g}, unit={self.unit})"
        )

    def pos(self, t: np.float64) -> np.ndarray:
        w = self.omega
        return np.array(
            [self.cx + self.rad * np.cos(w * t), self.cy + self.rad * np.sin(w * t), self.cz],
            dtype=np.float64,
        )

    def vel(self, t: np.float64) -> np.ndarray:
        w = self.omega
        return np.array(
            [-self.rad * w * np.sin(w * t), self.rad * w * np.cos(w * t), np.float64(0.0)],
            dtype=np.float64,
        )

    def acc(self, t: np.float64) -> np.ndarray:
        w = self.omega
        return np.array(
            [-self.rad * w * w * np.cos(w * t), -self.rad * w * w * np.sin(w * t), np.float64(0.0)],
            dtype=np.float64,
        )


@beartype
class LineSegTrackRef(TranslationalKinematicTrajectory3D):
    p0: np.ndarray
    p1: np.ndarray
    tf: np.float64

    def __init__(
        self,
        p0: np.ndarray,
        p1: np.ndarray,
        tf: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "lineseg",
        unit: str = "m",
    ) -> None:
        super().__init__(
            name=name,
            acc_continuous=False,
            unit=unit,
            vel_unit=f"{unit}/s",
            acc_unit=f"{unit}/s^2",
        )
        p0_arr = np.asarray(p0, dtype=np.float64).reshape(-1)
        p1_arr = np.asarray(p1, dtype=np.float64).reshape(-1)
        self.p0 = np.array([p0_arr[0], p0_arr[1], cz if p0_arr.size < 3 else p0_arr[2]], dtype=np.float64)
        self.p1 = np.array([p1_arr[0], p1_arr[1], cz if p1_arr.size < 3 else p1_arr[2]], dtype=np.float64)
        self.tf = tf

    def describe(self) -> str:
        return (
            f"3D translational kinematic trajectory ({self.name}: line, "
            f"p0=[{float(self.p0[0]):g}, {float(self.p0[1]):g}, {float(self.p0[2]):g}], "
            f"p1=[{float(self.p1[0]):g}, {float(self.p1[1]):g}, {float(self.p1[2]):g}], "
            f"tf={float(self.tf):g}, unit={self.unit})"
        )

    def _s(self, t: np.float64) -> np.float64:
        s = t / self.tf
        if s < 0.0:
            s = np.float64(0.0)
        if s > 1.0:
            s = np.float64(1.0)
        return s

    def pos(self, t: np.float64) -> np.ndarray:
        s = self._s(t)
        return (np.float64(1.0) - s) * self.p0 + s * self.p1

    def vel(self, t: np.float64) -> np.ndarray:
        if t < 0.0 or t > self.tf:
            return np.zeros(3, dtype=np.float64)
        return (self.p1 - self.p0) / self.tf

    def acc(self, t: np.float64) -> np.ndarray:
        _ = t
        return np.zeros(3, dtype=np.float64)


@beartype
class SCurveTrackRef(TranslationalKinematicTrajectory3D):
    p0: np.ndarray
    p1: np.ndarray
    amp: np.float64
    tf: np.float64
    cz: np.float64
    normal: np.ndarray

    def __init__(
        self,
        p0: np.ndarray,
        p1: np.ndarray,
        amp: np.float64,
        tf: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "scurve",
    ) -> None:
        super().__init__(name=name)
        self.p0 = np.asarray(p0, dtype=np.float64).reshape(-1)[:2]
        self.p1 = np.asarray(p1, dtype=np.float64).reshape(-1)[:2]
        self.amp = amp
        self.tf = tf
        self.cz = cz
        delta = self.p1 - self.p0
        nrm = np.sqrt(np.dot(delta, delta))
        if nrm < np.float64(1e-8):
            self.normal = np.array([0.0, 1.0], dtype=np.float64)
        else:
            self.normal = np.array([-delta[1], delta[0]], dtype=np.float64) / nrm

    def _s(self, t: np.float64) -> tuple[np.float64, np.float64]:
        if t <= np.float64(0.0):
            return np.float64(0.0), np.float64(0.0)
        if t >= self.tf:
            return np.float64(1.0), np.float64(0.0)
        s = t / self.tf
        ds = np.float64(1.0) / self.tf
        return s, ds

    def pos(self, t: np.float64) -> np.ndarray:
        s, _ds = self._s(t)
        lat = self.amp * np.sin(np.float64(2.0) * np.pi * s)
        p2 = self.p0 + s * (self.p1 - self.p0) + lat * self.normal
        return np.array([p2[0], p2[1], self.cz], dtype=np.float64)

    def vel(self, t: np.float64) -> np.ndarray:
        s, ds = self._s(t)
        dlat = self.amp * np.float64(2.0) * np.pi * np.cos(np.float64(2.0) * np.pi * s) * ds
        v2 = ds * (self.p1 - self.p0) + dlat * self.normal
        return np.array([v2[0], v2[1], np.float64(0.0)], dtype=np.float64)

    def acc(self, t: np.float64) -> np.ndarray:
        s, ds = self._s(t)
        d2lat = -self.amp * (np.float64(2.0) * np.pi) ** 2 * np.sin(np.float64(2.0) * np.pi * s) * ds * ds
        a2 = d2lat * self.normal
        return np.array([a2[0], a2[1], np.float64(0.0)], dtype=np.float64)


@beartype
class LemniscateTrackRef(TranslationalKinematicTrajectory3D):
    cx: np.float64
    cy: np.float64
    cz: np.float64
    a: np.float64
    omega: np.float64

    def __init__(
        self,
        cx: np.float64,
        cy: np.float64,
        a: np.float64,
        omega: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "lemniscate",
    ) -> None:
        super().__init__(name=name)
        self.cx = cx
        self.cy = cy
        self.cz = cz
        self.a = a
        self.omega = omega

    def _shape(self, t: np.float64) -> tuple[np.float64, np.float64, np.float64, np.float64]:
        th = self.omega * t
        s = np.sin(th)
        c = np.cos(th)
        d = np.float64(1.0) + s * s
        x = self.a * c / d
        y = self.a * s * c / d
        dx_dth = -self.a * s * (d + np.float64(2.0) * c * c) / (d * d)
        dy_dth = self.a * (np.cos(np.float64(2.0) * th) * d - np.float64(2.0) * s * s * c * c) / (d * d)
        return x, y, dx_dth, dy_dth

    def pos(self, t: np.float64) -> np.ndarray:
        x, y, _dx, _dy = self._shape(t)
        return np.array([self.cx + x, self.cy + y, self.cz], dtype=np.float64)

    def vel(self, t: np.float64) -> np.ndarray:
        _x, _y, dx, dy = self._shape(t)
        return np.array([dx * self.omega, dy * self.omega, np.float64(0.0)], dtype=np.float64)

    def acc(self, t: np.float64) -> np.ndarray:
        dt = np.float64(1e-4)
        v1 = self.vel(t + dt)
        v0 = self.vel(t - dt)
        return (v1 - v0) / (np.float64(2.0) * dt)


@beartype
class SpiralTrackRef(TranslationalKinematicTrajectory3D):
    cx: np.float64
    cy: np.float64
    cz: np.float64
    r0: np.float64
    r1: np.float64
    omega: np.float64
    tf: np.float64

    def __init__(
        self,
        cx: np.float64,
        cy: np.float64,
        r0: np.float64,
        r1: np.float64,
        omega: np.float64,
        tf: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "spiral",
    ) -> None:
        super().__init__(name=name)
        self.cx = cx
        self.cy = cy
        self.cz = cz
        self.r0 = r0
        self.r1 = r1
        self.omega = omega
        self.tf = tf

    def _rad(self, t: np.float64) -> tuple[np.float64, np.float64]:
        s = t / self.tf
        if s <= np.float64(0.0):
            return self.r0, np.float64(0.0)
        if s >= np.float64(1.0):
            return self.r1, np.float64(0.0)
        r = self.r0 + (self.r1 - self.r0) * s
        dr = (self.r1 - self.r0) / self.tf
        return r, dr

    def pos(self, t: np.float64) -> np.ndarray:
        r, _dr = self._rad(t)
        th = self.omega * t
        return np.array([self.cx + r * np.cos(th), self.cy + r * np.sin(th), self.cz], dtype=np.float64)

    def vel(self, t: np.float64) -> np.ndarray:
        r, dr = self._rad(t)
        th = self.omega * t
        c = np.cos(th)
        s = np.sin(th)
        return np.array([dr * c - r * self.omega * s, dr * s + r * self.omega * c, np.float64(0.0)], dtype=np.float64)

    def acc(self, t: np.float64) -> np.ndarray:
        r, dr = self._rad(t)
        th = self.omega * t
        c = np.cos(th)
        s = np.sin(th)
        w = self.omega
        return np.array(
            [
                -np.float64(2.0) * dr * w * s - r * w * w * c,
                np.float64(2.0) * dr * w * c - r * w * w * s,
                np.float64(0.0),
            ],
            dtype=np.float64,
        )


@beartype
class PolylineTrackRef(TranslationalKinematicTrajectory3D):
    waypoints: np.ndarray
    tf: np.float64
    cz: np.float64
    nseg: int

    def __init__(
        self,
        waypoints: np.ndarray,
        tf: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "polyline",
    ) -> None:
        super().__init__(name=name, acc_continuous=False)
        self.waypoints = waypoints
        self.tf = tf
        self.cz = cz
        self.nseg = int(waypoints.shape[0] - 1)

    def _seg(self, t: np.float64) -> tuple[int, np.float64, np.float64]:
        if t <= np.float64(0.0) or self.nseg < 1:
            return 0, np.float64(0.0), np.float64(0.0)
        if t >= self.tf:
            return self.nseg - 1, np.float64(1.0), np.float64(0.0)
        dt = self.tf / np.float64(self.nseg)
        i = int(t / dt)
        if i >= self.nseg:
            i = self.nseg - 1
        tau = (t - np.float64(i) * dt) / dt
        return i, tau, np.float64(1.0) / dt

    def pos(self, t: np.float64) -> np.ndarray:
        i, tau, _ds = self._seg(t)
        p0 = self.waypoints[i]
        p1 = self.waypoints[i + 1]
        p2 = (np.float64(1.0) - tau) * p0[:2] + tau * p1[:2]
        return np.array([p2[0], p2[1], self.cz], dtype=np.float64)

    def vel(self, t: np.float64) -> np.ndarray:
        i, _tau, ds = self._seg(t)
        if ds == np.float64(0.0):
            return np.zeros(3, dtype=np.float64)
        v2 = ds * (self.waypoints[i + 1][:2] - self.waypoints[i][:2])
        return np.array([v2[0], v2[1], np.float64(0.0)], dtype=np.float64)

    def acc(self, t: np.float64) -> np.ndarray:
        _ = t
        return np.zeros(3, dtype=np.float64)


@beartype
class LissajousTrackRef(TranslationalKinematicTrajectory3D):
    cx: np.float64
    cy: np.float64
    cz: np.float64
    ax: np.float64
    ay: np.float64
    nx: np.float64
    ny: np.float64
    omega: np.float64
    phase: np.float64

    def __init__(
        self,
        cx: np.float64,
        cy: np.float64,
        ax: np.float64,
        ay: np.float64,
        nx: np.float64,
        ny: np.float64,
        omega: np.float64,
        phase: np.float64,
        cz: np.float64 = np.float64(0.0),
        name: str = "lissajous",
    ) -> None:
        super().__init__(name=name)
        self.cx = cx
        self.cy = cy
        self.cz = cz
        self.ax = ax
        self.ay = ay
        self.nx = nx
        self.ny = ny
        self.omega = omega
        self.phase = phase

    def pos(self, t: np.float64) -> np.ndarray:
        return np.array(
            [
                self.cx + self.ax * np.sin(self.nx * self.omega * t + self.phase),
                self.cy + self.ay * np.sin(self.ny * self.omega * t),
                self.cz,
            ],
            dtype=np.float64,
        )

    def vel(self, t: np.float64) -> np.ndarray:
        return np.array(
            [
                self.ax * self.nx * self.omega * np.cos(self.nx * self.omega * t + self.phase),
                self.ay * self.ny * self.omega * np.cos(self.ny * self.omega * t),
                np.float64(0.0),
            ],
            dtype=np.float64,
        )

    def acc(self, t: np.float64) -> np.ndarray:
        wx = self.nx * self.omega
        wy = self.ny * self.omega
        return np.array(
            [
                -self.ax * wx * wx * np.sin(wx * t + self.phase),
                -self.ay * wy * wy * np.sin(wy * t),
                np.float64(0.0),
            ],
            dtype=np.float64,
        )


class _TrajectoryPathFn:
    """Picklable callable wrapper returning (pos, vel, acc) for a Trajectory."""

    def __init__(self, ref: Trajectory) -> None:
        self.ref = ref

    def __call__(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        tt = np.float64(t)
        p_raw = self.ref.value(tt)
        v_raw = self.ref.deriv(tt)
        a_raw = self.ref.deriv2(tt)
        p = np.zeros(3, dtype=np.float64)
        v = np.zeros(3, dtype=np.float64)
        a = np.zeros(3, dtype=np.float64)
        n = min(3, p_raw.size)
        p[:n] = p_raw[:n]
        v[:n] = v_raw[:n]
        a[:n] = a_raw[:n]
        return p, v, a


def path_fn_of(ref: Trajectory) -> _TrajectoryPathFn:
    return _TrajectoryPathFn(ref)


def train_curves() -> list[TranslationalKinematicTrajectory3D]:
    refs: list[TranslationalKinematicTrajectory3D] = [
        CircleTrackRef(
            cx=np.float64(0.0),
            cy=np.float64(0.0),
            rad=np.float64(0.25),
            omega=np.float64(1.0),
            name="circ_a",
        ),
        CircleTrackRef(
            cx=np.float64(0.0),
            cy=np.float64(0.0),
            rad=np.float64(0.45),
            omega=np.float64(0.4),
            name="circ_b",
        ),
        LineSegTrackRef(
            p0=np.array([0.2, -0.2], dtype=np.float64),
            p1=np.array([-0.3, 0.4], dtype=np.float64),
            tf=np.float64(10.0),
            name="line",
        ),
        SCurveTrackRef(
            p0=np.array([-0.35, -0.1], dtype=np.float64),
            p1=np.array([0.35, 0.15], dtype=np.float64),
            amp=np.float64(0.18),
            tf=np.float64(10.0),
            name="scurve",
        ),
        SCurveTrackRef(
            p0=np.array([0.3, 0.25], dtype=np.float64),
            p1=np.array([-0.25, -0.3], dtype=np.float64),
            amp=np.float64(-0.22),
            tf=np.float64(10.0),
            name="scurve_b",
        ),
        LemniscateTrackRef(
            cx=np.float64(0.0),
            cy=np.float64(0.0),
            a=np.float64(0.35),
            omega=np.float64(0.6),
            name="lemniscate",
        ),
        SpiralTrackRef(
            cx=np.float64(0.0),
            cy=np.float64(0.0),
            r0=np.float64(0.08),
            r1=np.float64(0.32),
            omega=np.float64(0.7),
            tf=np.float64(10.0),
            name="spiral",
        ),
    ]
    return refs

