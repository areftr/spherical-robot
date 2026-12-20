from __future__ import annotations

import numpy as np
from sciutils.linalg import cross

from dynsysutils.physmdl.mechanical.dynamics.common import body_com_world, body_key
from dynsysutils.physmdl.mechanical.mechanism.body import RigidBody, SphericalBody
from dynsysutils.physmdl.mechanical.mechanism.utility.spatialcontact.spatialcontact import (
    CntcForceModel,
    SpatialContact,
)
from sphrrbt.plnt.mdl.field.elements import FieldContactHit
from sphrrbt.plnt.mdl.field.field import Field


class FieldContact(SpatialContact):
    """Multi-element analytical field contact hooked into ``MechanicalModel``.

    Evaluates all active surface and obstacle hits from ``Field`` at time ``self.t``,
    applies ``forcemdl`` (e.g. ``SmoothStickSlip``) to each active contact, and
    contributes the resultant force and torque directly to the sphere's pure
    dynamics equation without modifying ``MechanicalModel``'s structure.
    """

    field: Field
    include_surfaces: bool
    include_obstacles: bool
    active_hits: list[FieldContactHit]
    total_force: np.ndarray
    total_torque_com: np.ndarray

    def __init__(
        self,
        ground: RigidBody,
        sphere: SphericalBody,
        field: Field,
        forcemdl: CntcForceModel,
        uname: str = "field_cntc",
        include_surfaces: bool = True,
        include_obstacles: bool = True,
    ) -> None:
        super().__init__(
            body1=ground,
            body2=sphere,
            forcemdl=forcemdl,
            uname=uname,
            sensed=False,
            sense_deriv=False,
        )
        self.field = field
        self.include_surfaces = bool(include_surfaces)
        self.include_obstacles = bool(include_obstacles)
        self.active_hits = []
        self.total_force = np.zeros(3, dtype=np.float64)
        self.total_torque_com = np.zeros(3, dtype=np.float64)

    def update_kinematics(self) -> None:
        st = self.body2.runtime.frame
        p_sphr = np.asarray(st.runtime.r_o, dtype=np.float64).reshape(3)
        r_sphr = float(self.body2.geo.rad)
        self.active_hits = self.field.query_contacts(
            p_sphr=p_sphr,
            r_sphr=r_sphr,
            t=float(self.runtime.t),
            include_surfaces=self.include_surfaces,
            include_obstacles=self.include_obstacles,
        )
        rt = self.runtime
        rt.cntc_sig = len(self.active_hits) > 0
        if rt.cntc_sig:
            deepest = max(self.active_hits, key=lambda h: h.d_pen)
            rt.d_pen = np.float64(deepest.d_pen)
            rt.r_cntc = deepest.r_cntc.copy()
        else:
            rt.d_pen = np.float64(0.0)
            rt.r_cntc = np.full(3, np.nan, dtype=np.float64)

    def update_force(self) -> None:
        rt = self.runtime
        self.total_force = np.zeros(3, dtype=np.float64)
        self.total_torque_com = np.zeros(3, dtype=np.float64)
        if not self.active_hits:
            rt.F = np.zeros(3, dtype=np.float64)
            rt.Fn = np.zeros(3, dtype=np.float64)
            rt.Ff = np.zeros(3, dtype=np.float64)
            rt.Fn_mag = np.float64(0.0)
            rt.Ff_mag = np.float64(0.0)
            return

        st = self.body2.runtime.frame
        r_o = np.asarray(st.runtime.r_o, dtype=np.float64).reshape(3)
        v_o = np.asarray(st.runtime.v_o, dtype=np.float64).reshape(3)
        omega = np.asarray(st.runtime.omega, dtype=np.float64).reshape(3)
        r_com = body_com_world(self.body2)

        fn_sum = np.zeros(3, dtype=np.float64)
        ff_sum = np.zeros(3, dtype=np.float64)
        f_sum = np.zeros(3, dtype=np.float64)
        tau_sum = np.zeros(3, dtype=np.float64)

        for hit in self.active_hits:
            n = hit.normal
            v_sphr_cntc = v_o + cross(omega, hit.r_cntc - r_o)
            v_rel = v_sphr_cntc - hit.v_surf
            vn_dot = float(np.dot(v_rel, n))
            vn_mag = np.float64(vn_dot)  # positive when separating (SmoothStickSlip: k*d - b*vn)
            vt_vec = v_rel - vn_dot * n
            vt_mag = np.float64(float(np.linalg.norm(vt_vec)))
            fn_mag, ft_mag = self.forcemdl.update_force(
                d_pen=np.float64(hit.d_pen),
                vn_mag=vn_mag,
                vt_mag=vt_mag,
            )
            fn_vec = float(fn_mag) * n
            if float(vt_mag) > np.finfo(np.float64).eps:
                ff_vec = -(vt_vec / float(vt_mag)) * float(ft_mag)
            else:
                ff_vec = np.zeros(3, dtype=np.float64)
            f_hit = fn_vec + ff_vec
            fn_sum += fn_vec
            ff_sum += ff_vec
            f_sum += f_hit
            tau_sum += cross(hit.r_cntc - r_com, f_hit)

        rt.Fn = fn_sum
        rt.Ff = ff_sum
        rt.F = f_sum
        rt.Fn_mag = np.float64(float(np.linalg.norm(fn_sum)))
        rt.Ff_mag = np.float64(float(np.linalg.norm(ff_sum)))
        self.total_force = f_sum
        self.total_torque_com = tau_sum

    def contribute_body_wrench(self, pure_dyn_dict: dict) -> None:
        if not self.active_hits:
            return None
        blk = pure_dyn_dict.get(body_key(self.body2))
        if blk is None:
            return None
        R = np.asarray(self.body2.runtime.frame.runtime.R, dtype=np.float64).reshape(3, 3)
        F_b = R.T @ self.total_force
        tau_b = R.T @ self.total_torque_com
        blk.E = blk.E.reshape(-1) + np.concatenate([F_b, tau_b])
        return None
