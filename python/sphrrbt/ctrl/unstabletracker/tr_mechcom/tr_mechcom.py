from collections.abc import Callable

import numpy as np
from beartype import beartype
from sciutils.rotation.quaternions import quat_vec2mat

from dynsysutils.controller.mixed.trackerobserver import TrackerObserverController
from dynsysutils.controller.controller import (
    ControlParam,
    ControllerOpt,
    ControllerResult,
    CtrlConf,
    CtrlInternal,
    CtrlTrackerConf,
)
from dynsysutils.enums import TimeDomain
from dynsysutils.physmdl.mechanical.mechanism.body.body import RigidBody
from dynsysutils.physmdl.mechanical.model import MechanicalModel
from dynsysutils.controller.iotimespec import IoTimeSpec


def _identity_output_to_state(y_meas: np.ndarray) -> np.ndarray:
    return y_meas.copy()


@beartype
class SphrRbtTrMechComCtrl(TrackerObserverController):
    """Mechanism center-of-mass virtual-reference tracker."""

    def __init__(
        self,
        name: str,
        nu_plnt: int,
        ny_plnt: int,
        iotimespec: IoTimeSpec | None = None,
        idx_x_o_by_y: np.ndarray | None = None,
        fcn_x_o_by_y: Callable[[np.ndarray], np.ndarray] | None = None,
        td_update: TimeDomain | None = TimeDomain.Continuous,
        ts_update: float | np.float64 | None = None,
        tracker: CtrlTrackerConf | None = None,
        mdl_nom: MechanicalModel | None = None,
        activate: bool = True,
        x0_plnt: np.ndarray | None = None,
    ) -> None:
        if mdl_nom is None:
            raise ValueError(f"{name}: mdl_nom is required")
        if fcn_x_o_by_y is None:
            fcn_x_o_by_y = _identity_output_to_state
        if idx_x_o_by_y is None:
            idx_x_o_by_y = np.arange(int(mdl_nom.n), dtype=np.int64)
        n_ctrl = int(mdl_nom.n)
        np_plnt = sum(j.conf.np_motcal for j in mdl_nom.mechanism.ordered_joints())
        nv_plnt = sum(j.conf.nv_motcal for j in mdl_nom.mechanism.ordered_joints())
        lam = np.float64(2.0)

        conf = CtrlConf()
        conf.np_plnt = np_plnt
        conf.nv_plnt = nv_plnt
        param = ControlParam()
        param.lam = lam
        opt = ControllerOpt()
        opt.activate = activate
        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom

        super().__init__(
            name=name,
            nu_plnt=nu_plnt,
            ny_plnt=ny_plnt,
            iotimespec=iotimespec,
            idx_x_o_by_y=idx_x_o_by_y,
            fcn_x_o_by_y=fcn_x_o_by_y,
            n_plnt=n_ctrl,
            n=n_ctrl,
            td_update=td_update,
            ts_update=ts_update,
            conf=conf,
            param=param,
            opt=opt,
            internal=internal,
            tracker=tracker,
            x0_plnt=x0_plnt,
        )

        ic = (
            x0_plnt.copy()
            if x0_plnt is not None
            else np.zeros(n_ctrl, dtype=np.float64)
        )
        if x0_plnt is None and ic.size > 3:
            ic[3] = np.float64(1.0)
        if self.opt.td_update == TimeDomain.Continuous:
            self.internal.initcond = ic
        else:
            self.runtime.x_desc = ic.copy()
            self.internal.initcond_desc = ic.copy()
        self.runtime.last_xdot_virt = np.zeros(n_ctrl, dtype=np.float64)

    def _desc_step(
        self,
        t_run: np.float64,
        y_meas: np.ndarray,
        t_meas: np.float64,
        dictdata: dict[str, np.ndarray | np.float64],
    ) -> None:
        _ = y_meas
        _ = t_meas
        dt = t_run - self.runtime.t_desc
        self.runtime.x_desc = self.runtime.x_desc + dt * self.runtime.last_xdot_virt
        q_norm = np.linalg.norm(self.runtime.x_desc[3:7])
        if q_norm > 2.0 * np.finfo(float).eps:
            self.runtime.x_desc[3:7] = self.runtime.x_desc[3:7] / q_norm
        else:
            self.runtime.x_desc[3:7] = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.runtime.iStep_desc += 1
        self.runtime.t_desc = t_run
        dictdata["desc.x_desc"] = self.runtime.x_desc
        dictdata["desc.iStep_desc"] = np.float64(self.runtime.iStep_desc)
        dictdata["desc.t_desc"] = self.runtime.t_desc
        dictdata["desc.dt"] = dt

    def _calculate(
        self,
        t_run: np.float64,
        y_meas: np.ndarray,
        t_meas: np.float64,
        x_ctrl: np.ndarray | None = None,
    ) -> ControllerResult:
        _ = t_meas
        mdl_nom = self.internal.mdl_nom
        np_plnt = self.conf.np_plnt
        x_plnt = self.map_output_to_state(y_meas)
        if x_ctrl is not None and x_ctrl.size == int(mdl_nom.n):
            x_c = x_ctrl
        elif self.opt.td_update == TimeDomain.Continuous:
            x_c = self.internal.initcond
        else:
            x_c = self.runtime.x_desc

        u_out = np.zeros(self.conf.nu_plnt, dtype=np.float64)
        xdot_plnt = mdl_nom.xdot_fcn(t_run, x_plnt, u_out)
        mdl_nom._sense_deriv(u_out, xdot_plnt)

        sphr = mdl_nom.mechanism.body_dict["sphere"]
        r_oSphr = sphr.runtime.frame.runtime.r_o
        v_oSphr = sphr.runtime.frame.runtime.v_o
        a_oSphr = sphr.runtime.frame.runtime.a_o

        mass_mech = np.float64(0.0)
        mr_sum = np.zeros(3, dtype=np.float64)
        mv_sum = np.zeros(3, dtype=np.float64)
        ma_sum = np.zeros(3, dtype=np.float64)
        for body in mdl_nom.mechanism.body_dict.values():
            if not isinstance(body, RigidBody) or body.uname == "ground":
                continue
            m = np.float64(body.param.mass)
            r_rel = body.runtime.frame.runtime.R @ body.param.r_c_rel_o_fBody
            r_c = body.runtime.frame.runtime.r_o + r_rel
            v_c = body.runtime.frame.runtime.v_o + np.cross(body.runtime.frame.runtime.omega, r_rel)
            a_c = (
                body.runtime.frame.runtime.a_o
                + np.cross(body.runtime.frame.runtime.alpha, r_rel)
                + np.cross(body.runtime.frame.runtime.omega, np.cross(body.runtime.frame.runtime.omega, r_rel))
            )
            mass_mech += m
            mr_sum += m * r_c
            mv_sum += m * v_c
            ma_sum += m * a_c

        r_cMech = mr_sum / mass_mech - r_oSphr
        v_cMech = mv_sum / mass_mech - v_oSphr
        _a_cMech = ma_sum / mass_mech - a_oSphr

        rho = float(np.linalg.norm(r_cMech))
        if rho >= 1e-12:
            psi = float(np.arctan2(r_cMech[1], r_cMech[0]))
            phi = (
                float(np.arctan2(r_cMech[2], r_cMech[0] / np.cos(psi)))
                if abs(np.sin(psi)) < 5.0 * np.finfo(float).eps
                else float(np.arctan2(r_cMech[2], r_cMech[1] / np.sin(psi)))
            )
            j_mat = np.array(
                [
                    [np.cos(phi) * np.cos(psi), -rho * np.sin(phi) * np.cos(psi), -rho * np.cos(phi) * np.sin(psi)],
                    [np.cos(phi) * np.sin(psi), -rho * np.sin(phi) * np.sin(psi), rho * np.cos(phi) * np.cos(psi)],
                    [np.sin(phi), rho * np.cos(phi), 0.0],
                ],
                dtype=np.float64,
            )
            _omega_cMech = np.linalg.lstsq(j_mat, v_cMech, rcond=None)[0]

        quat_sphr_des = x_c[3:7].copy()
        q_norm = np.linalg.norm(quat_sphr_des)
        if q_norm < 2.0 * np.finfo(float).eps:
            quat_sphr_des = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        else:
            quat_sphr_des = quat_sphr_des / q_norm

        v_oSphr_des = x_c[np_plnt : np_plnt + 3]
        omega_sphr_des = x_c[np_plnt + 3 : np_plnt + 6]
        omega_hjnt_des = x_c[np_plnt + 6 :]
        quat_dot_des = 0.5 * quat_vec2mat(np.concatenate([[0.0], omega_sphr_des])) @ quat_sphr_des
        xdot_virt = np.concatenate([
            v_oSphr_des,
            quat_dot_des,
            omega_hjnt_des,
            xdot_plnt[np_plnt :],
        ])
        self.runtime.last_xdot_virt = xdot_virt

        dictdata = {"des.x_des": x_c, "des.xdot_des": xdot_virt}
        xdot_ctrl = xdot_virt if self.opt.td_update == TimeDomain.Continuous else np.zeros(0, dtype=np.float64)
        return ControllerResult(u_plnt=u_out, xdot_ctrl=xdot_ctrl, dictdata=dictdata)
