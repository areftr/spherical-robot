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
from dynsysutils.physmdl.mechanical.model import MechanicalModel
from dynsysutils.controller.iotimespec import IoTimeSpec


def _identity_output_to_state(y_meas: np.ndarray) -> np.ndarray:
    return y_meas.copy()


def _bounded_sign(x: np.ndarray, c: np.float64 = np.float64(1e-3)) -> np.ndarray:
    return np.sign(x) * np.maximum(0.0, np.abs(x) - c)


@beartype
class SphrRbtTrSphrOriginDirectCtrl(TrackerObserverController):
    """Direct coupled-dynamics spherical-robot origin virtual-reference tracker."""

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
        beta_vec = np.array([0.02, 0.02], dtype=np.float64)
        eta_vec = np.array([0.02, 0.02], dtype=np.float64)
        c1 = np.array([2.0, 2.0], dtype=np.float64)
        c2 = np.array([8.0, 8.0], dtype=np.float64)

        conf = CtrlConf()
        conf.np_plnt = np_plnt
        conf.nv_plnt = nv_plnt
        param = ControlParam()
        param.beta_vec = beta_vec
        param.eta_vec = eta_vec
        param.c1 = c1
        param.c2 = c2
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

        p_ref = self.conf.tracker.track_ref.p_ref_trj(t_run)
        v_ref = self.conf.tracker.track_ref.v_ref_trj(t_run)
        a_ref = self.conf.tracker.track_ref.a_ref_trj(t_run)

        r_oSphr = x_plnt[0:3]
        v_oSphr = x_plnt[np_plnt : np_plnt + 3]
        z1 = r_oSphr[0:2] - p_ref[0:2]
        z2 = v_oSphr[0:2] - v_ref[0:2]
        s = self.param.beta_vec * z1 + z2
        a_req = a_ref[0:2] - self.param.c1 * z2 - self.param.c2 * s - self.param.eta_vec * _bounded_sign(s)

        u0 = np.zeros(int(mdl_nom.nu), dtype=np.float64)
        mdl_nom.xdot_fcn(t_run, x_plnt, u0)
        eq_uncon = mdl_nom.runtime.equations.motcal_aug_uncon
        ideal_rot = mdl_nom.q_v_motcal_con__coor.size > 0

        sphr_rad = np.float64(mdl_nom.mechanism.body_dict["sphere"].rad)
        n_hndl = len(mdl_nom.mechanism.group("hndl").components)

        if ideal_rot:
            a_target = np.array([-a_req[1] / sphr_rad, a_req[0] / sphr_rad], dtype=np.float64)
            sec1 = np.array([0, 1], dtype=np.int64)
            sec2 = np.array([2], dtype=np.int64)
            sec3 = np.arange(3, 3 + n_hndl, dtype=np.int64)
        else:
            a_target = a_req[0:2]
            sec1 = np.array([0, 1], dtype=np.int64)
            sec2 = np.arange(2, 6, dtype=np.int64)
            sec3 = np.arange(6, 6 + n_hndl, dtype=np.int64)

        M_dyn = eq_uncon.M
        H_dyn = eq_uncon.H
        F_dyn = eq_uncon.F
        E_dyn = eq_uncon.E

        A_mod = np.block([
            [M_dyn[np.ix_(sec1, sec2)], M_dyn[np.ix_(sec1, sec3)], F_dyn[sec1, :]],
            [M_dyn[np.ix_(sec2, sec2)], M_dyn[np.ix_(sec2, sec3)], F_dyn[sec2, :]],
            [M_dyn[np.ix_(sec3, sec2)], M_dyn[np.ix_(sec3, sec3)], -F_dyn[sec3, :]],
        ])
        B_mod = np.concatenate([
            E_dyn[sec1] - H_dyn[sec1] - M_dyn[np.ix_(sec1, sec1)] @ a_target,
            E_dyn[sec2] - H_dyn[sec2] - M_dyn[np.ix_(sec2, sec1)] @ a_target,
            E_dyn[sec3] - H_dyn[sec3] - M_dyn[np.ix_(sec3, sec1)] @ a_target,
        ])
        x_mod = np.linalg.lstsq(
            A_mod.T @ A_mod + 1e-8 * np.eye(A_mod.shape[1]),
            A_mod.T @ B_mod,
            rcond=None,
        )[0]

        if ideal_rot:
            alpha_sphr_des = np.concatenate([a_target, x_mod[0:1]])
            r_cntc_rel_oSphr = np.array([0.0, 0.0, -sphr_rad], dtype=np.float64)
            a_oSphr_des = np.cross(r_cntc_rel_oSphr, alpha_sphr_des)
            alpha_hjnt_des = x_mod[1 : 1 + n_hndl]
            u_plnt = x_mod[1 + n_hndl : 1 + 2 * n_hndl]
        else:
            a_oSphr_des = np.concatenate([a_target, x_mod[0:1]])
            alpha_sphr_des = x_mod[1:4]
            u_plnt = x_mod[4 : 4 + n_hndl]
            alpha_hjnt_des = x_mod[4 + n_hndl : 4 + 2 * n_hndl]

        if not self.opt.activate:
            u_plnt = np.zeros(self.conf.nu_plnt, dtype=np.float64)

        quat_sphr_des = x_c[3:7].copy()
        q_norm = np.linalg.norm(quat_sphr_des)
        if q_norm < 2.0 * np.finfo(float).eps:
            quat_sphr_des = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        else:
            quat_sphr_des = quat_sphr_des / q_norm

        v_oSphr_des = x_c[np_plnt : np_plnt + 3]
        omega_sphr_des = x_c[np_plnt + 3 : np_plnt + 6]
        omega_hjnt_des = x_c[np_plnt + 6 : np_plnt + 6 + n_hndl]
        quat_dot_des = 0.5 * quat_vec2mat(np.concatenate([[0.0], omega_sphr_des])) @ quat_sphr_des
        xdot_virt = np.concatenate([
            v_oSphr_des,
            quat_dot_des,
            omega_hjnt_des,
            a_oSphr_des,
            alpha_sphr_des,
            alpha_hjnt_des,
        ])
        self.runtime.last_xdot_virt = xdot_virt

        dictdata = {"des.x_des": x_c, "des.xdot_des": xdot_virt}
        xdot_ctrl = xdot_virt if self.opt.td_update == TimeDomain.Continuous else np.zeros(0, dtype=np.float64)
        return ControllerResult(u_plnt=u_plnt, xdot_ctrl=xdot_ctrl, dictdata=dictdata)
