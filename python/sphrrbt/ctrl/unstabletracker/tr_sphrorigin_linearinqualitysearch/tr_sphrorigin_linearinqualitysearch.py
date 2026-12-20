from collections.abc import Callable

import numpy as np
from beartype import beartype
from scipy.optimize import minimize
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


@beartype
class SphrRbtTrSphrOriginLinearInequalitySearchCtrl(TrackerObserverController):
    """Spherical-robot origin tracker using sliding-mode linear inequality QP search."""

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
        gamma = np.array([0.02, 0.02], dtype=np.float64)
        lambda_ = np.array([0.02, 0.02], dtype=np.float64)
        eta = np.array([0.01, 0.01], dtype=np.float64)
        u_limit = np.float64(100.0)

        conf = CtrlConf()
        conf.np_plnt = np_plnt
        conf.nv_plnt = nv_plnt
        param = ControlParam()
        param.gamma = gamma
        param.lambda_ = lambda_
        param.eta = eta
        param.u_limit = u_limit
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

    def _solve_qp_slsqp(
        self,
        A_ineq: np.ndarray,
        b_ineq: np.ndarray,
        A_eq: np.ndarray,
        b_eq: np.ndarray,
        bound_val: float,
    ) -> np.ndarray | None:
        n_u = self.conf.nu_plnt
        H = np.ones((n_u, n_u), dtype=np.float64) + 1e-10 * np.eye(n_u, dtype=np.float64)

        def obj(u: np.ndarray) -> float:
            return float(0.5 * (u @ H @ u))

        def jac(u: np.ndarray) -> np.ndarray:
            return H @ u

        constraints: list[dict] = []
        finite_ineq = np.isfinite(b_ineq)
        if np.any(finite_ineq):
            Ai = A_ineq[finite_ineq, :]
            bi = b_ineq[finite_ineq]
            constraints.append({"type": "ineq", "fun": lambda u, A=Ai, b=bi: b - A @ u})
        nz_eq = np.any(A_eq != 0.0, axis=1)
        if np.any(nz_eq):
            Ae = A_eq[nz_eq, :]
            be = b_eq[nz_eq]
            constraints.append({"type": "eq", "fun": lambda u, A=Ae, b=be: A @ u - b})

        bounds = [(-bound_val, bound_val) for _ in range(n_u)]
        u0 = np.zeros(n_u, dtype=np.float64)
        res = minimize(
            obj,
            u0,
            jac=jac,
            method="SLSQP",
            bounds=bounds,
            constraints=constraints,
            options={"maxiter": 60, "ftol": 1e-6},
        )
        if res.success and np.all(np.isfinite(res.x)):
            return np.asarray(res.x, dtype=np.float64)
        return None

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

        n_u = self.conf.nu_plnt
        p_ref = self.conf.tracker.track_ref.p_ref_trj(t_run)
        v_ref = self.conf.tracker.track_ref.v_ref_trj(t_run)
        a_ref = self.conf.tracker.track_ref.a_ref_trj(t_run)

        r_oSphr = x_plnt[0:3]
        v_oSphr = x_plnt[np_plnt : np_plnt + 3]
        z1 = r_oSphr[0:2] - p_ref[0:2]
        z2 = v_oSphr[0:2] - v_ref[0:2]
        s = self.param.lambda_ * z1 + z2
        a_req = a_ref[0:2] - self.param.lambda_ * z2 - self.param.gamma * s - self.param.eta * np.sign(s)

        u0 = np.zeros(int(mdl_nom.nu), dtype=np.float64)
        mdl_nom.xdot_fcn(t_run, x_plnt, u0)
        eq_uncon = mdl_nom.runtime.equations.motcal_aug_uncon
        ideal_rot = mdl_nom.q_v_motcal_con__coor.size > 0

        f_plnt = -np.linalg.solve(eq_uncon.M, eq_uncon.H)
        g_plnt = np.linalg.solve(eq_uncon.M, eq_uncon.F)

        n_row = eq_uncon.ne
        prog_Aineq = np.zeros((n_row, n_u), dtype=np.float64)
        prog_bineq = np.full(n_row, np.inf, dtype=np.float64)
        prog_Aeq = np.zeros((n_row, n_u), dtype=np.float64)
        prog_beq = np.zeros(n_row, dtype=np.float64)

        if ideal_rot:
            sphr_rad = np.float64(mdl_nom.mechanism.body_dict["sphere"].rad)
            alpha_req = np.array([-a_req[1] / sphr_rad, a_req[0] / sphr_rad], dtype=np.float64)
            if s[0] > 1e-3:
                prog_Aineq[1, :] = g_plnt[1, :]
                prog_bineq[1] = alpha_req[1] - f_plnt[1]
            elif s[0] < -1e-3:
                prog_Aineq[1, :] = -g_plnt[1, :]
                prog_bineq[1] = -(alpha_req[1] - f_plnt[1])
            else:
                prog_Aeq[1, :] = g_plnt[1, :]
                prog_beq[1] = alpha_req[1] - f_plnt[1]

            if s[1] > 1e-3:
                prog_Aineq[0, :] = -g_plnt[0, :]
                prog_bineq[0] = -(alpha_req[0] - f_plnt[0])
            elif s[1] < -1e-3:
                prog_Aineq[0, :] = g_plnt[0, :]
                prog_bineq[0] = alpha_req[0] - f_plnt[0]
            else:
                prog_Aeq[0, :] = g_plnt[0, :]
                prog_beq[0] = alpha_req[0] - f_plnt[0]
        else:
            for idx in (0, 1):
                if s[idx] > 1e-3:
                    prog_Aineq[idx, :] = g_plnt[idx, :]
                    prog_bineq[idx] = a_req[idx] - f_plnt[idx]
                elif s[idx] < -1e-3:
                    prog_Aineq[idx, :] = -g_plnt[idx, :]
                    prog_bineq[idx] = -(a_req[idx] - f_plnt[idx])
                else:
                    prog_Aeq[idx, :] = g_plnt[idx, :]
                    prog_beq[idx] = a_req[idx] - f_plnt[idx]

        u_sol = self._solve_qp_slsqp(prog_Aineq, prog_bineq, prog_Aeq, prog_beq, 100.0)
        if u_sol is None:
            prog_Aineq2 = prog_Aineq.copy()
            prog_Aineq2[2:, :] = 0.0
            prog_bineq2 = prog_bineq.copy()
            prog_bineq2[2:] = np.inf
            u_sol = self._solve_qp_slsqp(prog_Aineq2, prog_bineq2, prog_Aeq, prog_beq, 200.0)
        if u_sol is None:
            u_sol = np.zeros(n_u, dtype=np.float64)

        u_act = np.clip(u_sol, -float(self.param.u_limit), float(self.param.u_limit)) if self.opt.activate else np.zeros(n_u, dtype=np.float64)

        xdot_nom = mdl_nom.xdot_fcn(t_run, x_plnt, u_act)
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
            xdot_nom[np_plnt :],
        ])
        self.runtime.last_xdot_virt = xdot_virt

        dictdata = {"des.x_des": x_c, "des.xdot_des": xdot_virt}
        xdot_ctrl = xdot_virt if self.opt.td_update == TimeDomain.Continuous else np.zeros(0, dtype=np.float64)
        return ControllerResult(u_plnt=u_act, xdot_ctrl=xdot_ctrl, dictdata=dictdata)
