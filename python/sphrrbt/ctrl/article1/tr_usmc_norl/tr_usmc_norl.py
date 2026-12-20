import numpy as np
from beartype import beartype

from dynsysutils.controller.mixed.trackerobserver import TrackerObserverController
from dynsysutils.controller.controller import (
    ControlParam,
    ControllerOpt,
    ControllerResult,
    CtrlConf,
    CtrlInternal,
    CtrlRuntime,
    CtrlTrackerConf,
)
from dynsysutils.controller.iotimespec import IoTimeSpec
from dynsysutils.enums import TimeDomain
from dynsysutils.physmdl.mechanical.model import MechanicalModel


def _identity_output_to_state(y_meas: np.ndarray) -> np.ndarray:
    return y_meas.copy()


@beartype
class SphrRbtTrUsmcNoRlCtrl(TrackerObserverController):
    """Pure Certified Spherical-BLF USMC Ablation (R_RL = 0, no RL residual)."""

    def __init__(
        self,
        name: str,
        nu_plnt: int,
        ny_plnt: int,
        iotimespec: IoTimeSpec,
        mdl_nom: MechanicalModel,
        n: int = 0,
        td_update: TimeDomain | None = TimeDomain.Discrete,
        ts_update: float | np.float64 | None = 1e-2,
        tracker: CtrlTrackerConf | None = None,
        reg: float | np.float64 = 1.0e-4,
        tau_limit: float | np.float64 = 25.0,
        mission_tf: float | np.float64 = 10.0,
    ) -> None:
        conf = CtrlConf()
        conf.enforced = True
        conf.certificate = "residual"
        conf.use_time = False

        param = ControlParam()
        param.rho = np.float64(0.50)
        param.lam = np.float64(2.0)
        param.k_b = np.float64(0.15)
        param.k_slide = np.float64(1.5)
        param.eps_layer = np.float64(0.08)
        param.rl_bound = np.float64(0.0)
        param.delta_B = np.float64(0.25)
        param.delta_B_bar = np.float64(0.25)
        param.D0 = np.float64(0.40)
        param.D1 = np.float64(0.25)
        param.D2 = np.float64(0.25)
        param.gamma_cert = np.float64(2.0)
        param.b_min = np.float64(1.0 - float(param.delta_B))
        param.b_max = np.float64(1.0 + float(param.delta_B_bar))
        param.s_ult = np.float64(float(param.eps_layer) / (float(param.gamma_cert) - 1.0))
        expo = -(float(param.s_ult) ** 2) / (2.0 * float(param.lam) * float(param.k_b))
        param.e_ult = np.float64(float(param.rho) * np.sqrt(1.0 - np.exp(expo)))
        param.u_limit = np.float64(50.0)
        param.reg = np.float64(reg)
        param.tau_limit = np.float64(tau_limit)
        param.mission_tf = np.float64(mission_tf)

        opt = ControllerOpt()

        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom

        runtime = CtrlRuntime()
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.last_sv_min = np.float64(0.0)
        runtime.log_t = []
        runtime.log_s_norm = []
        runtime.log_kappa = []
        runtime.log_sv_min = []
        runtime.log_v1 = []

        super().__init__(
            name=name,
            nu_plnt=nu_plnt,
            ny_plnt=ny_plnt,
            iotimespec=iotimespec,
            idx_x_o_by_y=np.arange(int(mdl_nom.n), dtype=np.int64),
            fcn_x_o_by_y=_identity_output_to_state,
            n=n,
            td_update=td_update,
            ts_update=ts_update,
            use_desc_step=(n > 0),
            tracker=tracker,
            conf=conf,
            param=param,
            opt=opt,
            internal=internal,
            runtime=runtime,
        )

    def reset(self) -> None:
        super().reset()
        rt = self.runtime
        rt.last_s = np.zeros(2, dtype=np.float64)
        rt.last_sv_min = np.float64(0.0)
        rt.log_t = []
        rt.log_s_norm = []
        rt.log_kappa = []
        rt.log_sv_min = []
        rt.log_v1 = []

    def _allocate_nominal(
        self,
        t: np.float64,
        x: np.ndarray,
        u_cmd: np.ndarray,
        a_ref: np.ndarray,
    ) -> np.ndarray:
        mdl_nom = self.internal.mdl_nom
        z = np.zeros(2, dtype=np.float64)
        a0 = mdl_nom.xdot_fcn(t, x, z)
        b1 = mdl_nom.xdot_fcn(t, x, np.array([1.0, 0.0], dtype=np.float64)) - a0
        b2 = mdl_nom.xdot_fcn(t, x, np.array([0.0, 1.0], dtype=np.float64)) - a0
        bmat = np.column_stack([b1[9:11], b2[9:11]])
        sv = np.linalg.svd(bmat, compute_uv=False)
        self.runtime.last_sv_min = np.float64(sv[-1])
        rhs = np.array(
            [u_cmd[0] + a_ref[0] - a0[9], u_cmd[1] + a_ref[1] - a0[10]],
            dtype=np.float64,
        )
        gram = bmat.T @ bmat + float(self.param.reg) * np.eye(2, dtype=np.float64)
        tau_raw = np.linalg.solve(gram, bmat.T) @ rhs
        return np.clip(tau_raw, -float(self.param.tau_limit), float(self.param.tau_limit))

    def _compute_blf_shield(
        self,
        e: np.ndarray,
        edot: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, float, float]:
        p = self.param
        rho2 = float(p.rho) ** 2
        e_sq = float(np.dot(e, e))
        if e_sq >= 0.99 * rho2:
            scale_e = np.sqrt(0.99 * rho2 / e_sq)
            e_eff = e * scale_e
            e_sq_eff = 0.99 * rho2
        else:
            e_eff = e
            e_sq_eff = e_sq
        denom = rho2 - e_sq_eff
        v1 = 0.5 * float(np.log(rho2 / denom))

        kb = float(p.k_b)
        lam = float(p.lam)
        v_err = -lam * e_eff - (kb / (2.0 * denom)) * e_eff
        edot_dot_e = float(np.dot(e_eff, edot))
        v_err_dot = (
            -(lam + kb / (2.0 * denom)) * edot
            - (kb * edot_dot_e / (denom * denom)) * e_eff
        )

        s = edot - v_err
        nrm_s = float(np.sqrt(np.dot(s, s)))
        nrm_e = float(np.sqrt(e_sq_eff))
        nrm_ed = float(np.sqrt(np.dot(edot, edot)))
        nrm_vd = float(np.sqrt(np.dot(v_err_dot, v_err_dot)))

        psi = (
            float(p.D0)
            + float(p.D1) * nrm_e
            + float(p.D2) * nrm_ed
            + float(p.delta_B_bar) * nrm_vd
        )
        kappa = (float(p.gamma_cert) / float(p.b_min)) * psi

        u_cmd = (
            v_err_dot
            - float(p.k_slide) * s
            - kappa * s / (nrm_s + float(p.eps_layer))
        )
        return u_cmd, s, kappa, v1

    def _calculate(
        self,
        t_run: np.float64,
        y_meas: np.ndarray,
        t_meas: np.float64,
        x_ctrl: np.ndarray | None = None,
    ) -> ControllerResult:
        _ = (t_meas, x_ctrl)
        pos, vel, p_ref, v_ref = self.tracked_pos_vel(y_meas, t_run)
        a_ref = np.asarray(self.conf.tracker.track_ref.a_ref_trj(t_run), dtype=np.float64)[:2]
        e = pos - p_ref
        edot = vel - v_ref
        x_plnt = self.map_output_to_state(y_meas)

        u_raw, s, kappa, v1 = self._compute_blf_shield(e, edot)
        self.runtime.last_s = s
        self.runtime.log_t.append(float(t_run))
        self.runtime.log_s_norm.append(float(np.linalg.norm(s)))
        self.runtime.log_kappa.append(float(kappa))
        self.runtime.log_v1.append(float(v1))

        u_clip = np.clip(u_raw, -float(self.param.u_limit), float(self.param.u_limit))
        u = self._allocate_nominal(t_run, x_plnt, u_clip, a_ref)
        self.runtime.log_sv_min.append(float(self.runtime.last_sv_min))
        return ControllerResult(u_plnt=u, xdot_ctrl=np.zeros(self.conf.n, dtype=np.float64), dictdata={})
