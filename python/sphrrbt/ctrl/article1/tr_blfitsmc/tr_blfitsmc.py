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
class SphrRbtTrBlfItsmcCtrl(TrackerObserverController):
    """Section 3 Fixed BLF-ITSMC with Exact Coupled Inversion (initial nominal tracking method)."""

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
        reg: float | np.float64 = 1.0e-9,
        tau_limit: float | np.float64 = 25.0,
        mission_tf: float | np.float64 = 10.0,
    ) -> None:
        conf = CtrlConf()
        conf.enforced = True
        conf.certificate = "classic"
        conf.use_time = False

        param = ControlParam()
        param.rho = np.float64(0.50)
        param.k_b1 = np.float64(float(param.rho) / np.sqrt(2.0))
        param.k_b2 = np.float64(1.50)
        param.k1 = np.float64(2.0)
        param.c_b = np.float64(0.25)
        param.lam_it = np.float64(0.40)
        param.gam_it = np.float64(0.60)
        param.q_ratio = np.float64(5.0 / 7.0)
        param.kappa1 = np.float64(2.0)
        param.eta0 = np.float64(0.60)
        param.beta_sw = np.float64(0.20)
        param.eps_sw = np.float64(0.03)
        param.u_limit = np.float64(50.0)
        param.dt_step = np.float64(1e-2 if ts_update is None else float(ts_update))
        param.reg = np.float64(reg)
        param.tau_limit = np.float64(tau_limit)
        param.mission_tf = np.float64(mission_tf)

        opt = ControllerOpt()

        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom

        runtime = CtrlRuntime()
        runtime.int_z2 = np.zeros(2, dtype=np.float64)
        runtime.last_t = np.float64(-1.0)
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.last_sv_min = np.float64(0.0)
        runtime.barrier_violated = False
        runtime.log_t = []
        runtime.log_s_norm = []
        runtime.log_sv_min = []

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
        self.runtime.int_z2 = np.zeros(2, dtype=np.float64)
        self.runtime.last_t = np.float64(-1.0)
        self.runtime.last_s = np.zeros(2, dtype=np.float64)
        self.runtime.last_sv_min = np.float64(0.0)
        self.runtime.barrier_violated = False
        self.runtime.log_t = []
        self.runtime.log_s_norm = []
        self.runtime.log_sv_min = []

    def _smooth_sign(self, x: np.ndarray, eps: float) -> np.ndarray:
        return x / (np.abs(x) + eps)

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
        binv = np.linalg.solve(gram, bmat.T)
        tau_raw = binv @ rhs
        return np.clip(tau_raw, -float(self.param.tau_limit), float(self.param.tau_limit))

    def feedback_with_ref(
        self, t: np.float64, e: np.ndarray, edot: np.ndarray, a_ref: np.ndarray
    ) -> np.ndarray:
        _ = a_ref
        p = self.param
        rt = self.runtime
        kb1 = float(p.k_b1)
        kb2 = kb1 * kb1
        if np.any(np.abs(e) >= kb1 * 0.995):
            rt.barrier_violated = True
        e_safe = np.clip(e, -kb1 * 0.98, kb1 * 0.98)
        denom = np.maximum(kb2 - e_safe * e_safe, 1e-4)

        v_err = -float(p.k1) * e_safe - float(p.c_b) * e_safe / (2.0 * denom)
        v_err_dot = (-float(p.k1) - float(p.c_b) * (kb2 + e_safe * e_safe) / (2.0 * denom * denom)) * edot
        z2 = edot - v_err

        sgn_z2 = self._smooth_sign(z2, 0.02)
        term_it = float(p.lam_it) * sgn_z2 + float(p.gam_it) * np.power(np.abs(z2) + 1e-12, float(p.q_ratio)) * sgn_z2

        dt = float(t - rt.last_t) if rt.last_t >= 0.0 else float(p.dt_step)
        if dt > 1e-6:
            rt.int_z2 = np.clip(rt.int_z2 + dt * term_it, -4.0, 4.0)
        rt.last_t = t

        s = z2 + rt.int_z2
        eta = float(p.eta0) + float(p.beta_sw) * np.abs(s)
        sgn_s = self._smooth_sign(s, float(p.eps_sw))

        u_cmd = v_err_dot - term_it - float(p.kappa1) * s - eta * sgn_s
        rt.last_s = s
        rt.log_t.append(float(t))
        rt.log_s_norm.append(float(np.linalg.norm(s)))
        return u_cmd

    def feedback(self, t: np.float64, e: np.ndarray, edot: np.ndarray) -> np.ndarray:
        return self.feedback_with_ref(t, e, edot, np.zeros(2, dtype=np.float64))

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
        u_raw = self.feedback_with_ref(t_run, e, edot, a_ref)
        u_clip = np.clip(u_raw, -float(self.param.u_limit), float(self.param.u_limit))
        x_plnt = self.map_output_to_state(y_meas)
        u = self._allocate_nominal(t_run, x_plnt, u_clip, a_ref)
        self.runtime.log_sv_min.append(float(self.runtime.last_sv_min))
        return ControllerResult(u_plnt=u, xdot_ctrl=np.zeros(self.conf.n, dtype=np.float64), dictdata={})
