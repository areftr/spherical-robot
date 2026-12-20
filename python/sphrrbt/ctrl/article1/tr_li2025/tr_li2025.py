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
class SphrRbtTrLi2025Ctrl(TrackerObserverController):
    """Li & Zhan (2025) Adaptive Double-Power Reaching Law SMC (Eqs. 43-45)."""

    def __init__(
        self,
        name: str,
        nu_plnt: int,
        ny_plnt: int,
        iotimespec: IoTimeSpec,
        mdl_nom: MechanicalModel,
        n: int = 0,
        td_update: TimeDomain | None = TimeDomain.Discrete,
        ts_update: float | np.float64 | None = 2e-2,
        tracker: CtrlTrackerConf | None = None,
        reg: float | np.float64 = 1.0e-2,
        tau_limit: float | np.float64 = 100.0,
        mission_tf: float | np.float64 = 10.0,
    ) -> None:
        conf = CtrlConf()
        conf.enforced = False
        conf.certificate = "classic"
        conf.use_time = False

        param = ControlParam()
        param.lam_vec = np.array([5.0, 5.0], dtype=np.float64)
        param.k3 = np.float64(3.0)
        param.k4 = np.float64(3.0)
        param.delta1 = np.float64(0.2)
        param.delta2 = np.float64(1.8)
        param.mu_adapt = np.float64(10.0)
        param.rho_adapt = np.array([15.0, 20.0], dtype=np.float64)
        param.alpha_max = np.float64(8.0)
        param.phi_bl = np.float64(0.05)
        param.u_limit = np.float64(50.0)
        param.dt_step = np.float64(2e-2 if ts_update is None else float(ts_update))
        param.reg = np.float64(reg)
        param.tau_limit = np.float64(tau_limit)
        param.mission_tf = np.float64(mission_tf)

        opt = ControllerOpt()

        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom

        runtime = CtrlRuntime()
        runtime.alpha_hat = np.array([0.5, 0.5], dtype=np.float64)
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.log_t = []
        runtime.log_s_norm = []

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
        self.runtime.alpha_hat = np.array([0.5, 0.5], dtype=np.float64)
        self.runtime.last_s = np.zeros(2, dtype=np.float64)
        self.runtime.log_t = []
        self.runtime.log_s_norm = []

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
        rhs = np.array(
            [u_cmd[0] + a_ref[0] - a0[9], u_cmd[1] + a_ref[1] - a0[10]],
            dtype=np.float64,
        )
        gram = bmat.T @ bmat + float(self.param.reg) * np.eye(2, dtype=np.float64)
        tau_raw = np.linalg.solve(gram, bmat.T) @ rhs
        return np.clip(tau_raw, -float(self.param.tau_limit), float(self.param.tau_limit))

    def feedback(self, t: np.float64, e: np.ndarray, edot: np.ndarray) -> np.ndarray:
        p = self.param
        rt = self.runtime
        s = edot + p.lam_vec * e
        sat_s = np.clip(s / p.phi_bl, -1.0, 1.0)
        abs_s = np.abs(s)

        rt.alpha_hat = np.clip(
            rt.alpha_hat + p.dt_step * (p.mu_adapt / p.rho_adapt) * abs_s,
            0.0,
            float(p.alpha_max),
        )

        u = (
            -p.lam_vec * edot
            - p.k3 * np.power(abs_s, p.delta1) * sat_s
            - p.k4 * np.power(abs_s, p.delta2) * sat_s
            - rt.alpha_hat * sat_s
        )
        rt.last_s = s
        rt.log_t.append(float(t))
        rt.log_s_norm.append(float(np.sqrt(np.dot(s, s))))
        return u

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
        u_raw = self.feedback(t_run, e, edot)
        u_clip = np.clip(u_raw, -float(self.param.u_limit), float(self.param.u_limit))
        x_plnt = self.map_output_to_state(y_meas)
        u = self._allocate_nominal(t_run, x_plnt, u_clip, a_ref)
        return ControllerResult(u_plnt=u, xdot_ctrl=np.zeros(self.conf.n, dtype=np.float64), dictdata={})
