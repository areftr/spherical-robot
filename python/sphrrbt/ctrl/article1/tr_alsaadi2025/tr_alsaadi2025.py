import numpy as np
import torch
from beartype import beartype

from dynsysutils.controller.by_method.rl import RlController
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
from dynsysutils.datalib.runrec import RunRec
from dynsysutils.enums import TimeDomain
from dynsysutils.physmdl.mechanical.model import MechanicalModel


def _identity_output_to_state(y_meas: np.ndarray) -> np.ndarray:
    return y_meas.copy()


def _make_gain_net(device: torch.device) -> torch.nn.Sequential:
    return torch.nn.Sequential(
        torch.nn.Linear(4, 24),
        torch.nn.Tanh(),
        torch.nn.Linear(24, 24),
        torch.nn.Tanh(),
        torch.nn.Linear(24, 4),
    ).to(device)


@beartype
class SphrRbtTrAlsaadi2025Ctrl(TrackerObserverController, RlController):
    """Alsaadi (2025) Physics-Informed Neural Terminal Sliding Mode Control."""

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
        learning: bool = True,
        use_gpu: bool | None = None,
    ) -> None:
        conf = CtrlConf()
        conf.enforced = False
        conf.certificate = "open"
        conf.use_time = False

        param = ControlParam()
        param.rho = np.float64(0.5)
        param.pq_ratio = np.float64(5.0 / 7.0)
        param.eps_s = np.float64(0.02)
        param.k_sw = np.float64(1.5)
        param.delta_lin = np.float64(1.5)
        param.phi_bl = np.float64(0.05)
        param.alpha_bounds = (0.8, 3.0)
        param.mu_bounds = (0.5, 2.5)
        param.u_limit = np.float64(50.0)
        param.reg = np.float64(reg)
        param.tau_limit = np.float64(tau_limit)
        param.mission_tf = np.float64(mission_tf)

        opt = ControllerOpt()
        opt.learning = learning
        opt.use_gpu = use_gpu

        dev = RlController.pick_device(bool(use_gpu))
        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom
        internal.device = dev
        internal.gain_net = _make_gain_net(dev)
        internal.opt_net = torch.optim.Adam(internal.gain_net.parameters(), lr=5e-3)
        internal.ep_returns = []

        runtime = CtrlRuntime()
        runtime.buf_e = []
        runtime.buf_ed = []
        runtime.buf_r = []
        runtime.buf_ucmd = []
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
        rt = self.runtime
        rt.buf_e = []
        rt.buf_ed = []
        rt.buf_r = []
        rt.buf_ucmd = []
        rt.last_s = np.zeros(2, dtype=np.float64)
        rt.log_t = []
        rt.log_s_norm = []

    def reset_policy(self) -> None:
        it = self.internal
        it.gain_net = _make_gain_net(it.device)
        it.opt_net = torch.optim.Adam(it.gain_net.parameters(), lr=5e-3)
        it.ep_returns = []
        rt = self.runtime
        rt.buf_e = []
        rt.buf_ed = []
        rt.buf_r = []
        rt.buf_ucmd = []

    def tensors_cpu(self) -> dict[str, torch.Tensor]:
        it = self.internal
        packed = {f"net.{k}": v.detach().cpu() for k, v in it.gain_net.state_dict().items()}
        packed["ep_returns"] = torch.tensor(it.ep_returns, dtype=torch.float32)
        return packed

    def load_tensors(self, blob: dict[str, torch.Tensor]) -> None:
        it = self.internal
        sd = {k[4:]: v.to(it.device) for k, v in blob.items() if k.startswith("net.")}
        if sd:
            it.gain_net.load_state_dict(sd)
        if "ep_returns" in blob:
            it.ep_returns = [float(v) for v in blob["ep_returns"].tolist()]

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

    def _stability_check_gains(self, e: np.ndarray, edot: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        p = self.param
        inp = np.concatenate([e, edot]).astype(np.float32)
        raw = RlController.eval_mlp_numpy(self.internal.gain_net, inp)
        sp = np.logaddexp(0.0, raw)
        alpha_arr = np.clip(sp[0:2], p.alpha_bounds[0], p.alpha_bounds[1]).astype(np.float64)
        mu_arr = np.clip(sp[2:4], p.mu_bounds[0], p.mu_bounds[1]).astype(np.float64)
        return alpha_arr, mu_arr

    def _tsmc_law_torch(
        self,
        e_t: torch.Tensor,
        ed_t: torch.Tensor,
        alpha_t: torch.Tensor,
        mu_t: torch.Tensor,
    ) -> torch.Tensor:
        p = self.param
        pq = float(p.pq_ratio)
        abs_e = torch.abs(e_t)
        s2 = ed_t + alpha_t * torch.pow(abs_e + 1e-8, pq) * torch.sign(e_t)
        d_term = alpha_t * pq * torch.pow(abs_e + float(p.eps_s), pq - 1.0) * ed_t
        sat_s2 = torch.clamp(s2 / float(p.phi_bl), -1.0, 1.0)
        return -d_term - float(p.k_sw) * sat_s2 - float(p.delta_lin) * s2 - mu_t * torch.pow(torch.abs(s2) + 1e-8, pq) * sat_s2

    def feedback(self, t: np.float64, e: np.ndarray, edot: np.ndarray) -> np.ndarray:
        p = self.param
        rt = self.runtime
        alpha_hat, mu_hat = self._stability_check_gains(e, edot)
        pq = float(p.pq_ratio)
        abs_e = np.abs(e)
        s2 = edot + alpha_hat * np.power(abs_e, pq) * np.sign(e)
        d_term = alpha_hat * pq * np.power(abs_e + float(p.eps_s), pq - 1.0) * edot
        sat_s2 = np.clip(s2 / float(p.phi_bl), -1.0, 1.0)
        u = (
            -d_term
            - float(p.k_sw) * sat_s2
            - float(p.delta_lin) * s2
            - mu_hat * np.power(np.abs(s2), pq) * sat_s2
        )
        en = float(np.sqrt(np.dot(e, e)))
        reward = np.float64(-en)
        rt.last_s = s2
        rt.buf_e.append(e.copy())
        rt.buf_ed.append(edot.copy())
        rt.buf_r.append(reward)
        rt.buf_ucmd.append(u.copy())
        rt.log_t.append(float(t))
        rt.log_s_norm.append(float(np.sqrt(np.dot(s2, s2))))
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

    def train_step(self) -> None:
        it = self.internal
        rt = self.runtime
        p = self.param
        if len(rt.buf_r) > 0:
            it.ep_returns.append(float(np.sum(rt.buf_r)))
        if len(rt.buf_e) < 3 or not self.opt.learning:
            return
        e_arr = torch.tensor(np.array(rt.buf_e), dtype=torch.float32, device=it.device)
        ed_arr = torch.tensor(np.array(rt.buf_ed), dtype=torch.float32, device=it.device)
        for _ in range(15):
            raw = it.gain_net(torch.cat([e_arr, ed_arr], dim=1))
            alpha_t = torch.clamp(torch.nn.functional.softplus(raw[:, 0:2]), p.alpha_bounds[0], p.alpha_bounds[1])
            mu_t = torch.clamp(torch.nn.functional.softplus(raw[:, 2:4]), p.mu_bounds[0], p.mu_bounds[1])
            u_t = self._tsmc_law_torch(e_arr, ed_arr, alpha_t, mu_t)
            du_t = u_t[1:] - u_t[:-1]
            loss = (
                10.0 * torch.mean(e_arr.pow(2) + 0.2 * ed_arr.pow(2))
                + 0.05 * torch.mean(u_t.pow(2))
                + 0.02 * torch.mean(du_t.pow(2))
            )
            it.opt_net.zero_grad()
            loss.backward()
            it.opt_net.step()

    def learn_from_runrec(self, runrec: RunRec) -> None:
        _ = runrec
        self.train_step()
        self.runtime.buf_ucmd = []
