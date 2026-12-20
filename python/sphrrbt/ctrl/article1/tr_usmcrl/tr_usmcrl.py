import numpy as np
import torch
import torch.nn as nn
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


def _project_ball(u: np.ndarray, radius: np.float64) -> np.ndarray:
    nrm = np.float64(np.sqrt(np.dot(u, u)))
    if nrm > radius and nrm > np.float64(0.0):
        return u * (radius / nrm)
    return u.copy()


class _ResidualActor(nn.Module):
    def __init__(self, obs_dim: int = 11, act_dim: int = 2) -> None:
        super().__init__()
        fc3 = nn.Linear(64, act_dim)
        nn.init.zeros_(fc3.weight)
        nn.init.zeros_(fc3.bias)
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64),
            nn.Tanh(),
            nn.Linear(64, 64),
            nn.Tanh(),
            fc3,
        )

    def forward(self, o: torch.Tensor) -> torch.Tensor:
        raw = self.net(o)
        nrm_sq = torch.sum(raw * raw, dim=-1, keepdim=True)
        return raw / torch.sqrt(1.0 + nrm_sq)

    def forward_numpy(self, o: np.ndarray) -> np.ndarray:
        raw = RlController.eval_mlp_numpy(self.net, o)
        nrm_sq = float(np.sum(raw * raw))
        return (raw / np.sqrt(1.0 + nrm_sq)).astype(np.float64)


class _ResidualCritic(nn.Module):
    def __init__(self, obs_dim: int = 11, act_dim: int = 2) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim + act_dim, 64),
            nn.ReLU(),
            nn.Linear(64, 64),
            nn.ReLU(),
            nn.Linear(64, 1),
        )

    def forward(self, o: torch.Tensor, a: torch.Tensor) -> torch.Tensor:
        return self.net(torch.cat([o, a], dim=-1))


@beartype
class SphrRbtTrUsmcRlCtrl(TrackerObserverController, RlController):
    """Unified Spherical-BLF Uncertainty-Aware Safe SMC-RL."""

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
        reg: float | np.float64 = 1.0e-4,
        tau_limit: float | np.float64 = 25.0,
        mission_tf: float | np.float64 = 10.0,
        learning: bool = True,
        rl_bound: float | np.float64 = 0.35,
        use_gpu: bool | None = None,
    ) -> None:
        conf = CtrlConf()
        conf.obs_dim = 11
        conf.enforced = True
        conf.certificate = "residual"
        conf.use_time = False

        param = ControlParam()
        param.rho = np.float64(0.50)
        param.lam = np.float64(2.0)
        param.k_b = np.float64(0.15)
        param.k_slide = np.float64(1.5)
        param.eps_layer = np.float64(0.08)
        param.rl_bound = np.float64(rl_bound)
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
        opt.learning = learning
        opt.use_gpu = use_gpu
        opt.expl_std = np.float64(0.15)

        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom
        internal.device = RlController.pick_device(bool(use_gpu))
        internal.replay = []
        internal.ep_returns = []
        internal.td3_step = 0

        runtime = CtrlRuntime()
        runtime.ep_obs = []
        runtime.ep_act = []
        runtime.ep_rew_rl = []
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.last_u_rl = np.zeros(2, dtype=np.float64)
        runtime.last_sv_min = np.float64(0.0)
        runtime.log_t = []
        runtime.log_s_norm = []
        runtime.log_kappa = []
        runtime.log_url_norm = []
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
        self._init_nets()

    def _init_nets(self) -> None:
        dev = self.internal.device
        obs_dim = int(self.conf.obs_dim)
        self.internal.actor = _ResidualActor(obs_dim, 2).to(dev)
        self.internal.actor_tgt = _ResidualActor(obs_dim, 2).to(dev)
        self.internal.actor_tgt.load_state_dict(self.internal.actor.state_dict())
        self.internal.critic1 = _ResidualCritic(obs_dim, 2).to(dev)
        self.internal.critic2 = _ResidualCritic(obs_dim, 2).to(dev)
        self.internal.critic1_tgt = _ResidualCritic(obs_dim, 2).to(dev)
        self.internal.critic2_tgt = _ResidualCritic(obs_dim, 2).to(dev)
        self.internal.critic1_tgt.load_state_dict(self.internal.critic1.state_dict())
        self.internal.critic2_tgt.load_state_dict(self.internal.critic2.state_dict())
        self.internal.opt_actor = torch.optim.Adam(self.internal.actor.parameters(), lr=4e-4)
        self.internal.opt_critic = torch.optim.Adam(
            list(self.internal.critic1.parameters()) + list(self.internal.critic2.parameters()),
            lr=1e-3,
        )

    def reset(self) -> None:
        super().reset()
        rt = self.runtime
        rt.ep_obs = []
        rt.ep_act = []
        rt.ep_rew_rl = []
        rt.last_s = np.zeros(2, dtype=np.float64)
        rt.last_u_rl = np.zeros(2, dtype=np.float64)
        rt.log_t = []
        rt.log_s_norm = []
        rt.log_kappa = []
        rt.log_url_norm = []
        rt.log_sv_min = []
        rt.log_v1 = []

    def reset_policy(self) -> None:
        self._init_nets()
        self.internal.replay = []
        self.internal.td3_step = 0
        self.opt.expl_std = np.float64(0.15)
        self.internal.ep_returns = []

    def tensors_cpu(self) -> dict[str, torch.Tensor]:
        it = self.internal
        blob: dict[str, torch.Tensor] = {
            "ep_returns": torch.tensor(it.ep_returns, dtype=torch.float32),
        }
        for k, v in it.actor.state_dict().items():
            blob[f"actor.{k}"] = v.detach().cpu()
        for k, v in it.critic1.state_dict().items():
            blob[f"c1.{k}"] = v.detach().cpu()
        for k, v in it.critic2.state_dict().items():
            blob[f"c2.{k}"] = v.detach().cpu()
        return blob

    def load_tensors(self, blob: dict[str, torch.Tensor]) -> None:
        it = self.internal
        dev = it.device
        a_sd = {k[6:]: v.to(dev) for k, v in blob.items() if k.startswith("actor.")}
        c1_sd = {k[3:]: v.to(dev) for k, v in blob.items() if k.startswith("c1.")}
        c2_sd = {k[3:]: v.to(dev) for k, v in blob.items() if k.startswith("c2.")}
        if a_sd:
            it.actor.load_state_dict(a_sd)
            it.actor_tgt.load_state_dict(a_sd)
        if c1_sd:
            it.critic1.load_state_dict(c1_sd)
            it.critic1_tgt.load_state_dict(c1_sd)
        if c2_sd:
            it.critic2.load_state_dict(c2_sd)
            it.critic2_tgt.load_state_dict(c2_sd)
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
        sv = np.linalg.svd(bmat, compute_uv=False)
        self.runtime.last_sv_min = np.float64(sv[-1])
        rhs = np.array(
            [u_cmd[0] + a_ref[0] - a0[9], u_cmd[1] + a_ref[1] - a0[10]],
            dtype=np.float64,
        )
        gram = bmat.T @ bmat + float(self.param.reg) * np.eye(2, dtype=np.float64)
        tau_raw = np.linalg.solve(gram, bmat.T) @ rhs
        return np.clip(tau_raw, -float(self.param.tau_limit), float(self.param.tau_limit))

    def _build_obs(
        self, e: np.ndarray, edot: np.ndarray, a_ref: np.ndarray, x_plnt: np.ndarray
    ) -> np.ndarray:
        th = x_plnt[7:9] if x_plnt.size >= 17 else np.zeros(2, dtype=np.float64)
        thd = x_plnt[15:17] if x_plnt.size >= 17 else np.zeros(2, dtype=np.float64)
        wz = float(x_plnt[14]) if x_plnt.size >= 15 else 0.0
        return np.tanh(
            np.array(
                [
                    e[0] / 0.008,
                    e[1] / 0.008,
                    edot[0] / 0.04,
                    edot[1] / 0.04,
                    a_ref[0] / 0.5,
                    a_ref[1] / 0.5,
                    th[0] / np.pi,
                    th[1] / np.pi,
                    thd[0] / 4.0,
                    thd[1] / 4.0,
                    wz / 2.0,
                ],
                dtype=np.float32,
            )
        )

    def _compute_blf_shield(
        self,
        e: np.ndarray,
        edot: np.ndarray,
        u_rl: np.ndarray,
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
            + float(p.b_max) * float(p.rl_bound)
            + float(p.D1) * nrm_e
            + float(p.D2) * nrm_ed
            + float(p.delta_B_bar) * nrm_vd
        )
        kappa = (float(p.gamma_cert) / float(p.b_min)) * psi

        u_cmd = (
            u_rl
            + v_err_dot
            - float(p.k_slide) * s
            - kappa * s / (nrm_s + float(p.eps_layer))
        )
        return u_cmd, s, kappa, v1

    def _eval_control(
        self,
        t: np.float64,
        e: np.ndarray,
        edot: np.ndarray,
        a_ref: np.ndarray,
        x_plnt: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        it = self.internal
        p = self.param
        obs = self._build_obs(e, edot, a_ref, x_plnt)
        if float(p.rl_bound) > 0.0:
            act = it.actor.forward_numpy(obs)
            if self.opt.learning:
                act = act + np.random.normal(0.0, float(self.opt.expl_std), size=2)
                anrm = float(np.linalg.norm(act))
                if anrm > 1.0:
                    act = act / anrm
            u_rl = _project_ball(float(p.rl_bound) * act, p.rl_bound)
        else:
            act = np.zeros(2, dtype=np.float64)
            u_rl = np.zeros(2, dtype=np.float64)

        rt = self.runtime
        u_cmd, s, kappa, v1 = self._compute_blf_shield(e, edot, u_rl)
        rt.last_s = s
        rt.last_u_rl = u_rl
        rt.log_t.append(float(t))
        rt.log_s_norm.append(float(np.linalg.norm(s)))
        rt.log_kappa.append(float(kappa))
        rt.log_url_norm.append(float(np.linalg.norm(u_rl)))
        rt.log_v1.append(float(v1))
        return u_cmd, s, act, obs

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

        u_raw, s, act, obs = self._eval_control(t_run, e, edot, a_ref, x_plnt)
        u_clip = np.clip(u_raw, -float(self.param.u_limit), float(self.param.u_limit))
        u = self._allocate_nominal(t_run, x_plnt, u_clip, a_ref)
        self.runtime.log_sv_min.append(float(self.runtime.last_sv_min))

        e_nrm = float(np.sqrt(np.dot(e, e)))
        s_nrm = float(np.sqrt(np.dot(s, s)))
        tau_sq = float(np.dot(u, u))
        wz = float(x_plnt[14]) if x_plnt.size >= 15 else 0.0
        rew_rl = float(
            2.0 * np.exp(-300.0 * e_nrm)
            - 400.0 * e_nrm
            - 50.0 * s_nrm
            - 0.15 * tau_sq
            - 0.05 * (wz * wz)
        )
        self.runtime.ep_obs.append(obs)
        self.runtime.ep_act.append(act.astype(np.float32))
        self.runtime.ep_rew_rl.append(rew_rl)
        return ControllerResult(u_plnt=u, xdot_ctrl=np.zeros(self.conf.n, dtype=np.float64), dictdata={})

    def train_step(self) -> None:
        it = self.internal
        rt = self.runtime
        if len(rt.ep_rew_rl) > 0:
            it.ep_returns.append(float(np.sum(rt.ep_rew_rl)))
        if float(self.param.rl_bound) <= 0.0 or not self.opt.learning:
            return
        n = len(rt.ep_obs)
        if n < 2:
            return
        for i in range(n - 1):
            it.replay.append((rt.ep_obs[i], rt.ep_act[i], rt.ep_rew_rl[i], rt.ep_obs[i + 1]))
        if len(it.replay) > 15000:
            it.replay = it.replay[-15000:]
        if len(it.replay) < 64:
            return

        dev = it.device
        batch_sz = 64
        gamma = 0.90
        tau_polyak = 0.02
        for _ in range(40):
            idx = np.random.randint(0, len(it.replay), size=batch_sz)
            s = torch.tensor(np.array([it.replay[i][0] for i in idx]), dtype=torch.float32, device=dev)
            a = torch.tensor(np.array([it.replay[i][1] for i in idx]), dtype=torch.float32, device=dev)
            r = torch.tensor(np.array([it.replay[i][2] for i in idx]), dtype=torch.float32, device=dev).unsqueeze(-1)
            sn = torch.tensor(np.array([it.replay[i][3] for i in idx]), dtype=torch.float32, device=dev)

            with torch.no_grad():
                noise = torch.clamp(torch.randn_like(a) * 0.08, -0.18, 0.18)
                an = it.actor_tgt(sn) + noise
                an_nrm = torch.clamp(torch.norm(an, dim=-1, keepdim=True), min=1.0)
                an = an / an_nrm
                q_tgt = r + gamma * torch.min(it.critic1_tgt(sn, an), it.critic2_tgt(sn, an))

            loss_c = nn.functional.mse_loss(it.critic1(s, a), q_tgt) + nn.functional.mse_loss(
                it.critic2(s, a), q_tgt
            )
            it.opt_critic.zero_grad()
            loss_c.backward()
            torch.nn.utils.clip_grad_norm_(
                list(it.critic1.parameters()) + list(it.critic2.parameters()), 5.0
            )
            it.opt_critic.step()

            it.td3_step += 1
            if it.td3_step % 2 == 0:
                loss_a = -it.critic1(s, it.actor(s)).mean()
                it.opt_actor.zero_grad()
                loss_a.backward()
                torch.nn.utils.clip_grad_norm_(it.actor.parameters(), 2.0)
                it.opt_actor.step()

                for p_net, pt in zip(it.actor.parameters(), it.actor_tgt.parameters()):
                    pt.data.mul_(1.0 - tau_polyak).add_(tau_polyak * p_net.data)
                for p_net, pt in zip(it.critic1.parameters(), it.critic1_tgt.parameters()):
                    pt.data.mul_(1.0 - tau_polyak).add_(tau_polyak * p_net.data)
                for p_net, pt in zip(it.critic2.parameters(), it.critic2_tgt.parameters()):
                    pt.data.mul_(1.0 - tau_polyak).add_(tau_polyak * p_net.data)

        self.opt.expl_std = np.float64(max(0.03, float(self.opt.expl_std) * 0.90))

    def learn_from_runrec(self, runrec: RunRec) -> None:
        _ = runrec
        self.train_step()
