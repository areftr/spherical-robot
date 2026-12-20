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


def _obs_features(e: np.ndarray, edot: np.ndarray, t: np.float64, tf: np.float64) -> np.ndarray:
    rem = max(0.0, float(tf) - float(t))
    return np.array(
        [float(e[0]), float(e[1]), float(edot[0]), float(edot[1]), rem],
        dtype=np.float64,
    )


class _PpoActor(nn.Module):
    def __init__(self, obs_dim: int = 5, act_dim: int = 2) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64),
            nn.Tanh(),
            nn.Linear(64, 64),
            nn.Tanh(),
            nn.Linear(64, act_dim),
            nn.Tanh(),
        )
        self.log_std = nn.Parameter(torch.full((act_dim,), -1.2))

    def forward(self, o: torch.Tensor) -> torch.Tensor:
        return self.net(o)


class _PpoCritic(nn.Module):
    def __init__(self, obs_dim: int = 5) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64),
            nn.Tanh(),
            nn.Linear(64, 64),
            nn.Tanh(),
            nn.Linear(64, 1),
        )

    def forward(self, o: torch.Tensor) -> torch.Tensor:
        return self.net(o)


@beartype
class SphrRbtTrSayyed2026Ctrl(TrackerObserverController, RlController):
    """Sayyed & Sinha (2026) PPO-RL-Augmented Power-Rate SMC."""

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
        conf.enforced = True
        conf.certificate = "classic"
        conf.use_time = True

        param = ControlParam()
        param.rho = np.float64(0.5)
        param.lam1 = np.float64(2.5)
        param.lam2 = np.float64(0.8)
        param.k_pwr = np.float64(2.0)
        param.eps_sw = np.float64(1.2)
        param.zeta_auth = np.float64(1.0)
        param.phi_bl = np.float64(0.05)
        param.u_rl_bar = np.float64(0.35)
        param.u_limit = np.float64(50.0)
        param.dt_step = np.float64(2e-2 if ts_update is None else float(ts_update))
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
        internal.actor = _PpoActor().to(dev)
        internal.critic = _PpoCritic().to(dev)
        internal.opt_actor = torch.optim.Adam(internal.actor.parameters(), lr=3e-4)
        internal.opt_critic = torch.optim.Adam(internal.critic.parameters(), lr=1e-3)
        internal.ep_returns = []

        runtime = CtrlRuntime()
        runtime.e_int = np.zeros(2, dtype=np.float64)
        runtime.last_t = np.float64(-1.0)
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.last_u_rl = np.zeros(2, dtype=np.float64)
        runtime.ep_obs = []
        runtime.ep_act = []
        runtime.ep_logp = []
        runtime.ep_val = []
        runtime.ep_rew = []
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
        rt.e_int = np.zeros(2, dtype=np.float64)
        rt.last_t = np.float64(-1.0)
        rt.last_s = np.zeros(2, dtype=np.float64)
        rt.last_u_rl = np.zeros(2, dtype=np.float64)
        rt.ep_obs = []
        rt.ep_act = []
        rt.ep_logp = []
        rt.ep_val = []
        rt.ep_rew = []
        rt.log_t = []
        rt.log_s_norm = []

    def reset_policy(self) -> None:
        it = self.internal
        dev = it.device
        it.actor = _PpoActor().to(dev)
        it.critic = _PpoCritic().to(dev)
        it.opt_actor = torch.optim.Adam(it.actor.parameters(), lr=3e-4)
        it.opt_critic = torch.optim.Adam(it.critic.parameters(), lr=1e-3)
        it.ep_returns = []

    def tensors_cpu(self) -> dict[str, torch.Tensor]:
        it = self.internal
        blob: dict[str, torch.Tensor] = {
            "ep_returns": torch.tensor(it.ep_returns, dtype=torch.float32),
        }
        for k, v in it.actor.state_dict().items():
            blob[f"actor.{k}"] = v.detach().cpu()
        for k, v in it.critic.state_dict().items():
            blob[f"critic.{k}"] = v.detach().cpu()
        return blob

    def load_tensors(self, blob: dict[str, torch.Tensor]) -> None:
        it = self.internal
        dev = it.device
        a_sd = {k[6:]: v.to(dev) for k, v in blob.items() if k.startswith("actor.")}
        c_sd = {k[7:]: v.to(dev) for k, v in blob.items() if k.startswith("critic.")}
        if a_sd:
            it.actor.load_state_dict(a_sd)
        if c_sd:
            it.critic.load_state_dict(c_sd)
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

    def feedback(self, t: np.float64, e: np.ndarray, edot: np.ndarray) -> np.ndarray:
        p = self.param
        it = self.internal
        rt = self.runtime
        dt = float(t - rt.last_t) if rt.last_t >= 0.0 else float(p.dt_step)
        if dt > 1e-6:
            rt.e_int = np.clip(rt.e_int + dt * e, -0.5, 0.5)
        rt.last_t = t

        obs = _obs_features(e, edot, t, p.mission_tf).astype(np.float32)
        mu_np = float(p.u_rl_bar) * RlController.eval_mlp_numpy(it.actor.net, obs)
        val = float(RlController.eval_mlp_numpy(it.critic.net, obs)[0])
        if self.opt.learning:
            log_std_np = np.clip(it.actor.log_std.detach().cpu().numpy().astype(np.float64), -3.0, -0.5)
            std_np = np.exp(log_std_np)
            act_np = mu_np + std_np * np.random.normal(0.0, 1.0, size=mu_np.shape)
            logp = float(
                np.sum(-0.5 * (((act_np - mu_np) / std_np) ** 2 + 2.0 * log_std_np + np.log(2.0 * np.pi)))
            )
        else:
            act_np = mu_np
            logp = 0.0
        u_rl = np.clip(act_np, -float(p.u_rl_bar), float(p.u_rl_bar))

        s = edot + p.lam1 * e + p.lam2 * rt.e_int
        sat_s = np.clip(s / p.phi_bl, -1.0, 1.0)
        u_sw = -p.zeta_auth * (p.k_pwr * np.sqrt(np.abs(s)) + p.eps_sw) * sat_s
        u_cmd = u_rl - p.lam1 * edot - p.lam2 * e + u_sw

        reward = float(-np.sqrt(np.dot(e, e)))
        rt.last_s = s
        rt.last_u_rl = u_rl
        rt.ep_obs.append(obs)
        rt.ep_act.append(u_rl.astype(np.float32))
        rt.ep_logp.append(logp)
        rt.ep_val.append(val)
        rt.ep_rew.append(reward)
        rt.log_t.append(float(t))
        rt.log_s_norm.append(float(np.linalg.norm(s)))
        return u_cmd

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
        if len(rt.ep_rew) > 0:
            it.ep_returns.append(float(np.sum(rt.ep_rew)))
        n = len(rt.ep_obs)
        if n < 2:
            return
        rewards = [float(v) for v in rt.ep_rew]
        vals = rt.ep_val + [0.0]
        gamma, gae_lam = 0.98, 0.95
        adv = np.zeros(n, dtype=np.float32)
        gae = 0.0
        for i in range(n - 1, -1, -1):
            delta = rewards[i] + gamma * vals[i + 1] - vals[i]
            gae = delta + gamma * gae_lam * gae
            adv[i] = gae
        ret = adv + np.array(rt.ep_val, dtype=np.float32)
        adv_norm = (adv - adv.mean()) / (adv.std() + 1e-6)

        dev = it.device
        obs_t = torch.tensor(np.array(rt.ep_obs), dtype=torch.float32, device=dev)
        act_t = torch.tensor(np.array(rt.ep_act), dtype=torch.float32, device=dev)
        old_logp_t = torch.tensor(np.array(rt.ep_logp), dtype=torch.float32, device=dev)
        adv_t = torch.tensor(adv_norm, dtype=torch.float32, device=dev)
        ret_t = torch.tensor(ret, dtype=torch.float32, device=dev).unsqueeze(-1)

        for _ in range(4):
            mu = float(self.param.u_rl_bar) * it.actor(obs_t)
            std = torch.exp(torch.clamp(it.actor.log_std, -3.0, -0.5))
            dist = torch.distributions.Normal(mu, std)
            new_logp = dist.log_prob(act_t).sum(dim=-1)
            ratio = torch.exp(new_logp - old_logp_t)
            surr1 = ratio * adv_t
            surr2 = torch.clamp(ratio, 0.8, 1.2) * adv_t
            loss_a = -torch.min(surr1, surr2).mean()
            it.opt_actor.zero_grad()
            loss_a.backward()
            it.opt_actor.step()

            loss_c = nn.functional.mse_loss(it.critic(obs_t), ret_t)
            it.opt_critic.zero_grad()
            loss_c.backward()
            it.opt_critic.step()

    def learn_from_runrec(self, runrec: RunRec) -> None:
        _ = runrec
        self.train_step()
