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


class _Td3Actor(nn.Module):
    def __init__(self, state_dim: int = 8, act_dim: int = 6) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(state_dim, 64),
            nn.ReLU(),
            nn.Linear(64, 64),
            nn.ReLU(),
            nn.Linear(64, act_dim),
            nn.Sigmoid(),
        )

    def forward(self, s: torch.Tensor) -> torch.Tensor:
        return self.net(s)


class _Td3Critic(nn.Module):
    def __init__(self, state_dim: int = 8, act_dim: int = 6) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(state_dim + act_dim, 64),
            nn.ReLU(),
            nn.Linear(64, 64),
            nn.ReLU(),
            nn.Linear(64, 1),
        )

    def forward(self, s: torch.Tensor, a: torch.Tensor) -> torch.Tensor:
        return self.net(torch.cat([s, a], dim=-1))


@beartype
class SphrRbtTrYou2026Ctrl(TrackerObserverController, RlController):
    """You et al. (2026) TD3-NDO-NFTSMC."""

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
        conf.use_time = True

        param = ControlParam()
        param.rho = np.float64(0.5)
        param.alpha_nf = np.float64(2.0)
        param.beta_nf = np.float64(0.6)
        param.p_exp = 7
        param.q_exp = 5
        param.h_bl = np.float64(0.08)
        param.L_ndo = np.float64(6.0)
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
        internal.replay = []
        internal.ep_returns = []
        internal.td3_step = 0

        runtime = CtrlRuntime()
        runtime.z_ndo = np.zeros(2, dtype=np.float64)
        runtime.r_int = np.zeros(2, dtype=np.float64)
        runtime.last_u_cmd = np.zeros(2, dtype=np.float64)
        runtime.last_a_ref = np.zeros(2, dtype=np.float64)
        runtime.last_t = np.float64(-1.0)
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.ep_obs = []
        runtime.ep_act = []
        runtime.ep_rew_td3 = []
        runtime.log_t = []
        runtime.log_s_norm = []
        runtime.log_fhat_norm = []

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
        it = self.internal
        dev = it.device
        it.actor = _Td3Actor().to(dev)
        it.actor_tgt = _Td3Actor().to(dev)
        it.actor_tgt.load_state_dict(it.actor.state_dict())
        it.critic1 = _Td3Critic().to(dev)
        it.critic2 = _Td3Critic().to(dev)
        it.critic1_tgt = _Td3Critic().to(dev)
        it.critic2_tgt = _Td3Critic().to(dev)
        it.critic1_tgt.load_state_dict(it.critic1.state_dict())
        it.critic2_tgt.load_state_dict(it.critic2.state_dict())
        it.opt_actor = torch.optim.Adam(it.actor.parameters(), lr=3e-4)
        it.opt_critic = torch.optim.Adam(
            list(it.critic1.parameters()) + list(it.critic2.parameters()),
            lr=5e-4,
        )

    def reset(self) -> None:
        super().reset()
        rt = self.runtime
        rt.z_ndo = np.zeros(2, dtype=np.float64)
        rt.r_int = np.zeros(2, dtype=np.float64)
        rt.last_u_cmd = np.zeros(2, dtype=np.float64)
        rt.last_a_ref = np.zeros(2, dtype=np.float64)
        rt.last_t = np.float64(-1.0)
        rt.last_s = np.zeros(2, dtype=np.float64)
        rt.ep_obs = []
        rt.ep_act = []
        rt.ep_rew_td3 = []
        rt.log_t = []
        rt.log_s_norm = []
        rt.log_fhat_norm = []

    def reset_policy(self) -> None:
        self._init_nets()
        self.internal.replay = []
        self.internal.td3_step = 0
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
        rhs = np.array(
            [u_cmd[0] + a_ref[0] - a0[9], u_cmd[1] + a_ref[1] - a0[10]],
            dtype=np.float64,
        )
        gram = bmat.T @ bmat + float(self.param.reg) * np.eye(2, dtype=np.float64)
        tau_raw = np.linalg.solve(gram, bmat.T) @ rhs
        return np.clip(tau_raw, -float(self.param.tau_limit), float(self.param.tau_limit))

    def _scale_gains(self, act01: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        kp = np.array([1.0 + 5.0 * act01[0], 1.0 + 5.0 * act01[3]], dtype=np.float64)
        ki = np.array([0.1 + 1.9 * act01[1], 0.1 + 1.9 * act01[4]], dtype=np.float64)
        kr = np.array([0.5 + 3.5 * act01[2], 0.5 + 3.5 * act01[5]], dtype=np.float64)
        return kp, ki, kr

    def _compute_law(
        self, t: np.float64, v: np.ndarray, e: np.ndarray, edot: np.ndarray, a_ref: np.ndarray
    ) -> np.ndarray:
        p = self.param
        it = self.internal
        rt = self.runtime
        dt = float(t - rt.last_t) if rt.last_t >= 0.0 else float(p.dt_step)
        if dt > 1e-6:
            f_hat_prev = rt.z_ndo + p.L_ndo * v
            z_dot = -p.L_ndo * (f_hat_prev + rt.last_u_cmd + rt.last_a_ref)
            rt.z_ndo = np.clip(rt.z_ndo + dt * z_dot, -12.0, 12.0)
        f_hat = np.clip(rt.z_ndo + p.L_ndo * v, -5.0, 5.0)

        pq = float(p.p_exp) / float(p.q_exp)
        abs_e = np.abs(e)
        r = edot + p.alpha_nf * e + p.beta_nf * np.power(abs_e, pq) * np.sign(e)

        if dt > 1e-6:
            rt.r_int = np.clip(rt.r_int + dt * r, -0.5, 0.5)

        obs = np.tanh(
            np.array(
                [
                    e[0] / 0.5,
                    e[1] / 0.5,
                    edot[0] / 1.5,
                    edot[1] / 1.5,
                    rt.r_int[0] / 0.5,
                    rt.r_int[1] / 0.5,
                    f_hat[0] / 5.0,
                    f_hat[1] / 5.0,
                ],
                dtype=np.float32,
            )
        )
        act01 = RlController.eval_mlp_numpy(it.actor.net, obs)
        if self.opt.learning:
            act01 = np.clip(act01 + np.random.normal(0.0, 0.08, size=6), 0.0, 1.0)

        kp, ki, kr = self._scale_gains(act01)
        abs_r = np.abs(r)
        sat_r = np.where(abs_r >= p.h_bl, np.sign(r), (abs_r / (abs_r + p.h_bl)) * np.sign(r))

        term_nf = p.beta_nf * pq * np.power(abs_e + 1e-12, pq - 1.0) * edot
        u_cmd = -p.alpha_nf * edot - term_nf - kp * r - ki * rt.r_int - kr * sat_r - f_hat

        rew_td3 = float(
            2.0 * np.exp(-3.0 * np.linalg.norm(e)) - np.linalg.norm(e) + 0.5 * np.exp(-1.5 * np.linalg.norm(edot))
        )

        rt.last_s = r
        rt.last_u_cmd = u_cmd.copy()
        rt.last_a_ref = a_ref.copy()
        rt.last_t = t

        rt.ep_obs.append(obs)
        rt.ep_act.append(act01.astype(np.float32))
        rt.ep_rew_td3.append(rew_td3)
        rt.log_t.append(float(t))
        rt.log_s_norm.append(float(np.linalg.norm(r)))
        rt.log_fhat_norm.append(float(np.linalg.norm(f_hat)))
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
        u_raw = self._compute_law(t_run, vel, e, edot, a_ref)
        u_clip = np.clip(u_raw, -float(self.param.u_limit), float(self.param.u_limit))
        x_plnt = self.map_output_to_state(y_meas)
        u = self._allocate_nominal(t_run, x_plnt, u_clip, a_ref)
        return ControllerResult(u_plnt=u, xdot_ctrl=np.zeros(self.conf.n, dtype=np.float64), dictdata={})

    def train_step(self) -> None:
        it = self.internal
        rt = self.runtime
        if len(rt.ep_rew_td3) > 0:
            it.ep_returns.append(float(np.sum(rt.ep_rew_td3)))
        n = len(rt.ep_obs)
        if n < 2:
            return
        for i in range(n - 1):
            it.replay.append((rt.ep_obs[i], rt.ep_act[i], rt.ep_rew_td3[i], rt.ep_obs[i + 1]))
        if len(it.replay) > 4000:
            it.replay = it.replay[-4000:]
        if len(it.replay) < 64:
            return

        dev = it.device
        batch_sz = 64
        gamma = 0.98
        tau_polyak = 0.02
        for _ in range(20):
            idx = np.random.randint(0, len(it.replay), size=batch_sz)
            s = torch.tensor(np.array([it.replay[i][0] for i in idx]), dtype=torch.float32, device=dev)
            a = torch.tensor(np.array([it.replay[i][1] for i in idx]), dtype=torch.float32, device=dev)
            r = torch.tensor(np.array([it.replay[i][2] for i in idx]), dtype=torch.float32, device=dev).unsqueeze(-1)
            sn = torch.tensor(np.array([it.replay[i][3] for i in idx]), dtype=torch.float32, device=dev)

            with torch.no_grad():
                noise = torch.clamp(torch.randn_like(a) * 0.05, -0.1, 0.1)
                an = torch.clamp(it.actor_tgt(sn) + noise, 0.0, 1.0)
                q_tgt = r + gamma * torch.min(it.critic1_tgt(sn, an), it.critic2_tgt(sn, an))

            loss_c = nn.functional.mse_loss(it.critic1(s, a), q_tgt) + nn.functional.mse_loss(
                it.critic2(s, a), q_tgt
            )
            it.opt_critic.zero_grad()
            loss_c.backward()
            it.opt_critic.step()

            it.td3_step += 1
            if it.td3_step % 2 == 0:
                loss_a = -it.critic1(s, it.actor(s)).mean()
                it.opt_actor.zero_grad()
                loss_a.backward()
                it.opt_actor.step()

                for p_net, pt in zip(it.actor.parameters(), it.actor_tgt.parameters()):
                    pt.data.mul_(1.0 - tau_polyak).add_(tau_polyak * p_net.data)
                for p_net, pt in zip(it.critic1.parameters(), it.critic1_tgt.parameters()):
                    pt.data.mul_(1.0 - tau_polyak).add_(tau_polyak * p_net.data)
                for p_net, pt in zip(it.critic2.parameters(), it.critic2_tgt.parameters()):
                    pt.data.mul_(1.0 - tau_polyak).add_(tau_polyak * p_net.data)

    def learn_from_runrec(self, runrec: RunRec) -> None:
        _ = runrec
        self.train_step()
