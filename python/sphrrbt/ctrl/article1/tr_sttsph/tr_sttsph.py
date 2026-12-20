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


class _FairRlActor(nn.Module):
    def __init__(self, obs_dim: int = 11, act_dim: int = 2) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 64),
            nn.Tanh(),
            nn.Linear(64, 64),
            nn.Tanh(),
            nn.Linear(64, act_dim),
            nn.Tanh(),
        )

    def forward(self, o: torch.Tensor) -> torch.Tensor:
        return self.net(o)


class _FairRlCritic(nn.Module):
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
class SphrRbtTrSttSphCtrl(TrackerObserverController, RlController):
    """Fair Unshielded Tube-Reward RL (TD3) with NominalCoupledAllocator & full authority."""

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
        learning: bool = True,
        use_gpu: bool | None = None,
    ) -> None:
        conf = CtrlConf()
        conf.obs_dim = 11
        conf.enforced = False
        conf.certificate = "open"
        conf.use_time = False

        param = ControlParam()
        param.rho = np.float64(0.5)
        param.u_rl_max = np.float64(8.0)
        param.u_limit = np.float64(50.0)
        param.reg = np.float64(reg)
        param.tau_limit = np.float64(tau_limit)
        param.mission_tf = np.float64(mission_tf)

        opt = ControllerOpt()
        opt.learning = learning
        opt.use_gpu = use_gpu
        opt.expl_std = np.float64(0.18)

        internal = CtrlInternal()
        internal.mdl_nom = mdl_nom
        internal.device = RlController.pick_device(bool(use_gpu))
        internal.replay = []
        internal.ep_returns = []
        internal.td3_step = 0

        runtime = CtrlRuntime()
        runtime.ep_obs = []
        runtime.ep_act = []
        runtime.ep_rew = []
        runtime.last_s = np.zeros(2, dtype=np.float64)
        runtime.last_u_rl = np.zeros(2, dtype=np.float64)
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
        self._init_nets()

    def _init_nets(self) -> None:
        it = self.internal
        dev = it.device
        obs_dim = int(self.conf.obs_dim)
        it.actor = _FairRlActor(obs_dim, 2).to(dev)
        it.actor_tgt = _FairRlActor(obs_dim, 2).to(dev)
        it.actor_tgt.load_state_dict(it.actor.state_dict())
        it.critic1 = _FairRlCritic(obs_dim, 2).to(dev)
        it.critic2 = _FairRlCritic(obs_dim, 2).to(dev)
        it.critic1_tgt = _FairRlCritic(obs_dim, 2).to(dev)
        it.critic2_tgt = _FairRlCritic(obs_dim, 2).to(dev)
        it.critic1_tgt.load_state_dict(it.critic1.state_dict())
        it.critic2_tgt.load_state_dict(it.critic2.state_dict())
        it.opt_actor = torch.optim.Adam(it.actor.parameters(), lr=5e-4)
        it.opt_critic = torch.optim.Adam(
            list(it.critic1.parameters()) + list(it.critic2.parameters()),
            lr=1e-3,
        )

    def reset(self) -> None:
        super().reset()
        rt = self.runtime
        rt.ep_obs = []
        rt.ep_act = []
        rt.ep_rew = []
        rt.last_s = np.zeros(2, dtype=np.float64)
        rt.last_u_rl = np.zeros(2, dtype=np.float64)
        rt.log_t = []
        rt.log_s_norm = []

    def reset_policy(self) -> None:
        self._init_nets()
        self.internal.replay = []
        self.internal.td3_step = 0
        self.opt.expl_std = np.float64(0.18)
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

    def _build_obs(
        self, e: np.ndarray, edot: np.ndarray, a_ref: np.ndarray, x_plnt: np.ndarray
    ) -> np.ndarray:
        rho = float(self.param.rho)
        th = x_plnt[7:9] if x_plnt.size >= 17 else np.zeros(2, dtype=np.float64)
        thd = x_plnt[15:17] if x_plnt.size >= 17 else np.zeros(2, dtype=np.float64)
        wz = float(x_plnt[14]) if x_plnt.size >= 15 else 0.0
        return np.tanh(
            np.array(
                [
                    e[0] / rho,
                    e[1] / rho,
                    edot[0] / 1.5,
                    edot[1] / 1.5,
                    a_ref[0] / 2.0,
                    a_ref[1] / 2.0,
                    th[0] / np.pi,
                    th[1] / np.pi,
                    thd[0] / 5.0,
                    thd[1] / 5.0,
                    wz / 5.0,
                ],
                dtype=np.float32,
            )
        )

    def _calculate(
        self,
        t_run: np.float64,
        y_meas: np.ndarray,
        t_meas: np.float64,
        x_ctrl: np.ndarray | None = None,
    ) -> ControllerResult:
        _ = (t_meas, x_ctrl)
        it = self.internal
        p = self.param
        pos, vel, p_ref, v_ref = self.tracked_pos_vel(y_meas, t_run)
        a_ref = np.asarray(self.conf.tracker.track_ref.a_ref_trj(t_run), dtype=np.float64)[:2]
        e = pos - p_ref
        edot = vel - v_ref
        x_plnt = self.map_output_to_state(y_meas)
        obs = self._build_obs(e, edot, a_ref, x_plnt)

        act = RlController.eval_mlp_numpy(it.actor.net, obs)
        if self.opt.learning:
            act = np.clip(act + np.random.normal(0.0, float(self.opt.expl_std), size=2), -1.0, 1.0)

        u_cmd = float(p.u_rl_max) * act
        u_clip = np.clip(u_cmd, -float(p.u_limit), float(p.u_limit))
        u = self._allocate_nominal(t_run, x_plnt, u_clip, a_ref)

        e_nrm = float(np.linalg.norm(e))
        ed_nrm = float(np.linalg.norm(edot))
        tau_sq = float(np.dot(u, u))
        rew_rl = float(
            2.0 * np.exp(-4.0 * e_nrm)
            - 2.0 * (e_nrm / float(p.rho)) ** 2
            - 0.25 * ed_nrm
            - 0.002 * tau_sq
            - (4.0 if e_nrm > float(p.rho) else 0.0)
        )
        rt = self.runtime
        rt.last_s = edot + 2.5 * e
        rt.last_u_rl = u_cmd.copy()
        rt.ep_obs.append(obs)
        rt.ep_act.append(act.astype(np.float32))
        rt.ep_rew.append(rew_rl)
        rt.log_t.append(float(t_run))
        rt.log_s_norm.append(float(np.linalg.norm(rt.last_s)))
        return ControllerResult(u_plnt=u, xdot_ctrl=np.zeros(self.conf.n, dtype=np.float64), dictdata={})

    def train_step(self) -> None:
        it = self.internal
        rt = self.runtime
        if len(rt.ep_rew) > 0:
            it.ep_returns.append(float(np.sum(rt.ep_rew)))
        n = len(rt.ep_obs)
        if n < 2:
            return
        for i in range(n - 1):
            it.replay.append((rt.ep_obs[i], rt.ep_act[i], rt.ep_rew[i], rt.ep_obs[i + 1]))
        if len(it.replay) > 12000:
            it.replay = it.replay[-12000:]
        if len(it.replay) < 64:
            return
        dev = it.device
        batch_sz = 64
        gamma = 0.98
        tau_polyak = 0.015
        for _ in range(30):
            idx = np.random.randint(0, len(it.replay), size=batch_sz)
            s = torch.tensor(np.array([it.replay[i][0] for i in idx]), dtype=torch.float32, device=dev)
            a = torch.tensor(np.array([it.replay[i][1] for i in idx]), dtype=torch.float32, device=dev)
            r = torch.tensor(np.array([it.replay[i][2] for i in idx]), dtype=torch.float32, device=dev).unsqueeze(-1)
            sn = torch.tensor(np.array([it.replay[i][3] for i in idx]), dtype=torch.float32, device=dev)
            with torch.no_grad():
                noise = torch.clamp(torch.randn_like(a) * 0.08, -0.2, 0.2)
                an = torch.clamp(it.actor_tgt(sn) + noise, -1.0, 1.0)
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
        self.opt.expl_std = np.float64(max(0.04, float(self.opt.expl_std) * 0.94))

    def learn_from_runrec(self, runrec: RunRec) -> None:
        _ = runrec
        self.train_step()
