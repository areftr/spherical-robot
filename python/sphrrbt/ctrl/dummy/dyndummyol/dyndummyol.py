import numpy as np

from dynsysutils.controller.controller import ControllerResult, input_channel_of
from dynsysutils.controller.predefined.dummy import DynDummyOlController
from dynsysutils.enums import TimeDomain
from dynsysutils.controller.iotimespec import IoTimeSpec


class SphrRbtDynDummyOlController(DynDummyOlController):
    def __init__(
        self,
        name: str,
        nu_plnt: int,
        ny_plnt: int,
        iotimespec: IoTimeSpec | None = None,
        td_update: TimeDomain | None = TimeDomain.Continuous,
        ts_update: float | np.float64 | None = None,
        activate: bool = True,
    ) -> None:
        super().__init__(
            name=name,
            nu_plnt=nu_plnt,
            ny_plnt=ny_plnt,
            iotimespec=iotimespec,
            td_update=td_update,
            ts_update=ts_update,
            activate=activate,
        )

    def _default_params(self) -> None:
        ne = self.conf.nu_plnt_effort
        self.param.A = np.array([0.4 + 0.05 * i for i in range(ne)], dtype=np.float64)
        self.param.omega = np.array([0.8 + 0.2 * i for i in range(ne)], dtype=np.float64)

    def _default_initial_cond(self) -> None:
        n_ic = self.conf.nu_plnt + 1
        ic = np.array([0.2 + 0.05 * i for i in range(n_ic)], dtype=np.float64)
        self.internal.initcond = ic
        if self.opt.td_update != TimeDomain.Continuous:
            self.runtime.x_desc = ic.copy()
            self.internal.initcond_desc = ic.copy()

    def _calculate(
        self,
        t_run: np.float64,
        y_meas: np.ndarray,
        t_meas: np.float64,
        x_ctrl: np.ndarray | None = None,
    ) -> ControllerResult:
        _ = y_meas
        _ = t_meas
        t = t_run
        u_plnt = np.zeros(self.conf.nu_plnt, dtype=np.float64)
        phase = np.float64(np.pi / 3.0)
        w = np.float64(0.1)
        sig_u = getattr(self.internal, "sig_u_plnt", None)
        if sig_u is None or len(sig_u) == 0:
            ne = self.conf.nu_plnt_effort
            nm = self.conf.nu_plnt_motion
            if ne > 0:
                u_plnt[:ne] = self.param.A * np.sin(self.param.omega * t + phase)
            for i in range(nm):
                base = ne + 3 * i
                u_plnt[base] = np.sin(w * t + phase)
                u_plnt[base + 1] = w * np.cos(w * t + phase)
                u_plnt[base + 2] = -(w * w) * np.sin(w * t + phase)
        else:
            i_e = 0
            for idx, sig in enumerate(sig_u.signals):
                ch = input_channel_of(sig)
                if ch == "eff":
                    u_plnt[idx] = self.param.A[i_e] * np.sin(self.param.omega[i_e] * t + phase)
                    i_e += 1
                elif ch == "q":
                    u_plnt[idx] = np.sin(w * t + phase)
                elif ch == "qd":
                    u_plnt[idx] = w * np.cos(w * t + phase)
                elif ch == "qdd":
                    u_plnt[idx] = -(w * w) * np.sin(w * t + phase)
        xdot_ctrl = np.cos(x_ctrl + 0.1)
        result = ControllerResult(u_plnt=u_plnt, xdot_ctrl=xdot_ctrl, dictdata={})
        return result
